use crate::map::{IntersectionID, Lanes, Road, RoadID, TrafficControl, TraverseDirection};
use egui_inspect::Inspect;
use geom::{PolyLine3, Vec2, Vec3};
use serde::{Deserialize, Serialize};
use slotmapd::new_key_type;

new_key_type! {
    pub struct LaneID;
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, Hash)]
#[repr(u8)]
pub enum LaneKind {
    Driving,
    Biking,
    Bus,
    Parking,
    Walking,
    Rail,
    Tram,
}

impl LaneKind {
    // TRAM-AUDIT: keep reserved tracks out of ordinary road turns and motor access.
    #[inline]
    pub fn vehicles(self) -> bool {
        matches!(self, LaneKind::Driving | LaneKind::Biking | LaneKind::Bus)
    }

    #[inline]
    pub fn needs_light(self) -> bool {
        matches!(self, LaneKind::Driving | LaneKind::Biking | LaneKind::Bus | LaneKind::Tram)
    }

    #[inline]
    pub fn needs_arrows(self) -> bool {
        matches!(
            self,
            LaneKind::Driving | LaneKind::Biking | LaneKind::Bus | LaneKind::Rail | LaneKind::Tram
        )
    }

    // TRAM-AUDIT: use is_track only at shared rail and tram exclusion sites.
    #[inline]
    pub fn is_rail(self) -> bool {
        matches!(self, LaneKind::Rail)
    }

    #[inline]
    pub fn is_tram(self) -> bool {
        matches!(self, Self::Tram)
    }

    #[inline]
    pub fn is_track(self) -> bool {
        matches!(self, Self::Rail | Self::Tram)
    }

    #[inline]
    pub const fn width(self) -> f32 {
        match self {
            LaneKind::Driving | LaneKind::Biking | LaneKind::Bus => 4.0,
            LaneKind::Parking => 2.5,
            LaneKind::Walking => 3.0,
            LaneKind::Rail => 5.3,
            LaneKind::Tram => 3.6,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneDirection {
    Forward,
    Backward,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Lane {
    pub id: LaneID,
    pub parent: RoadID,

    /// Src and dst implies direction
    pub src: IntersectionID,
    pub dst: IntersectionID,

    pub kind: LaneKind,

    pub control: TrafficControl,
    pub speed_limit: f32,

    /// Always from src to dst
    pub points: PolyLine3,
    pub dist_from_bottom: f32,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct LanePattern {
    #[serde(deserialize_with = "decode_lane_pattern_side")]
    pub lanes_forward: Vec<(LaneKind, f32)>,
    #[serde(deserialize_with = "decode_lane_pattern_side")]
    pub lanes_backward: Vec<(LaneKind, f32)>,
    #[serde(default)]
    pub local_one_way: bool,
}

fn decode_lane_pattern_side<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Vec<(LaneKind, f32)>, D::Error> {
    crate::world_command::bounded_command_vec::<_, _, 32>(deserializer)
}

#[derive(Clone, Copy, Debug)]
pub enum SmallRoadPreset {
    WalkingPath,
    /// A footway wide enough for two directions: a walking lane on each side of the centreline.
    PedestrianStreet,
    LocalOneWay { curb_parking: bool },
}

impl SmallRoadPreset {
    pub fn lane_pattern(self) -> LanePattern {
        match self {
            Self::WalkingPath => LanePattern {
                lanes_forward: vec![(LaneKind::Walking, 1.4)],
                lanes_backward: Vec::new(),
                local_one_way: false,
            },
            Self::PedestrianStreet => LanePattern {
                lanes_forward: vec![(LaneKind::Walking, 4.0)],
                lanes_backward: vec![(LaneKind::Walking, 4.0)],
                local_one_way: false,
            },
            Self::LocalOneWay { curb_parking } => {
                let mut pattern = LanePatternBuilder::local_one_way(curb_parking).build();
                pattern.local_one_way = true;
                pattern
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TramOptionError {
    UnpairedTracks,
    MissingSidewalk,
    Parking,
    Rail,
    UnsupportedLayout,
}

impl LanePattern {
    pub fn has_tram(&self) -> bool {
        self.lanes().any(|(kind, _, _)| kind.is_tram())
    }

    pub(in crate::map) fn has_local_one_way_layout(&self) -> bool {
        let is_driving_side = |side: &[(LaneKind, f32)]| {
            matches!(
                side,
                [(LaneKind::Driving, _), (LaneKind::Walking, _)]
                    | [
                        (LaneKind::Driving, _),
                        (LaneKind::Parking, _),
                        (LaneKind::Walking, _)
                    ]
            )
        };
        let is_walk_side = |side: &[(LaneKind, f32)]| matches!(side, [(LaneKind::Walking, _)]);
        (is_driving_side(&self.lanes_forward) && is_walk_side(&self.lanes_backward))
            || (is_walk_side(&self.lanes_forward) && is_driving_side(&self.lanes_backward))
    }

    pub(crate) fn is_walking_only(&self) -> bool {
        let mut lanes = self.lanes().peekable();
        lanes.peek().is_some() && lanes.all(|(kind, _, _)| kind == LaneKind::Walking)
    }

    /// The two-way pedestrian-street layout, independent of stored speeds.
    fn is_pedestrian_street(&self) -> bool {
        !self.local_one_way
            && matches!(self.lanes_forward.as_slice(), [(LaneKind::Walking, _)])
            && matches!(self.lanes_backward.as_slice(), [(LaneKind::Walking, _)])
    }

    pub(crate) fn has_finite_positive_speeds(&self) -> bool {
        self.lanes()
            .all(|(_, _, speed)| speed.is_finite() && speed > 0.0)
    }

    /// Ordinary road placement supports walking-only roads with one lane in each direction.
    /// Each connection checks its lane speeds separately.
    pub(crate) fn has_valid_player_walking_layout(&self) -> bool {
        !self.is_walking_only() || self.is_pedestrian_street()
    }

    pub(crate) fn is_walking_path(&self) -> bool {
        matches!(self.lanes_forward.as_slice(), [(LaneKind::Walking, _)])
            && self.lanes_backward.is_empty()
    }

    /// The sides with curb parking and with sidewalks. Left and right face the direction of
    /// travel from source to destination, like `RoadSide`.
    pub fn curb_sides(&self) -> (RoadSides, RoadSides) {
        let has = |side: &[(LaneKind, f32)], kind| side.iter().any(|&(k, _)| k == kind);
        let sides = |kind| RoadSides::new(has(&self.lanes_backward, kind), has(&self.lanes_forward, kind));
        (sides(LaneKind::Parking), sides(LaneKind::Walking))
    }

    /// This pattern with curb parking and sidewalks on the given sides. Traffic lanes, their
    /// speeds and the speeds of curb lanes that stay are kept. `None` for a rail pattern, or
    /// where parking is asked for beside a side without a driving lane. Local
    /// one-way streets keep sidewalks on both sides.
    pub fn with_curbs(&self, parking: RoadSides, sidewalks: RoadSides) -> Option<LanePattern> {
        if self.local_one_way && sidewalks != RoadSides::Both {
            return None;
        }
        if self.has_tram() {
            return (parking == RoadSides::None
                && sidewalks == RoadSides::Both
                && crate::map::validate_tram_options(self).is_ok())
            .then(|| self.clone());
        }
        if self.lanes().any(|(kind, _, _)| kind.is_rail()) {
            return None;
        }
        let rebuild = |side: &[(LaneKind, f32)], park: bool, walk: bool| {
            let mut lanes: Vec<_> = side
                .iter()
                .copied()
                .filter(|&(kind, _)| !matches!(kind, LaneKind::Parking | LaneKind::Walking))
                .collect();
            let traffic = lanes
                .last()
                .or(side.last())
                .map_or(LanePatternBuilder::new().speed_limit, |&(_, speed)| speed);
            let speed = |kind: LaneKind| {
                side.iter()
                    .find(|&&(k, _)| k == kind)
                    .map_or(traffic, |&(_, speed)| speed)
            };
            if park {
                if !lanes.iter().any(|&(kind, _)| kind == LaneKind::Driving) {
                    return None;
                }
                let speed = speed(LaneKind::Parking);
                lanes.push((LaneKind::Parking, speed));
            }
            if walk {
                let speed = speed(LaneKind::Walking);
                lanes.push((LaneKind::Walking, speed));
            }
            Some(lanes)
        };
        Some(LanePattern {
            lanes_forward: rebuild(&self.lanes_forward, parking.right(), sidewalks.right())?,
            lanes_backward: rebuild(&self.lanes_backward, parking.left(), sidewalks.left())?,
            local_one_way: self.local_one_way,
        })
    }

    pub fn lanes(&self) -> impl Iterator<Item = (LaneKind, LaneDirection, f32)> + '_ {
        self.lanes_forward
            .iter()
            .rev()
            .map(|&(k, limit)| (k, LaneDirection::Forward, limit))
            .chain(
                self.lanes_backward
                    .iter()
                    .map(|&(k, limit)| (k, LaneDirection::Backward, limit)),
            )
    }

    pub fn width(&self) -> f32 {
        self.lanes().map(|(kind, _, _)| kind.width()).sum()
    }

    /// Whether curb parking may go on `sides`: only beside a side that has a driving lane.
    pub fn allows_curb_parking(&self, sides: RoadSides) -> bool {
        if self.has_tram() {
            return sides == RoadSides::None;
        }
        let driving = |side: &[(LaneKind, f32)]| side.iter().any(|&(kind, _)| kind == LaneKind::Driving);
        (!sides.left() || driving(&self.lanes_backward))
            && (!sides.right() || driving(&self.lanes_forward))
    }

    /// Each lane with the offset of its centre from the road's centreline, as `Lane::gen_pos`
    /// places it: along `-perp_up()` of the direction of travel from source to destination.
    pub fn lane_offsets(&self) -> impl Iterator<Item = (LaneKind, f32)> + '_ {
        let width = self.width();
        self.lanes().scan(0.0, move |from_bottom, (kind, _, _)| {
            let offset = lane_centre_offset(kind, *from_bottom, width);
            *from_bottom += kind.width();
            Some((kind, offset))
        })
    }
}

/// The offset of a lane's centre from the road's centreline, along `-perp_up()` of the direction
/// of travel. `dist_from_bottom` is the width of the lanes laid out before it.
pub fn lane_centre_offset(kind: LaneKind, dist_from_bottom: f32, road_width: f32) -> f32 {
    kind.width() * 0.5 + dist_from_bottom - road_width * 0.5
}

/// The sides of a road that carry a curb feature such as parking or a sidewalk.
/// Left and right face the direction of travel from source to destination, like `RoadSide`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Inspect)]
pub enum RoadSides {
    None,
    Left,
    Right,
    #[default]
    Both,
}

impl RoadSides {
    pub const fn new(left: bool, right: bool) -> Self {
        match (left, right) {
            (false, false) => Self::None,
            (true, false) => Self::Left,
            (false, true) => Self::Right,
            (true, true) => Self::Both,
        }
    }

    pub const fn left(self) -> bool {
        matches!(self, Self::Left | Self::Both)
    }

    pub const fn right(self) -> bool {
        matches!(self, Self::Right | Self::Both)
    }

    pub const fn count(self) -> usize {
        self.left() as usize + self.right() as usize
    }

    pub fn has(self, side: crate::map::RoadSide) -> bool {
        match side {
            crate::map::RoadSide::Left => self.left(),
            crate::map::RoadSide::Right => self.right(),
        }
    }

    pub const fn mirrored(self) -> Self {
        Self::new(self.right(), self.left())
    }
}

#[derive(PartialEq, Copy, Clone, Inspect)]
pub struct LanePatternBuilder {
    pub n_lanes: u32,
    #[inspect(name = "speed", step = 1.0, min_value = 4.0, max_value = 40.0)]
    pub speed_limit: f32,
    pub sidewalks: RoadSides,
    pub parking: RoadSides,
    pub one_way: bool,
    pub rail: bool,
}
impl Eq for LanePatternBuilder {}

impl Default for LanePatternBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl LanePatternBuilder {
    /// A pair of reserved curb tracks and sidewalks with zero to two driving lanes on each side.
    pub fn tram(driving_lanes_per_side: u8) -> Result<LanePattern, TramOptionError> {
        if driving_lanes_per_side > 2 {
            return Err(TramOptionError::UnsupportedLayout);
        }
        let mut side = vec![(LaneKind::Driving, Self::new().speed_limit); usize::from(driving_lanes_per_side)];
        side.extend([(LaneKind::Tram, Self::new().speed_limit), (LaneKind::Walking, 1.4)]);
        let pattern = LanePattern {
            lanes_forward: side.clone(),
            lanes_backward: side,
            local_one_way: false,
        };
        crate::map::validate_tram_options(&pattern)?;
        Ok(pattern)
    }

    pub const fn new() -> Self {
        LanePatternBuilder {
            n_lanes: 1,
            speed_limit: 9.0,
            sidewalks: RoadSides::Both,
            parking: RoadSides::Both,
            one_way: false,
            rail: false,
        }
    }

    pub const fn local_one_way(curb_parking: bool) -> Self {
        Self::new()
            .one_way(true)
            .parking(curb_parking)
            .speed_limit(7.0)
    }

    pub const fn n_lanes(mut self, n_lanes: u32) -> Self {
        self.n_lanes = if n_lanes > 10 { 10 } else { n_lanes };
        self
    }

    pub const fn sidewalks(self, sidewalks: bool) -> Self {
        self.sidewalk_sides(RoadSides::new(sidewalks, sidewalks))
    }

    pub const fn sidewalk_sides(mut self, sidewalks: RoadSides) -> Self {
        self.sidewalks = sidewalks;
        self
    }

    pub const fn speed_limit(mut self, limit: f32) -> Self {
        self.speed_limit = limit;
        self
    }

    pub const fn parking(self, parking: bool) -> Self {
        self.parking_sides(RoadSides::new(parking, parking))
    }

    /// A one-way road parks along the side its traffic drives on, so only `Right` and `Both` keep curb parking there.
    pub const fn parking_sides(mut self, parking: RoadSides) -> Self {
        self.parking = parking;
        self
    }

    pub const fn one_way(mut self, one_way: bool) -> Self {
        self.one_way = one_way;
        self
    }

    pub const fn rail(mut self, rail: bool) -> Self {
        self.rail = rail;
        self
    }

    pub fn width(self) -> f32 {
        if self.rail {
            let wayf = if self.one_way { 1.0 } else { 2.0 };
            return self.n_lanes as f32 * LaneKind::Rail.width() * wayf;
        }

        let (sidewalks, parking) = self.curb_sides();
        let wayf = if self.one_way { 1.0 } else { 2.0 };
        let mut w = LaneKind::Walking.width() * sidewalks.count() as f32;
        w += LaneKind::Parking.width() * parking.count() as f32;
        w += self.n_lanes as f32 * wayf * LaneKind::Driving.width();
        w + 0.5
    }

    /// The sidewalk and parking sides the built pattern has.
    fn curb_sides(self) -> (RoadSides, RoadSides) {
        if self.n_lanes == 0 {
            return (RoadSides::Both, RoadSides::None);
        }
        let parking = if self.one_way {
            RoadSides::new(false, self.parking.right())
        } else {
            self.parking
        };
        (self.sidewalks, parking)
    }

    pub fn build(self) -> LanePattern {
        let (sidewalks, parking) = self.curb_sides();

        let mut backward = if self.one_way {
            vec![]
        } else {
            (0..self.n_lanes).map(|_| LaneKind::Driving).collect()
        };

        let mut forward: Vec<_> = (0..self.n_lanes).map(|_| LaneKind::Driving).collect();

        if parking.left() {
            backward.push(LaneKind::Parking);
        }
        if parking.right() {
            forward.push(LaneKind::Parking);
        }

        if sidewalks.left() {
            backward.push(LaneKind::Walking);
        }
        if sidewalks.right() {
            forward.push(LaneKind::Walking);
        }

        if self.rail {
            backward = if self.one_way {
                vec![]
            } else {
                (0..self.n_lanes).map(|_| LaneKind::Rail).collect()
            };
            forward = (0..self.n_lanes).map(|_| LaneKind::Rail).collect();
        }

        LanePattern {
            lanes_backward: backward
                .into_iter()
                .map(|x| (x, self.speed_limit))
                .collect(),
            lanes_forward: forward.into_iter().map(|x| (x, self.speed_limit)).collect(),
            local_one_way: false,
        }
    }
}

impl Lane {
    pub fn make(
        parent: &mut Road,
        store: &mut Lanes,
        kind: LaneKind,
        speed_limit: f32,
        direction: LaneDirection,
        dist_from_bottom: f32,
    ) -> LaneID {
        let (src, dst) = match direction {
            LaneDirection::Forward => (parent.src, parent.dst),
            LaneDirection::Backward => (parent.dst, parent.src),
        };

        store.insert_with_key(|id| Lane {
            id,
            parent: parent.id,
            src,
            dst,
            kind,
            points: parent.points().clone(),
            dist_from_bottom,
            control: TrafficControl::Always,
            speed_limit,
        })
    }

    pub fn get_inter_node_pos(&self, id: IntersectionID) -> Vec3 {
        match (id, self.points.as_slice()) {
            (x, [p, ..]) if x == self.src => *p,
            (x, [.., p]) if x == self.dst => *p,
            _ => panic!("Oh no"),
        }
    }

    /// The lane centre at a vertex of the source-to-destination deck. Offset uses
    /// the sign convention of `lane_centre_offset`. Neighbours come from the full
    /// deck so callers can skip vertices without changing the elbow geometry.
    pub fn centre_point(deck: &PolyLine3, index: usize, offset: f32) -> Option<Vec3> {
        let point = *deck.get(index)?;
        if index == 0 {
            return Some(point + (-deck.first_dir()?.perp_up()) * offset);
        }
        if index == deck.len() - 1 {
            return Some(point + (-deck.last_dir()?.perp_up()) * offset);
        }

        let x = (point - deck[index - 1]).xy().try_normalize()?;
        let y = (point - deck[index + 1]).xy().try_normalize()?;
        let dir = match (x + y).try_normalize() {
            Some(v) => {
                let d = x.perp_dot(y);
                if d.abs() < 0.01 {
                    -x.perpendicular()
                } else if d < 0.0 {
                    -v
                } else {
                    v
                }
            }
            None => -x.perpendicular(),
        };
        let mul = 1.0 + (1.0 + x.dot(y).min(0.0)) * (std::f32::consts::SQRT_2 - 1.0);
        let normal = mul * offset * dir;
        Some(point + normal.z0())
    }

    pub fn gen_pos(&mut self, parent_road: &Road) {
        let offset = lane_centre_offset(self.kind, self.dist_from_bottom, parent_road.width);
        let deck = parent_road.interfaced_points();
        let first = unwrap_retlog!(
            Self::centre_point(deck, 0, offset),
            "not enough points in interfaced points"
        );
        self.points.clear_push(first);
        self.points.reserve(deck.len() - 1);

        let last_index = deck.len() - 1;
        for index in 1..last_index {
            let point = unwrap_contlog!(
                Self::centre_point(deck, index, offset),
                "elbow too close to an adjacent point"
            );
            self.points.push(point);
        }
        let last = unwrap_retlog!(
            Self::centre_point(deck, last_index, offset),
            "not enough points in interfaced points"
        );
        self.points.push(last);

        if self.dst == parent_road.src {
            self.points.reverse();
        }
    }

    pub fn control_point(&self) -> Vec3 {
        self.points.last()
    }

    pub fn dir_from(&self, i: IntersectionID) -> TraverseDirection {
        if self.src == i {
            TraverseDirection::Forward
        } else {
            TraverseDirection::Backward
        }
    }

    /// Returns the vector pointing to the lane from the intersection center
    pub fn orientation_from(&self, id: IntersectionID) -> Vec2 {
        if id == self.src {
            self.points.first_dir().unwrap_or(Vec3::X).xy()
        } else {
            -self.points.last_dir().unwrap_or(Vec3::X).xy()
        }
    }
}

debug_inspect_impl!(LaneID);

#[cfg(test)]
#[test]
fn p8_tram_map_curb_options_lock_tracks_and_sidewalks() {
    let pattern = LanePatternBuilder::tram(1).unwrap();
    assert!(!pattern.allows_curb_parking(RoadSides::Both));
    assert!(pattern.with_curbs(RoadSides::Both, RoadSides::Both).is_none());
    assert!(pattern.with_curbs(RoadSides::None, RoadSides::Right).is_none());
    assert_eq!(
        pattern.with_curbs(RoadSides::None, RoadSides::Both),
        Some(pattern)
    );
}
