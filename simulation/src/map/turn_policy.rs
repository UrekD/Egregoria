use crate::map::{
    Intersection, IntersectionID, LaneID, LaneKind, Lanes, RoadID, RoadSide, Roads, TurnID,
    TurnKind,
};
use egui_inspect::{Inspect, OptionDefault};
use geom::{pseudo_angle, vec2, Vec2};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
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

        for &source in &inter.roads {
            for &(src, kind) in roads[source].incoming_lanes_to(inter.id) {
                if kind != LaneKind::Tram {
                    continue;
                }
                for &destination in &inter.roads {
                    if source == destination {
                        continue;
                    }
                    for &(dst, kind) in roads[destination].outgoing_lanes_from(inter.id) {
                        if kind == LaneKind::Tram
                            && Self::compatible_turn_sharpness_rail(
                                lanes[src].orientation_from(inter.id),
                                lanes[dst].orientation_from(inter.id),
                            )
                        {
                            turns.push((TurnID::new(inter.id, src, dst, false), TurnKind::Tram));
                        }
                    }
                }
            }
        }

        self.generate_walking_turns(inter, roads, &mut turns);

        turns
    }
}
