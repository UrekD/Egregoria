use crate::map::{
    Intersection, IntersectionID, LaneKind, LightPolicy, Map, ProjectFilter, ProjectKind, RoadID,
    Roads, TurnID, TurnKind,
};
use crate::transportation::junction_admission::segments_close;
use crate::transportation::VehicleKind;
use crate::world_command::{bounded_command_vec, PrepareBudget, Rejection};
use geom::{PolyLine3, Segment3, Vec3, AABB};
use serde::{Deserialize, Serialize};

const MAX_APPROACH_RULES: usize = 32;
const MAX_FORBIDDEN_TURNS: usize = 256;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum ApproachRole {
    Priority,
    Yield,
    Stop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JunctionRuleError {
    Limit,
    MissingJunction,
    InvalidApproach,
    InvalidTurn,
    DuplicateApproach,
    DuplicateTurn,
    Signalized,
    RailConflict,
    TramJunctionPolicy,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(try_from = "JunctionRulesWire")]
pub struct JunctionRules {
    approaches: Vec<(RoadID, ApproachRole)>,
    forbidden: Vec<TurnID>,
}

#[derive(Deserialize)]
struct JunctionRulesWire {
    #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_APPROACH_RULES>")]
    approaches: Vec<(RoadID, ApproachRole)>,
    #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_FORBIDDEN_TURNS>")]
    forbidden: Vec<TurnID>,
}

impl TryFrom<JunctionRulesWire> for JunctionRules {
    type Error = &'static str;

    fn try_from(wire: JunctionRulesWire) -> Result<Self, Self::Error> {
        Self::new(wire.approaches, wire.forbidden).map_err(|_| "invalid junction rule list")
    }
}

impl JunctionRules {
    pub fn new(
        mut approaches: Vec<(RoadID, ApproachRole)>,
        mut forbidden: Vec<TurnID>,
    ) -> Result<Self, JunctionRuleError> {
        if approaches.len() > MAX_APPROACH_RULES || forbidden.len() > MAX_FORBIDDEN_TURNS {
            return Err(JunctionRuleError::Limit);
        }
        approaches.sort_unstable_by_key(|&(road, _)| road);
        forbidden.sort_unstable();
        if approaches.windows(2).any(|pair| pair[0].0 == pair[1].0) {
            return Err(JunctionRuleError::DuplicateApproach);
        }
        if forbidden.windows(2).any(|pair| pair[0] == pair[1]) {
            return Err(JunctionRuleError::DuplicateTurn);
        }
        Ok(Self {
            approaches,
            forbidden,
        })
    }

    pub fn approaches(&self) -> &[(RoadID, ApproachRole)] {
        &self.approaches
    }

    pub fn forbidden(&self) -> &[TurnID] {
        &self.forbidden
    }

    pub fn is_empty(&self) -> bool {
        self.approaches.is_empty() && self.forbidden.is_empty()
    }

    pub fn role(&self, road: RoadID) -> Option<ApproachRole> {
        let index = self
            .approaches
            .binary_search_by_key(&road, |&(id, _)| id)
            .ok()?;
        Some(self.approaches[index].1)
    }

    pub fn allows(&self, turn: TurnID) -> bool {
        self.forbidden.binary_search(&turn).is_err()
    }

    pub fn validate(&self, map: &Map, junction: IntersectionID) -> Result<(), JunctionRuleError> {
        let inter = map
            .get(junction)
            .ok_or(JunctionRuleError::MissingJunction)?;
        validate_tram_policy(inter, map.roads(), Some(self))
            .map_err(|_| JunctionRuleError::TramJunctionPolicy)?;
        if inter.roads.len() > MAX_APPROACH_RULES {
            return Err(JunctionRuleError::Limit);
        }
        for &(road, _) in &self.approaches {
            if !inter.roads.contains(&road)
                || !map.get(road).is_some_and(|road| {
                    road.incoming_lanes_to(junction)
                        .iter()
                        .any(|&(_, kind)| kind.vehicles())
                })
            {
                return Err(JunctionRuleError::InvalidApproach);
            }
        }
        for &turn in &self.forbidden {
            if turn.parent != junction
                || turn.bidirectional
                || !inter
                    .raw_turn(turn)
                    .is_some_and(|turn| turn.kind == TurnKind::Driving)
            {
                return Err(JunctionRuleError::InvalidTurn);
            }
        }
        if !self.approaches.is_empty() {
            if self.effective_mode(map, junction) == Some(LightPolicy::Lights) {
                return Err(JunctionRuleError::Signalized);
            }
            if inter
                .roads
                .iter()
                .filter_map(|&id| map.get(id))
                .any(|road| road.lanes_iter().any(|(_, kind)| kind.is_rail()))
            {
                return Err(JunctionRuleError::RailConflict);
            }
        }
        Ok(())
    }

    pub(crate) fn effective_mode(
        &self,
        map: &Map,
        junction: IntersectionID,
    ) -> Option<LightPolicy> {
        resolved_mode(map, junction)
    }

    pub(crate) fn check_rail_sweeps(
        &self,
        map: &Map,
        junction: IntersectionID,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        if self.approaches.is_empty() {
            return Ok(());
        }
        const MAX_RAIL_SWEEP_WORK: usize = 16_384;
        let allowance = (*budget.road_work_remaining()).min(MAX_RAIL_SWEEP_WORK);
        let mut local = PrepareBudget::for_preview(allowance);
        let result = Self::check_rail_sweeps_bounded(map, junction, &mut local);
        budget.spend_road_work(allowance - *local.road_work_remaining())?;
        result
    }

    fn check_rail_sweeps_bounded(
        map: &Map,
        junction: IntersectionID,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        let inter = map.get(junction).ok_or(Rejection::MissingReference)?;
        let clearance = (VehicleKind::Bus.width() + LaneKind::Rail.width()) * 0.5 + 0.8;
        let mut bounds = AABB::new_ll_ur(inter.pos.xy(), inter.pos.xy());
        for turn in inter.raw_turns() {
            budget.spend_road_work(turn.points.len() + 1)?;
            for point in turn.points.iter() {
                bounds.ll = bounds.ll.min(point.xy());
                bounds.ur = bounds.ur.max(point.xy());
            }
        }
        let bounds = bounds.expand(clearance);
        let spatial = map.spatial_map();
        spatial
            .reserve_construction_query(bounds, budget.road_work_remaining())
            .map_err(|_| Rejection::RoadWorkLimit)?;

        // A same-deck track needs to participate in admission before it can
        // share the junction. A separate deck keeps its ordinary reservations.
        const VERTICAL_CLEARANCE: f32 = 3.0;
        let scaled_segment = |segment: Segment3| {
            let point = |p: Vec3| p.xy().z(p.z * clearance / VERTICAL_CLEARANCE);
            Segment3::new(point(segment.src), point(segment.dst))
        };
        for candidate in spatial.construction_candidates(bounds, ProjectFilter::ROAD) {
            let ProjectKind::Road(road) = candidate else {
                continue;
            };
            let road = map.get(road).ok_or(Rejection::MissingReference)?;
            budget.spend_road_work(road.n_lanes() + 1)?;
            for (id, kind) in road.lanes_iter() {
                if !kind.is_rail() {
                    continue;
                }
                let rail = map.get(id).ok_or(Rejection::MissingReference)?;
                for turn in inter.raw_turns().filter(|turn| turn.kind != TurnKind::Rail) {
                    budget.spend_road_work(1)?;
                    for a in turn.points.segments() {
                        let a = scaled_segment(a);
                        for b in rail.points.segments() {
                            budget.spend_road_work(1)?;
                            if segments_close(a, scaled_segment(b), clearance * clearance) {
                                return Err(Rejection::InvalidJunctionRules(
                                    JunctionRuleError::RailConflict,
                                ));
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

/// Guard the inverse edit order: a newly constructed track cannot overlap
/// the swept movements of a controller already on the map.
pub(crate) fn check_new_rail_sweeps(
    map: &Map,
    deck: &PolyLine3,
    road_width: f32,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let first = deck.first().xy();
    let mut bounds = AABB::new_ll_ur(first, first);
    budget.spend_road_work(deck.len())?;
    for point in deck.iter() {
        bounds.ll = bounds.ll.min(point.xy());
        bounds.ur = bounds.ur.max(point.xy());
    }
    // A curved lane can be offset by its full miter. Use the deck envelope
    // so every possible rail lane in the final road is covered.
    let clearance =
        VehicleKind::Bus.width() * 0.5 + road_width * std::f32::consts::FRAC_1_SQRT_2 + 0.8;
    let scaled = |segment: Segment3| {
        let scale = |p: Vec3| p.xy().z(p.z * clearance / 3.0);
        Segment3::new(scale(segment.src), scale(segment.dst))
    };
    for id in map.configured_junctions() {
        budget.spend_road_work(1)?;
        let junction = &map.intersections()[id];
        if !bounds
            .expand(junction.radius + clearance)
            .contains(junction.pos.xy())
        {
            continue;
        }
        for turn in junction
            .raw_turns()
            .filter(|turn| turn.kind != TurnKind::Rail)
        {
            budget.spend_road_work(1)?;
            for rail in deck.segments() {
                budget.spend_road_work(1)?;
                let rail = scaled(rail);
                for crossing in turn.points.segments() {
                    budget.spend_road_work(1)?;
                    if segments_close(rail, scaled(crossing), clearance * clearance) {
                        return Err(Rejection::InvalidJunctionRules(
                            JunctionRuleError::RailConflict,
                        ));
                    }
                }
            }
        }
    }
    Ok(())
}

/// Resolve the same arm groups for both lane controls and rule validation.
pub fn resolved_mode(map: &Map, junction: IntersectionID) -> Option<LightPolicy> {
    let junction = map.get(junction)?;
    Some(junction.light_policy.resolve_at(junction, map.roads()))
}

pub(super) fn tram_requires_lights(junction: &Intersection, roads: &Roads) -> bool {
    if super::turn_policy::tram_arm_count(junction, roads) == 0 {
        return false;
    }
    junction
        .roads
        .iter()
        .filter(|&&id| {
            roads.get(id).is_some_and(|road| {
                road.incoming_lanes_to(junction.id)
                    .iter()
                    .any(|&(_, kind)| kind.needs_light() || kind.is_tram())
            })
        })
        .take(3)
        .count()
        == 3
}

pub(in crate::map) fn validate_tram_policy(
    junction: &Intersection,
    roads: &Roads,
    rules: Option<&JunctionRules>,
) -> Result<(), Rejection> {
    if super::turn_policy::tram_arm_count(junction, roads) == 0 {
        return Ok(());
    }
    if junction.is_roundabout()
        || (tram_requires_lights(junction, roads)
            && (matches!(
                junction.light_policy,
                LightPolicy::NoLights | LightPolicy::StopSigns
            ) || rules.is_some_and(|rules| !rules.approaches().is_empty())))
    {
        return Err(Rejection::TramJunctionPolicy);
    }
    Ok(())
}

pub(in crate::map) fn repair_tram_policy(junction: &mut Intersection, roads: &Roads) {
    if super::turn_policy::tram_arm_count(junction, roads) == 0 {
        return;
    }
    junction.turn_policy.roundabout = None;
    if matches!(junction.light_policy, LightPolicy::NoLights | LightPolicy::StopSigns)
        && tram_requires_lights(junction, roads)
    {
        junction.light_policy = LightPolicy::Lights;
    }
}

pub(super) fn check_building_tram_clearance(
    map: &Map,
    building: &super::Building,
    work: &mut usize,
) -> Result<(), Rejection> {
    use super::turn_policy::{spend_tram_work, TramSweep, TRAM_BODY_LENGTH};
    use geom::Shape;
    use std::collections::BTreeSet;

    // The sweep includes braking and tail clearance on the adjoining roads.
    let bounds = building.obb.bbox().expand(TRAM_BODY_LENGTH);
    let spatial = map.spatial_map();
    spatial.reserve_construction_query(bounds, work)
        .map_err(|_| Rejection::TransitWorkLimit)?;
    let mut junctions = BTreeSet::new();
    for candidate in spatial.construction_candidates(bounds, ProjectFilter::ROAD | ProjectFilter::INTER) {
        spend_tram_work(work, 1)?;
        match candidate {
            ProjectKind::Intersection(id) => { junctions.insert(id); }
            ProjectKind::Road(id) => {
                let road = &map.roads()[id];
                if road.lanes_iter().any(|(_, kind)| kind.is_tram()) {
                    junctions.extend([road.src, road.dst]);
                }
            }
            _ => {}
        }
    }
    let span = building_vertical_span(building, work)?;
    for junction in junctions {
        for turn in map.intersections()[junction].turns() {
            spend_tram_work(work, 1)?;
            if turn.kind == TurnKind::Tram
                && TramSweep::new(turn, map.lanes(), TRAM_BODY_LENGTH, work)?
                    .intersects_building(&building.obb, span, work)?
            {
                return Err(Rejection::TramClearance);
            }
        }
    }
    Ok(())
}

fn building_vertical_span(building: &super::Building, work: &mut usize) -> Result<[f32; 2], Rejection> {
    let mut top = building.height;
    for (face, _) in &building.mesh.faces {
        super::turn_policy::spend_tram_work(work, face.len() + 1)?;
        for point in face {
            top = top.max(point.z);
        }
    }
    Ok([building.height, top])
}

/// Check either construction order against existing track on the same deck.
pub(in crate::map) fn check_rail_tram_path(
    map: &Map,
    deck: &PolyLine3,
    kind: LaneKind,
    excluded_road: Option<RoadID>,
    work: &mut usize,
) -> Result<(), Rejection> {
    use super::turn_policy::spend_tram_work;
    let other = match kind {
        LaneKind::Rail => LaneKind::Tram,
        LaneKind::Tram => LaneKind::Rail,
        _ => return Ok(()),
    };
    let clearance = (kind.width() + other.width()) * 0.5;
    let Some(first) = deck.get(0) else {
        return Err(Rejection::TramClearance);
    };
    spend_tram_work(work, deck.len())?;
    let bounds = deck
        .iter()
        .fold(AABB::new_ll_ur(first.xy(), first.xy()), |mut bounds, p| {
            bounds.ll = bounds.ll.min(p.xy());
            bounds.ur = bounds.ur.max(p.xy());
            bounds
        })
        .expand(clearance);
    let spatial = map.spatial_map();
    spatial
        .reserve_construction_query(bounds, work)
        .map_err(|_| Rejection::TransitWorkLimit)?;
    let filter = if kind.is_tram() {
        ProjectFilter::ROAD | ProjectFilter::INTER
    } else {
        ProjectFilter::ROAD
    };
    for item in spatial.construction_candidates(bounds, filter) {
        match item {
            ProjectKind::Road(id) if Some(id) != excluded_road => {
                let road = map.get(id).ok_or(Rejection::MissingReference)?;
                spend_tram_work(work, road.n_lanes() + 1)?;
                for (lane, _) in road.lanes_iter().filter(|&(_, kind)| kind == other) {
                    let path = &map.get(lane).ok_or(Rejection::MissingReference)?.points;
                    check_track_paths(deck, path, clearance, work)?;
                }
            }
            ProjectKind::Intersection(id) => {
                let junction = map.get(id).ok_or(Rejection::MissingReference)?;
                spend_tram_work(work, junction.turns().len() + 1)?;
                for turn in junction.turns().filter(|turn| turn.kind == TurnKind::Rail) {
                    check_track_paths(deck, &turn.points, clearance, work)?;
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn check_track_paths(
    a: &PolyLine3,
    b: &PolyLine3,
    clearance: f32,
    work: &mut usize,
) -> Result<(), Rejection> {
    super::turn_policy::spend_tram_work(work, a.len().saturating_mul(b.len()))?;
    let height_scale = clearance / 3.0;
    let scale = |point: Vec3| point.xy().z(point.z * height_scale);
    for a in a.segments() {
        let a = Segment3::new(scale(a.src), scale(a.dst));
        for b in b.segments() {
            let b = Segment3::new(scale(b.src), scale(b.dst));
            if segments_close(a, b, clearance * clearance) {
                return Err(Rejection::RailTramConflict);
            }
        }
    }
    Ok(())
}

/// Resolve hard-clearance checks which need the surrounding map, after the
/// local lane and turn checks have passed.
pub(in crate::map) fn check_tram_surroundings(
    map: &Map,
    sweep: &super::turn_policy::TramSweep,
    excluded_arms: &[RoadID],
    work: &mut usize,
) -> Result<(), Rejection> {
    use super::turn_policy::spend_tram_work;
    let spatial = map.spatial_map();
    let bounds = sweep.bounds();
    spatial
        .reserve_construction_query(bounds, work)
        .map_err(|_| Rejection::TransitWorkLimit)?;
    for item in spatial.construction_candidates(
        bounds,
        ProjectFilter::ROAD | ProjectFilter::BUILDING | ProjectFilter::INTER,
    ) {
        spend_tram_work(work, 1)?;
        match item {
            ProjectKind::Road(id) if !excluded_arms.contains(&id) => {
                let road = map.get(id).ok_or(Rejection::MissingReference)?;
                for (id, kind) in road.lanes_iter() {
                    if !matches!(
                        kind,
                        LaneKind::Rail | LaneKind::Walking | LaneKind::Parking | LaneKind::Biking
                    ) {
                        continue;
                    }
                    if sweep.intersects_path(
                        &map.lanes()[id].points,
                        kind.width() * 0.5,
                        3.0,
                        work,
                    )? {
                        return Err(if kind.is_rail() {
                            Rejection::RailTramConflict
                        } else {
                            Rejection::TramClearance
                        });
                    }
                }
            }
            ProjectKind::Building(id) => {
                let building = map.get(id).ok_or(Rejection::MissingReference)?;
                if sweep.intersects_building(&building.obb, building_vertical_span(building, work)?, work)? {
                    return Err(Rejection::TramClearance);
                }
            }
            ProjectKind::Intersection(id) => {
                let junction = map.get(id).ok_or(Rejection::MissingReference)?;
                spend_tram_work(work, junction.turns().len())?;
                for turn in junction.turns().filter(|turn| turn.kind == TurnKind::Rail) {
                    if sweep.intersects_path(&turn.points, LaneKind::Rail.width() * 0.5, 3.0, work)? {
                        return Err(Rejection::RailTramConflict);
                    }
                }
                if let Some(ring) = junction.roundabout_geometry() {
                    if sweep.intersects_island(ring.center, ring.island_radius(), work)? {
                        return Err(Rejection::TramClearance);
                    }
                }
            }
            _ => {}
        }
    }
    sweep.check_terrain(map.environment(), work)
}

#[derive(Copy, Clone, Serialize, Deserialize)]
pub enum TrafficBehavior {
    RED,
    ORANGE,
    GREEN,
    STOP,
}

impl TrafficBehavior {
    pub fn is_red(self) -> bool {
        matches!(self, TrafficBehavior::RED)
    }
}

#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
pub struct TrafficLightSchedule {
    period: u16,
    green: u16,
    orange: u16,
    red: u16,
    offset: u16,
}

impl TrafficLightSchedule {
    pub fn from_basic(green: u16, orange: u16, red: u16, offset: u16) -> Self {
        Self {
            period: green + orange + red,
            green,
            orange,
            red,
            offset,
        }
    }
}

#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
pub enum TrafficControl {
    Always,
    Light(TrafficLightSchedule),
    StopSign,
}

impl TrafficControl {
    pub fn is_always(&self) -> bool {
        matches!(self, TrafficControl::Always)
    }

    pub fn is_stop_sign(&self) -> bool {
        matches!(self, TrafficControl::StopSign)
    }

    pub fn is_light(&self) -> bool {
        matches!(self, TrafficControl::Light(_))
    }

    pub fn get_behavior(&self, seconds: u32) -> TrafficBehavior {
        match self {
            TrafficControl::Always => TrafficBehavior::GREEN,
            TrafficControl::Light(schedule) => {
                let remainder =
                    ((seconds % schedule.period as u32) as u16 + schedule.offset) % schedule.period;
                if remainder < schedule.green {
                    TrafficBehavior::GREEN
                } else if remainder < schedule.green + schedule.orange {
                    TrafficBehavior::ORANGE
                } else {
                    TrafficBehavior::RED
                }
            }
            TrafficControl::StopSign => TrafficBehavior::STOP,
        }
    }
}
