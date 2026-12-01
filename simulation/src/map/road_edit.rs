use crate::economy::Government;
use crate::map::{
    lane_centre_offset, ConnectionError, IntersectionID, JunctionRules, Lane, LaneDirection, LaneID,
    LaneKind, LanePattern, LanePatternBuilder, Map, PreparedEffects, ProjectFilter, ProjectKind,
    Road, RoadID, RoadSides, TraverseKind, TurnID, MAX_CONFIGURED_JUNCTIONS,
};
use crate::transportation::junction_admission::JunctionAdmission;
use crate::world_command::{PrepareBudget, Rejection};
use crate::Simulation;
use geom::{BoldLine, Intersect, PolyLine3, Shape, AABB};
use prototypes::Money;
use serde::{Deserialize, Serialize};
use slotmapd::Key;

const MAX_PROFILE_POINTS: usize = 65_536;
const MAX_LANES: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RoadEditStamp(u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RoadQuote(u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct JunctionEditStamp(u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JunctionEditPreview {
    pub junction: IntersectionID,
    pub stamp: JunctionEditStamp,
    pub quote: RoadQuote,
    pub cost: Money,
    pub changed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JunctionEditReceipt {
    pub junction: IntersectionID,
    pub stamp: JunctionEditStamp,
    pub quote: RoadQuote,
    pub status: RoadEditStatus,
}

pub(crate) struct PreparedJunctionEdit {
    pub(crate) preview: JunctionEditPreview,
    rules: JunctionRules,
    map_identity: u64,
    policy_revision: u64,
}

impl PreparedJunctionEdit {
    pub(crate) fn commit(self, sim: &mut Simulation) -> Result<JunctionEditReceipt, Rejection> {
        let mut map = sim.map_mut();
        let junction = self.preview.junction;
        if map.identity() != self.map_identity
            || map.junction_policy_revision() != self.policy_revision
            || junction_stamp(&map, junction, map.junction_rules(junction))? != self.preview.stamp
        {
            return Err(Rejection::StaleRoadEdit);
        }
        let status = if self.preview.changed {
            map.install_junction_rules(junction, self.rules);
            sim.write::<JunctionAdmission>().reset_junction(junction);
            RoadEditStatus::Applied
        } else {
            RoadEditStatus::NoChange
        };
        let stamp = junction_stamp(&map, junction, map.junction_rules(junction))?;
        Ok(JunctionEditReceipt {
            junction,
            stamp,
            quote: self.preview.quote,
            status,
        })
    }
}

pub fn junction_edit_stamp(
    sim: &Simulation,
    junction: IntersectionID,
    budget: &mut PrepareBudget,
) -> Result<JunctionEditStamp, Rejection> {
    let map = sim.map();
    reserve_junction(&map, junction, budget)?;
    junction_stamp(&map, junction, map.junction_rules(junction))
}

pub fn preview_junction_edit(
    sim: &Simulation,
    junction: IntersectionID,
    expected: JunctionEditStamp,
    rules: &JunctionRules,
    budget: &mut PrepareBudget,
) -> Result<JunctionEditPreview, Rejection> {
    Ok(prepare_junction_edit(sim, junction, expected, rules, budget)?.preview)
}

pub(crate) fn prepare_junction_edit(
    sim: &Simulation,
    junction: IntersectionID,
    expected: JunctionEditStamp,
    rules: &JunctionRules,
    budget: &mut PrepareBudget,
) -> Result<PreparedJunctionEdit, Rejection> {
    let map = sim.map();
    reserve_junction(&map, junction, budget)?;
    let previous = map.junction_rules(junction);
    let stamp = junction_stamp(&map, junction, previous)?;
    if stamp != expected {
        return Err(Rejection::StaleRoadEdit);
    }
    map.authorize_land_effects(PreparedEffects::Junction(junction))?;
    rules
        .validate(&map, junction)
        .map_err(Rejection::InvalidJunctionRules)?;
    let changed = previous.map_or(!rules.is_empty(), |previous| previous != rules);
    if changed {
        if previous.is_none() && map.junction_rule_count() >= MAX_CONFIGURED_JUNCTIONS {
            return Err(Rejection::RoadWorkLimit);
        }
        let old_roles = previous.map_or(&[][..], JunctionRules::approaches);
        let old_mask = previous.map_or(&[][..], JunctionRules::forbidden);
        let new_mask: Vec<_> = rules
            .forbidden()
            .iter()
            .copied()
            .filter(|turn| old_mask.binary_search(turn).is_err())
            .collect();
        let roles_changed = old_roles != rules.approaches();
        rules.check_rail_sweeps(&map, junction, budget)?;
        verify_junction_handoff(sim, &map, junction, rules, &new_mask, roles_changed, budget)?;
    }
    let next = junction_stamp(&map, junction, (!rules.is_empty()).then_some(rules))?;
    let quote = RoadQuote(common::hash_u64((junction, stamp.0, next.0)));
    Ok(PreparedJunctionEdit {
        preview: JunctionEditPreview {
            junction,
            stamp,
            quote,
            cost: Money::ZERO,
            changed,
        },
        rules: rules.clone(),
        map_identity: map.identity(),
        policy_revision: map.junction_policy_revision(),
    })
}

pub(super) fn reserve_junction(
    map: &Map,
    junction: IntersectionID,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let intersection = map.get(junction).ok_or(Rejection::MissingReference)?;
    if intersection.roads.len() > 32 || intersection.raw_turns().len() > 4096 {
        return Err(Rejection::RoadWorkLimit);
    }
    budget.spend_road_work(intersection.roads.len() * MAX_LANES + 1)?;
    let mut points = 0usize;
    for turn in intersection.raw_turns() {
        points = points.saturating_add(turn.points.len());
        if points > MAX_PROFILE_POINTS {
            return Err(Rejection::RoadWorkLimit);
        }
        budget.spend_road_work(1 + turn.points.len().saturating_mul(4))?;
    }
    Ok(())
}

fn junction_stamp(
    map: &Map,
    junction: IntersectionID,
    rules: Option<&JunctionRules>,
) -> Result<JunctionEditStamp, Rejection> {
    let intersection = map.get(junction).ok_or(Rejection::MissingReference)?;
    let graph = common::hash_iter(intersection.raw_turns().map(|turn| {
        (
            turn.id,
            turn.kind as u8,
            common::hash_iter(
                turn.points
                    .iter()
                    .map(|p| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits())),
            ),
        )
    }));
    Ok(JunctionEditStamp(common::hash_u64((
        junction,
        &intersection.roads,
        intersection.light_policy as u8,
        graph,
        rules,
    ))))
}

fn verify_junction_handoff(
    sim: &Simulation,
    map: &Map,
    junction: IntersectionID,
    rules: &JunctionRules,
    new_mask: &[TurnID],
    roles_changed: bool,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let admission = sim.read::<JunctionAdmission>();
    budget.spend_road_work(
        admission
            .crossing_count()
            .saturating_mul(new_mask.len().max(1)),
    )?;
    if (roles_changed && admission.crossing_junction(junction))
        || new_mask.iter().any(|&turn| admission.crossing_turn(turn))
    {
        return Err(Rejection::BusyConflict);
    }
    let world = sim.world();
    budget.spend_road_work(world.vehicles.len().saturating_mul(new_mask.len().max(1)))?;
    for (_, vehicle) in world.vehicles.iter() {
        let extent = vehicle.vehicle.kind.width() * 0.5;
        if occupied_junction_edit(
            map,
            junction,
            &vehicle.it,
            vehicle.trans.pos,
            extent,
            roles_changed,
            new_mask,
        ) {
            return Err(Rejection::BusyConflict);
        }
    }
    if roles_changed {
        let intersection = map.get(junction).ok_or(Rejection::MissingReference)?;
        for &road in &intersection.roads {
            map.mutable_object(road.into())?;
        }
        budget.spend_road_work(world.humans.len())?;
        if world.humans.values().any(|human| {
            human.location == crate::transportation::Location::Outside
                && occupied_junction_edit(
                    map,
                    junction,
                    &human.it,
                    human.trans.pos,
                    0.3,
                    true,
                    new_mask,
                )
        }) {
            return Err(Rejection::BusyConflict);
        }
    }
    // Preserve service reachability before admitting any edit to its graph.
    // Replacing each removed edge with a legal directed path preserves all
    // existing route pairs, including lines whose vehicles are currently idle.
    for &turn in new_mask {
        for lane in [turn.src, turn.dst] {
            let road = map.get(lane).ok_or(Rejection::MissingReference)?.parent;
            map.mutable_object(road.into())?;
        }
        if (!sim.read::<crate::map_dynamic::Transit>().lines.is_empty()
            || !world.companies.is_empty()
            || !world.freight_stations.is_empty())
            && !has_directed_alternative(map, turn, rules, budget)?
        {
            return Err(Rejection::BusyConflict);
        }
    }
    Ok(())
}

fn occupied_junction_edit(
    map: &Map,
    junction: IntersectionID,
    itinerary: &crate::map_dynamic::Itinerary,
    position: geom::Vec3,
    extent: f32,
    roles_changed: bool,
    new_mask: &[TurnID],
) -> bool {
    let affected = |turn: TurnID| {
        turn.parent == junction && (roles_changed || new_mask.binary_search(&turn).is_ok())
    };
    match itinerary.get_travers().map(|path| path.kind) {
        Some(TraverseKind::Turn(turn)) if affected(turn) => return true,
        Some(TraverseKind::Lane(id))
            if roles_changed || new_mask.iter().any(|turn| turn.dst == id) =>
        {
            if let Some(lane) = map.get(id).filter(|lane| lane.src == junction) {
                if lane.points.first().is_close(position, extent) {
                    return true;
                }
            }
        }
        _ => {}
    }
    itinerary
        .get_route()
        .and_then(|route| route.reversed_route.last())
        .is_some_and(|next| {
            matches!(next.kind, TraverseKind::Turn(turn) if affected(turn))
                && itinerary
                    .local_path()
                    .first()
                    .is_some_and(|point| point.is_close(position, extent))
        })
}

fn has_directed_alternative(
    map: &Map,
    removed: TurnID,
    rules: &JunctionRules,
    budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    use std::collections::{BTreeSet, VecDeque};

    let mut visited = BTreeSet::from([removed.src]);
    let mut pending = VecDeque::from([removed.src]);
    while let Some(id) = pending.pop_front() {
        budget.spend_road_work(1)?;
        let lane = map.get(id).ok_or(Rejection::MissingReference)?;
        let inter = map.get(lane.dst).ok_or(Rejection::MissingReference)?;
        for turn in inter.raw_turns() {
            budget.spend_road_work(1)?;
            if turn.id.src != id
                || turn.kind != super::TurnKind::Driving
                || if turn.id.parent == removed.parent {
                    !rules.allows(turn.id)
                } else {
                    !map.allows_turn(turn.id)
                }
            {
                continue;
            }
            if turn.id.dst == removed.dst {
                return Ok(true);
            }
            if visited.insert(turn.id.dst) {
                pending.push_back(turn.id.dst);
            }
        }
    }
    Ok(false)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum RoadUpgrade {
    Replace(LanePattern),
    ReverseOneWay,
}

#[derive(Clone, Debug)]
pub enum RoadEditRequest {
    Upgrade {
        road: RoadID,
        expected: RoadEditStamp,
        change: RoadUpgrade,
    },
    JunctionRules {
        junction: IntersectionID,
        expected: JunctionEditStamp,
        rules: JunctionRules,
    },
}

#[derive(Clone, Debug)]
pub enum RoadEditPreview {
    Upgrade(RoadUpgradePreview),
    JunctionRules(JunctionEditPreview),
}

#[derive(Clone, Debug)]
pub struct RoadUpgradePreview {
    pub road: RoadID,
    pub stamp: RoadEditStamp,
    pub quote: RoadQuote,
    pub cost: Money,
    pub deck: PolyLine3,
    pub retained_lanes: Vec<LaneID>,
    pub attached_buildings: usize,
    pub attached_lots: usize,
    pub changed_lane_costs: usize,
    /// Present for geometry-changing requests while live handoffs are gated.
    pub projected_topology: Option<RoadTopologyPreview>,
}

#[derive(Clone, Debug)]
pub struct RoadTopologyPreview {
    pub junctions: Vec<Vec<geom::Vec3>>,
    pub crosses_water: bool,
    pub affected_roads: Vec<RoadID>,
    pub omitted_roads: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoadEditStatus {
    Applied,
    NoChange,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EditReceipt {
    pub road: RoadID,
    pub status: RoadEditStatus,
    pub stamp: RoadEditStamp,
    pub quote: RoadQuote,
    pub debit: Money,
    pub retained_lanes: Vec<LaneID>,
    pub changed_lane_costs: usize,
}

/// A material stamp is reproducible after loading the same road or replaying its creation.
pub fn road_edit_stamp(
    sim: &Simulation,
    road: RoadID,
    budget: &mut PrepareBudget,
) -> Result<RoadEditStamp, Rejection> {
    let map = sim.map();
    let road = map.get(road).ok_or(Rejection::MissingReference)?;
    reserve_target(road, budget)?;
    stamp(&map, road, &[])
}

pub fn preview_road_edit(
    sim: &Simulation,
    request: &RoadEditRequest,
    budget: &mut PrepareBudget,
) -> Result<RoadEditPreview, Rejection> {
    match request {
        RoadEditRequest::Upgrade {
            road,
            expected,
            change,
        } => preview_road_upgrade(sim, *road, *expected, change, budget)
            .map(RoadEditPreview::Upgrade),
        RoadEditRequest::JunctionRules {
            junction,
            expected,
            rules,
        } => preview_junction_edit(sim, *junction, *expected, rules, budget)
            .map(RoadEditPreview::JunctionRules),
    }
}

pub fn preview_road_upgrade(
    sim: &Simulation,
    road: RoadID,
    expected: RoadEditStamp,
    change: &RoadUpgrade,
    budget: &mut PrepareBudget,
) -> Result<RoadUpgradePreview, Rejection> {
    Ok(prepare_upgrade(sim, road, expected, change, budget)?.preview)
}

pub(crate) struct PreparedRoadEdit {
    pub(crate) preview: RoadUpgradePreview,
    map_identity: u64,
    topology_revision: (u64, u64, u64, u64, usize),
    lane_edits: Vec<(LaneID, f32)>,
    direction_edits: Option<DirectionEdits>,
    curb_edit: Option<CurbEdit>,
    new_stamp: RoadEditStamp,
}

/// Parking and sidewalk lanes added to or dropped from a road whose traffic lanes stay as they are.
pub(super) struct CurbEdit {
    pub(super) width: f32,
    pub(super) remove: Vec<LaneID>,
    pub(super) lanes: Vec<(LaneDirection, CurbLane)>,
    /// What laying the frontage out again on owned land may spend; reserved in preparation.
    pub(super) frontage_work: usize,
}

pub(super) enum CurbLane {
    Retain {
        id: LaneID,
        kind: LaneKind,
        offset: f32,
        speed: f32,
    },
    Add(Lane),
}

struct DirectionEdits {
    remove: Vec<LaneID>,
    lanes: Vec<(LaneDirection, LanePlacement)>,
}

enum LanePlacement {
    Retain { id: LaneID, kind: LaneKind },
    Add(Lane),
}

impl DirectionEdits {
    fn commit(self, map: &mut Map, road: RoadID) {
        for id in self.remove {
            if map.lanes[id].kind == LaneKind::Parking {
                map.parking.remove_spots(id);
            }
            map.lanes.remove(id);
        }
        let lanes = self.lanes.into_iter().map(|(direction, placement)| {
            let (id, kind) = match placement {
                LanePlacement::Retain { id, kind } => (id, kind),
                LanePlacement::Add(mut lane) => {
                    let kind = lane.kind;
                    let id = map.lanes.insert_with_key(|id| {
                        lane.id = id;
                        lane
                    });
                    if kind == LaneKind::Parking {
                        map.parking.generate_spots(&map.lanes[id]);
                    }
                    (id, kind)
                }
            };
            (id, kind, direction)
        });
        map.roads[road].install_lane_keys(lanes);
        map.refresh_driving_road(road);
    }
}

impl PreparedRoadEdit {
    /// The work a curb edit reserved for laying out frontage again; `None` for any other edit.
    #[cfg(test)]
    pub(crate) fn curb_frontage_work(&self) -> Option<usize> {
        self.curb_edit.as_ref().map(|edit| edit.frontage_work)
    }

    pub(crate) fn commit(self, sim: &mut Simulation) -> Result<EditReceipt, Rejection> {
        let Self {
            preview,
            map_identity,
            topology_revision,
            lane_edits,
            direction_edits,
            curb_edit,
            new_stamp,
        } = self;
        if preview.projected_topology.is_some() {
            return Err(Rejection::RoadTopologyUnavailable);
        }
        let mut map = sim.map_mut();
        if map.identity() != map_identity || map.road_preview_revision() != topology_revision {
            return Err(Rejection::StaleRoadEdit);
        }
        let road = map.get(preview.road).ok_or(Rejection::StaleRoadEdit)?;
        if stamp(&map, road, &[])? != preview.stamp {
            return Err(Rejection::StaleRoadEdit);
        }
        if preview.cost > Money::ZERO && sim.read::<Government>().money < preview.cost {
            return Err(Rejection::InsufficientFunds);
        }
        for (id, speed) in lane_edits {
            map.lanes[id].speed_limit = speed;
        }
        let status = if direction_edits.is_some()
            || curb_edit.is_some()
            || preview.changed_lane_costs != 0
        {
            RoadEditStatus::Applied
        } else {
            RoadEditStatus::NoChange
        };
        let new_stamp = if let Some(edits) = direction_edits {
            edits.commit(&mut map, preview.road);
            stamp(&map, &map.roads[preview.road], &[])
                .expect("committed lane plan contains live lane keys")
        } else if let Some(edit) = curb_edit {
            let (src, dst) = (map.roads[preview.road].src, map.roads[preview.road].dst);
            map.install_curb_lanes(preview.road, edit);
            drop(map);
            sim.write::<JunctionAdmission>().reset_junction(src);
            sim.write::<JunctionAdmission>().reset_junction(dst);
            crate::world_command::reanchor_parking(sim, [src, dst]);
            let map = sim.map();
            stamp(&map, &map.roads[preview.road], &[])
                .expect("committed lane plan contains live lane keys")
        } else {
            new_stamp
        };
        Ok(EditReceipt {
            road: preview.road,
            status,
            stamp: new_stamp,
            quote: preview.quote,
            debit: preview.cost,
            retained_lanes: preview.retained_lanes,
            changed_lane_costs: preview.changed_lane_costs,
        })
    }
}

pub(crate) fn prepare_upgrade(
    sim: &Simulation,
    id: RoadID,
    expected: RoadEditStamp,
    change: &RoadUpgrade,
    budget: &mut PrepareBudget,
) -> Result<PreparedRoadEdit, Rejection> {
    if let RoadUpgrade::Replace(pattern) = change {
        validate_pattern(pattern)?;
    }
    let map = sim.map();
    let road = map.get(id).ok_or(Rejection::MissingReference)?;
    reserve_target(road, budget)?;
    let current = stamp(&map, road, &[])?;
    if current != expected {
        return Err(Rejection::StaleRoadEdit);
    }
    let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
    if traffic.properties.protects_surface_road(id) {
        return Err(Rejection::ParkingLotAccess);
    }
    if road.is_walking_path() {
        return Err(Rejection::InvalidRoadPattern);
    }
    let mut existing = road.pattern(map.lanes());
    validate_pattern_layout(&existing)?;
    if map.land_ownership().is_tiled() {
        authorize_road_deck(&map, road, budget)?;
    }
    let pattern = match change {
        RoadUpgrade::Replace(pattern) => pattern,
        RoadUpgrade::ReverseOneWay => {
            let carries_vehicles = |lanes: &[(LaneKind, f32)]| {
                lanes.iter().any(|&(kind, _)| kind == LaneKind::Driving)
            };
            if carries_vehicles(&existing.lanes_forward)
                == carries_vehicles(&existing.lanes_backward)
            {
                return Err(Rejection::InvalidRoadPattern);
            }
            std::mem::swap(&mut existing.lanes_forward, &mut existing.lanes_backward);
            validate_pattern(&existing)?;
            &existing
        }
    };
    let pattern_matches = |lanes: &[(LaneID, LaneKind)], requested: &[(LaneKind, f32)]| {
        lanes.len() == requested.len()
            && lanes
                .iter()
                .zip(requested)
                .all(|((_, current), (kind, _))| current == kind)
    };
    let [forward, backward] = road.directed_lanes();
    let same_geometry = pattern_matches(forward, &pattern.lanes_forward)
        && pattern_matches(backward, &pattern.lanes_backward);
    if !same_geometry && map.active_service_road(id) {
        return Err(Rejection::BusyConflict);
        }
    if !same_geometry
        && [road.src, road.dst].into_iter().any(|id| {
            map.get(id).is_some_and(|joint| {
                joint
                    .roads
                    .iter()
                    .any(|&arm| map.get(arm).is_some_and(Road::is_walking_path))
            })
        })
    {
        return Err(Rejection::FootpathAttached);
    }
    let mut direction_edits = None;
    let mut curb_edit = None;
    let local_reversal = matches!(change, RoadUpgrade::ReverseOneWay) && road.is_local_one_way();
    let (deck, projected_topology, material, retained_lanes, lane_edits) = if same_geometry {
        let retained = road.lanes_iter().map(|(id, _)| id).collect::<Vec<_>>();
        let edits = forward
            .iter()
            .chain(backward)
            .zip(pattern.lanes_forward.iter().chain(&pattern.lanes_backward))
            .filter_map(|(&(id, _), &(_, speed))| {
                (map.lanes[id].speed_limit != speed).then_some((id, speed))
            })
            .collect::<Vec<_>>();
        (road.interfaced_points().clone(), None, 0, retained, edits)
    } else if let Some((plan, retained, edits)) =
        prepare_same_width_directions(sim, &map, road, pattern, local_reversal, budget)?
    {
        let material = common::hash_iter(
            pattern
                .lanes()
                .map(|(kind, direction, speed)| (kind as u8, direction as u8, speed.to_bits())),
        );
        direction_edits = Some(plan);
        (
            road.interfaced_points().clone(),
            None,
            material,
            retained,
            edits,
        )
    } else if let Some(curb) = prepare_curb_edit(sim, &map, road, pattern, budget)? {
        curb_edit = Some(curb.edit);
        (
            curb.deck,
            None,
            curb.material,
            curb.retained,
            curb.speed_edits,
        )
    } else {
        if local_reversal {
            return Err(Rejection::RoadTopologyUnavailable);
        }
        let projection =
            super::prepare_road_replacement(&map, id, pattern, budget.road_work_remaining())
                .map_err(|error| match error {
                    ConnectionError::WorkLimit => Rejection::RoadWorkLimit,
                    ConnectionError::LandDenied(reason) => Rejection::LandDenied(reason),
                    error => Rejection::WaterConnection(error),
                })?;
        if projection
            .reclipped_roads
            .iter()
            .any(|&road| traffic.properties.protects_surface_road(road))
        {
            return Err(Rejection::ParkingLotAccess);
        }
        let topology = RoadTopologyPreview {
            junctions: projection.preview.junctions,
            crosses_water: projection.preview.crosses_water,
            affected_roads: projection.affected_roads,
            omitted_roads: projection.affected_roads_omitted,
        };
        let pattern_key = common::hash_iter(
            pattern
                .lanes()
                .map(|(kind, dir, speed)| (kind as u8, dir as u8, speed.to_bits())),
        );
        (
            projection.preview.deck,
            Some(topology),
            common::hash_u64((projection.material, pattern_key)),
            Vec::new(),
            Vec::new(),
        )
    };
    let cost = if same_geometry && lane_edits.is_empty() {
        Money::ZERO
    } else {
        let length = road
            .points()
            .segments()
            .map(|s| s.src.distance(s.dst))
            .sum();
        match &curb_edit {
            Some(edit) => {
                let added = edit
                    .lanes
                    .iter()
                    .filter(|(_, lane)| matches!(lane, CurbLane::Add(_)))
                    .count();
                Government::lane_edit_cost(length, added)
            }
            None => Government::connection_cost_at_length(length, pattern),
        }
        .ok_or(Rejection::CostOverflow)?
    };
    if cost > Money::ZERO && sim.read::<Government>().money < cost {
        return Err(Rejection::InsufficientFunds);
    }
    let new_stamp = stamp(&map, road, &lane_edits)?;
    let attached_buildings = road.connected_buildings.len();
    let attached_lots = map.road_lot_count(id);
    let quote = RoadQuote(common::hash_u64((
        id,
        current.0,
        new_stamp.0,
        material,
        cost.inner(),
        attached_buildings,
        attached_lots,
    )));
    Ok(PreparedRoadEdit {
        preview: RoadUpgradePreview {
            road: id,
            stamp: current,
            quote,
            cost,
            deck,
            retained_lanes,
            attached_buildings,
            attached_lots,
            changed_lane_costs: lane_edits.len(),
            projected_topology,
        },
        map_identity: map.identity(),
        topology_revision: map.road_preview_revision(),
        lane_edits,
        direction_edits,
        curb_edit,
        new_stamp,
    })
}

fn is_curb(kind: LaneKind) -> bool {
    matches!(kind, LaneKind::Parking | LaneKind::Walking)
}

struct PreparedCurbEdit {
    edit: CurbEdit,
    deck: PolyLine3,
    material: u64,
    retained: Vec<LaneID>,
    speed_edits: Vec<(LaneID, f32)>,
}

/// Parking and sidewalks may be switched per side on a road that is in use: the traffic
/// lanes keep their keys, the carriageway narrows or widens around them and the junctions at
/// both ends are rebuilt. `None` when the request changes anything else.
fn prepare_curb_edit(
    sim: &Simulation,
    map: &Map,
    road: &Road,
    pattern: &LanePattern,
    budget: &mut PrepareBudget,
) -> Result<Option<PreparedCurbEdit>, Rejection> {
    let existing = road.pattern(map.lanes());
    let traffic = |side: &[(LaneKind, f32)]| {
        side.iter()
            .map(|&(kind, _)| kind)
            .filter(|&kind| !is_curb(kind))
            .collect::<Vec<_>>()
    };
    if traffic(&existing.lanes_forward) != traffic(&pattern.lanes_forward)
        || traffic(&existing.lanes_backward) != traffic(&pattern.lanes_backward)
        || road.lanes_iter().any(|(_, kind)| kind.is_rail())
    {
        return Ok(None);
    }
    if road.elevated_span() {
        return Err(Rejection::RoadTopologyUnavailable);
    }
    if road.is_local_one_way() && !pattern.has_local_one_way_layout() {
        return Err(Rejection::InvalidRoadPattern);
    }
    for id in [road.src, road.dst] {
        let joint = map.get(id).ok_or(Rejection::MissingReference)?;
        if joint.is_roundabout() || joint.has_rail_arm(map.roads()) {
            return Err(Rejection::RoadTopologyUnavailable);
        }
        map.authorize_land_effects(PreparedEffects::Junction(id))?;
        reserve_junction(map, id, budget)?;
    }

    let mut retained = Vec::new();
    let mut speed_edits = Vec::new();
    let mut lanes = Vec::new();
    let mut offset = 0.0;
    for (kind, direction, speed) in pattern.lanes() {
        let (src, dst) = match direction {
            LaneDirection::Forward => (road.src, road.dst),
            LaneDirection::Backward => (road.dst, road.src),
        };
        let keep = road.lanes_iter().find_map(|(id, _)| {
            map.get(id).filter(|lane| {
                lane.kind == kind
                    && lane.src == src
                    && lane.dst == dst
                    && !retained.contains(&lane.id)
            })
        });
        let placement = if let Some(lane) = keep {
            retained.push(lane.id);
            if lane.speed_limit != speed {
                speed_edits.push((lane.id, speed));
            }
            CurbLane::Retain {
                id: lane.id,
                kind,
                offset,
                speed,
            }
        } else if is_curb(kind) {
            budget.spend_road_work(road.interfaced_points().len() * 2)?;
            CurbLane::Add(Lane {
                id: LaneID::default(),
                parent: road.id,
                src,
                dst,
                kind,
                control: super::TrafficControl::Always,
                speed_limit: speed,
                points: road.interfaced_points().clone(),
                dist_from_bottom: offset,
            })
        } else {
            return Ok(None);
        };
        offset += kind.width();
        lanes.push((direction, placement));
    }
    let remove: Vec<_> = road
        .lanes_iter()
        .map(|(id, _)| id)
        .filter(|id| !retained.contains(id))
        .collect();
    if remove.iter().any(|&id| !is_curb(map.lanes()[id].kind)) {
        return Ok(None);
    }
    let width = pattern.width();

    // The rebuilt carriageway has to be clear of buildings and other roads.
    let mut neighbours = Vec::new();
    if width > road.width {
        let deck = BoldLine::new(road.points().flatten(), width * 0.5);
        let bounds = deck.bbox();
        budget.spend_road_work(road.points().len())?;
        map.spatial_map
            .reserve_construction_query(bounds, budget.road_work_remaining())
            .map_err(|_| Rejection::RoadWorkLimit)?;
        for object in map
            .spatial_map
            .construction_candidates(bounds, ProjectFilter::ROAD | ProjectFilter::BUILDING)
        {
            budget.spend_road_work(1)?;
            match object {
                ProjectKind::Building(id) => {
                    if map.buildings()[id].obb.intersects(&deck) {
                        return Err(Rejection::BuildingOverlap);
                    }
                }
                ProjectKind::Road(other) if other != road.id => neighbours.push(other),
                _ => {}
            }
        }
    }

    // Junction rules name lanes: none of the removed ones may be forbidden by them.
    for id in [road.src, road.dst] {
        if let Some(rules) = map.junction_rules(id) {
            if rules
                .forbidden()
                .iter()
                .any(|turn| remove.contains(&turn.src) || remove.contains(&turn.dst))
            {
                return Err(Rejection::BusyConflict);
            }
        }
    }
    let projection =
        super::prepare_road_replacement(map, road.id, pattern, budget.road_work_remaining())
            .map_err(|error| match error {
                ConnectionError::WorkLimit => Rejection::RoadWorkLimit,
                ConnectionError::LandDenied(reason) => Rejection::LandDenied(reason),
                error => Rejection::WaterConnection(error),
            })?;
    verify_curb_handoff(
        sim,
        map,
        road,
        &remove,
        &lanes,
        width,
        &projection.reclipped_roads,
        budget,
    )?;
    // Roads that meet this one at a junction overlap it there, in the junction; anywhere else,
    // on the same level, they may not.
    for other in neighbours {
        let other = &map.roads()[other];
        let meets = |joint| road.src == joint || road.dst == joint;
        budget.spend_road_work(road.points().len().saturating_mul(clearance_samples(other.points())))?;
        if overlaps_beyond_junctions(
            road.points(),
            width * 0.5,
            other.points(),
            other.width * 0.5,
            [meets(other.src), meets(other.dst)],
        ) {
            return Err(Rejection::RoadOverlap);
        }
    }
    let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
    if projection
        .reclipped_roads
        .iter()
        .any(|&road| traffic.properties.protects_surface_road(road))
    {
        return Err(Rejection::ParkingLotAccess);
    }
    let pattern_key = common::hash_iter(
        pattern
            .lanes()
            .map(|(kind, dir, speed)| (kind as u8, dir as u8, speed.to_bits())),
    );
    Ok(Some(PreparedCurbEdit {
        edit: CurbEdit {
            width,
            remove,
            lanes,
            frontage_work: projection.frontage_work,
        },
        deck: projection.preview.deck,
        material: common::hash_u64((projection.material, pattern_key)),
        retained,
        speed_edits,
    }))
}

/// Metres between the samples along a carriageway that are tested for overlap.
const CLEARANCE_STEP: f32 = 1.0;

/// How many samples `overlaps_beyond_junctions` takes along `other`.
pub(super) fn clearance_samples(other: &PolyLine3) -> usize {
    let length = other.length();
    if length.is_finite() {
        (length / CLEARANCE_STEP).ceil() as usize + 1
    } else {
        usize::MAX
    }
}

/// Whether carriageway `other` overlaps `ours` anywhere but at a junction the two share. A point
/// of `other` overlaps when, in plan, it is within the two half-widths of `ours` and is on the
/// same level there: its height at the nearest point of `ours` differs by less than a deck's
/// thickness. `shared` says whether the start and the end of `other` are such junctions. The
/// overlap there belongs to the junction for as long as the two roads are drawing apart in plan.
/// The profiles can change height quickly at the shared endpoint.
pub(super) fn overlaps_beyond_junctions(
    ours: &PolyLine3,
    half_ours: f32,
    other: &PolyLine3,
    half_other: f32,
    shared: [bool; 2],
) -> bool {
    /// The least growth of the distance per metre that still counts as drawing apart.
    const DIVERGENCE: f32 = 0.01;
    const LEVEL: f32 = 1.0;
    let reach = half_ours + half_other;
    let length = other.length();
    if !length.is_finite() {
        return true;
    }
    let count = clearance_samples(other) - 1;
    let samples: Vec<(f32, bool)> = other
        .points_dirs_along((0..=count).map(|i| (i as f32 * CLEARANCE_STEP).min(length)))
        .map(|(point, _)| {
            let near = ours.project_2d(point.xy());
            let distance = near.xy().distance(point.xy());
            (distance, (point.z - near.z).abs() <= LEVEL)
        })
        .collect();
    let mut owned = vec![false; samples.len()];
    let mut claim = |order: &mut dyn Iterator<Item = usize>| {
        let mut previous = None;
        for index in order {
            let (distance, _) = samples[index];
            let apart = previous.map_or(true, |before: f32| {
                distance - before > DIVERGENCE * CLEARANCE_STEP
            });
            if distance >= reach || !apart {
                break;
            }
            owned[index] = true;
            previous = Some(distance);
        }
    };
    if shared[0] {
        claim(&mut (0..samples.len()));
    }
    if shared[1] {
        claim(&mut (0..samples.len()).rev());
    }
    samples
        .iter()
        .zip(&owned)
        .any(|(&(distance, same_level), &owned)| distance < reach && same_level && !owned)
}

/// Nothing may be using what a curb edit moves: the lanes it drops, the lanes of the road that
/// end up elsewhere against the new width, every lane of a road the junction clips differently
/// (`reclipped`, as projected) and the junctions it rebuilds. A lane the edit leaves exactly where
/// it is keeps its traffic. Every parking bay of those roads may be replaced as well.
#[allow(clippy::too_many_arguments)]
fn verify_curb_handoff(
    sim: &Simulation,
    map: &Map,
    road: &Road,
    removed: &[LaneID],
    placements: &[(LaneDirection, CurbLane)],
    width: f32,
    reclipped: &[RoadID],
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let neighbours: Vec<LaneID> = reclipped
        .iter()
        .filter(|&&id| id != road.id)
        .filter_map(|&id| map.get(id))
        .flat_map(|other| other.lanes_iter().map(|(id, _)| id))
        .collect();
    let own: Vec<LaneID> = road.lanes_iter().map(|(id, _)| id).collect();
    let mut moved = neighbours.clone();
    if reclipped.contains(&road.id) {
        moved.extend(own.iter().copied());
    } else {
        moved.extend(removed.iter().copied());
        for (_, placement) in placements {
            let CurbLane::Retain { id, kind, offset, .. } = *placement else {
                continue;
            };
            let lane = &map.lanes()[id];
            let before = lane_centre_offset(lane.kind, lane.dist_from_bottom, road.width);
            if (lane_centre_offset(kind, offset, width) - before).abs() > 1e-3 {
                moved.push(id);
            }
        }
    }
    let lanes: Vec<LaneID> = own.iter().chain(&neighbours).copied().collect();
    verify_direction_handoff(sim, road, removed, &moved, budget)?;
    let world = sim.world();
    let spots: Vec<_> = lanes
        .iter()
        .flat_map(|&lane| {
            map.parking
                .lane_spots
                .get(lane)
                .into_iter()
                .flatten()
                .copied()
        })
        .collect();
    if !spots.is_empty() {
        // A parked car whose bay vanishes is re-anchored or released. A car still on its way
        // to a bay, or a trip that has booked it, would arrive at nothing.
        budget.spend_road_work(world.vehicles.len() + world.humans.len())?;
        use crate::transportation::VehicleState;
        if world.vehicles.values().any(|vehicle| {
            matches!(
                &vehicle.vehicle.state,
                VehicleState::RoadToPark(_, _, spot) | VehicleState::ReturningToDepot { spot, .. }
                    if spots.contains(&spot.id())
            )
        }) || world
            .humans
            .values()
            .any(|human| human.router.has_reserved_spot(|spot| spots.contains(&spot)))
        {
            return Err(Rejection::BusyConflict);
        }
    }
    budget.spend_road_work(world.humans.len())?;
    let walking = |kind| match kind {
        TraverseKind::Lane(id) => moved.contains(&id),
        TraverseKind::Turn(turn) => turn.parent == road.src || turn.parent == road.dst,
    };
    for human in world.humans.values() {
        if human.location != crate::transportation::Location::Outside {
            continue;
        }
        if human.it.get_travers().is_some_and(|path| walking(path.kind))
            || human.it.get_route().is_some_and(|route| {
                walking(route.cur.kind) || route.reversed_route.iter().any(|path| walking(path.kind))
            })
        {
            return Err(Rejection::BusyConflict);
        }
    }
    Ok(())
}

fn prepare_same_width_directions(
    sim: &Simulation,
    map: &Map,
    road: &Road,
    pattern: &LanePattern,
    local_reversal: bool,
    budget: &mut PrepareBudget,
) -> Result<Option<(DirectionEdits, Vec<LaneID>, Vec<(LaneID, f32)>)>, Rejection> {
    // Local reversing keeps the deck and sidewalk lanes. Its curb lane can
    // move to the opposite side once all bays are clear.
    if road.width != pattern.width()
        || (!local_reversal
            && (!road.connected_buildings.is_empty()
                || !sim.read::<crate::map_dynamic::Transit>().lines.is_empty()
                || road.lanes_iter().any(|(_, kind)| kind == LaneKind::Parking)
                || pattern
                    .lanes()
                    .any(|(kind, _, _)| kind == LaneKind::Parking)
                || !sim.world().companies.is_empty()
                || !sim.world().freight_stations.is_empty()))
    {
        return Ok(None);
    }
    let replaceable =
        |kind| kind == LaneKind::Driving || (local_reversal && kind == LaneKind::Parking);
    for id in [road.src, road.dst] {
        if map.junction_rules(id).is_some() {
            return Ok(None);
        }
        map.authorize_land_effects(PreparedEffects::Junction(id))?;
        reserve_junction(map, id, budget)?;
        // Reserve turn-generation candidates even where no movement is made.
        let intersection = map.get(id).ok_or(Rejection::MissingReference)?;
        let mut lanes = MAX_LANES;
        for &id in &intersection.roads {
            let neighbor = map.get(id).ok_or(Rejection::MissingReference)?;
            if neighbor.lanes_iter().any(|(_, kind)| kind.is_rail()) {
                return Ok(None);
            }
            lanes += neighbor.n_lanes();
        }
        if lanes > 128 {
            return Err(Rejection::RoadWorkLimit);
        }
        budget.spend_road_work(lanes * lanes * 16)?;
    }

    let mut retained = Vec::new();
    let mut speed_edits = Vec::new();
    let mut lanes = Vec::new();
    let mut offset = 0.0;
    for (kind, direction, speed) in pattern.lanes() {
        let (src, dst) = match direction {
            LaneDirection::Forward => (road.src, road.dst),
            LaneDirection::Backward => (road.dst, road.src),
        };
        let existing = road.lanes_iter().find_map(|(id, _)| {
            map.get(id).filter(|lane| {
                lane.kind == kind
                    && lane.src == src
                    && lane.dst == dst
                    && lane.dist_from_bottom == offset
            })
        });
        let placement = if let Some(existing) = existing {
            retained.push(existing.id);
            if existing.speed_limit != speed {
                speed_edits.push((existing.id, speed));
            }
            LanePlacement::Retain {
                id: existing.id,
                kind,
            }
        } else {
            if !replaceable(kind) {
                return Ok(None);
            }
            budget.spend_road_work(road.interfaced_points().len() * 2)?;
            let mut lane = Lane {
                id: LaneID::default(),
                parent: road.id,
                src,
                dst,
                kind,
                control: super::TrafficControl::Always,
                speed_limit: speed,
                points: road.interfaced_points().clone(),
                dist_from_bottom: offset,
            };
            lane.gen_pos(road);
            if kind == LaneKind::Parking {
                budget.spend_road_work(
                    (lane.points.length() / super::PARKING_SPOT_LENGTH).ceil() as usize,
                )?;
            }
            LanePlacement::Add(lane)
        };
        offset += kind.width();
        lanes.push((direction, placement));
    }
    let mut remove = Vec::new();
    for (id, kind) in road.lanes_iter().filter(|(id, _)| !retained.contains(id)) {
        if !replaceable(kind) {
            return Ok(None);
        }
        if kind == LaneKind::Parking {
            let parking = sim.read::<crate::map_dynamic::ParkingManagement>();
            if let Some(spots) = map.parking.lane_spots.get(id) {
                budget.spend_road_work(spots.len())?;
                if spots.iter().any(|&spot| !parking.is_spot_free(spot)) {
                    return Err(Rejection::BusyConflict);
                }
            }
        }
        remove.push(id);
    }
    verify_direction_handoff(sim, road, &remove, &remove, budget)?;
    Ok(Some((
        DirectionEdits { remove, lanes },
        retained,
        speed_edits,
    )))
}

fn service_path_survives(
    map: &Map,
    from: (LaneID, f32),
    to: (LaneID, f32),
    removed: &[LaneID],
    budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    use std::collections::{BTreeSet, VecDeque};

    if removed.contains(&from.0) || removed.contains(&to.0) {
        return Ok(false);
    }
    if from.0 == to.0 && from.1 <= to.1 {
        return Ok(true);
    }
    let mut visited = BTreeSet::from([from.0]);
    let mut frontier = VecDeque::from([from.0]);
    while let Some(lane) = frontier.pop_front() {
        budget.spend_road_work(1)?;
        let joint = map.get(map.get(lane).ok_or(Rejection::MissingReference)?.dst)
            .ok_or(Rejection::MissingReference)?;
        for turn in joint.raw_turns() {
            budget.spend_road_work(1)?;
            if turn.id.src != lane
                || turn.kind != super::TurnKind::Driving
                || removed.contains(&turn.id.dst)
                || !map.allows_turn(turn.id)
            {
                continue;
            }
            if turn.id.dst == to.0 {
                return Ok(true);
            }
            if visited.insert(turn.id.dst) {
                frontier.push_back(turn.id.dst);
            }
        }
    }
    Ok(false)
}

/// `removed` are the lanes the edit deletes, `changed` every lane it deletes or moves.
fn verify_direction_handoff(
    sim: &Simulation,
    road: &Road,
    removed: &[LaneID],
    changed: &[LaneID],
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let transit = sim.read::<crate::map_dynamic::Transit>();
    for stop in transit.stops.values() {
        budget.spend_road_work(road.interfaced_points().len())?;
        if road
            .interfaced_points()
            .project(stop.berth)
            .is_close(stop.berth, road.width * 0.5 + 0.25)
        {
            return Err(Rejection::BusyConflict);
        }
    }
    let map = sim.map();
    for line in transit.lines.values().filter(|line| !line.suspended) {
        budget.spend_road_work(line.stops.len())?;
        for (&from, &to) in line.stops.iter().zip(line.stops.iter().cycle().skip(1)) {
            let Some((from, to)) = transit.stored_stop_lane(from).zip(transit.stored_stop_lane(to)) else {
                continue;
            };
            if !service_path_survives(&map, from, to, removed, budget)?
                && service_path_survives(&map, from, to, &[], budget)?
            {
                return Err(Rejection::BusyConflict);
            }
        }
    }
    let vehicles = &sim.world().vehicles;
    budget.spend_road_work(vehicles.len())?;
    let affected = |kind| match kind {
        TraverseKind::Lane(id) => changed.contains(&id),
        TraverseKind::Turn(turn) => turn.parent == road.src || turn.parent == road.dst,
    };
    for (_, vehicle) in vehicles.iter() {
        if matches!(
            vehicle.it.target(),
            Some(crate::map_dynamic::ItineraryTarget::DirectedLane(lane, _)) if changed.contains(&lane)
        ) {
            return Err(Rejection::BusyConflict);
        }
        if vehicle.collider.is_some() {
            let rear = vehicle.vehicle.kind.width() * 0.5;
            let position = vehicle.trans.pos;
            if let Some(path) = vehicle.it.get_travers() {
                if let TraverseKind::Lane(id) = path.kind {
                    if let Some(lane) = map.get(id).filter(|lane| lane.kind.vehicles()) {
                        let (entrance, start) = match path.dir {
                            super::TraverseDirection::Forward => (lane.src, lane.points.first()),
                            super::TraverseDirection::Backward => (lane.dst, lane.points.last()),
                        };
                        if (entrance == road.src || entrance == road.dst)
                            && start.is_close(position, rear + 0.8)
                        {
                            return Err(Rejection::BusyConflict);
                        }
                    }
                }
            } else {
                let body = vehicle.trans.dir * rear;
                let envelope = geom::Segment3::new(position - body, position + body);
                for id in [road.src, road.dst] {
                    let junction = &map.intersections()[id];
                    if !junction
                        .pos
                        .is_close(position, junction.radius + rear + 1.0)
                    {
                        continue;
                    }
                    for turn in junction.raw_turns() {
                        budget.spend_road_work(1)?;
                        if turn.kind != super::TurnKind::Driving {
                            continue;
                        }
                        budget.spend_road_work(turn.points.len())?;
                        if turn.points.segments().any(|segment| {
                            crate::transportation::junction_admission::segments_close(
                                segment, envelope, 1.0,
                            )
                        }) {
                            return Err(Rejection::BusyConflict);
                        }
                    }
                }
            }
        }
        if let Some(route) = vehicle.it.get_route() {
            budget.spend_road_work(route.reversed_route.len())?;
            if affected(route.cur.kind)
                || route.reversed_route.iter().any(|path| affected(path.kind))
            {
                return Err(Rejection::BusyConflict);
            }
        } else if vehicle.collider.is_some() {
            budget.spend_road_work(road.interfaced_points().len())?;
            let (position, width) = (vehicle.trans.pos, vehicle.vehicle.kind.width());
            if road
                .interfaced_points()
                .project(position)
                .is_close(position, 0.5 * (road.width + width))
            {
                return Err(Rejection::BusyConflict);
            }
        }
    }
    Ok(())
}

fn authorize_road_deck(
    map: &Map,
    road: &Road,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    map.mutable_object(road.id.into())?;
    for triangle in super::land_deck_triangles(road) {
        let points = triangle.map(|p| p.xy());
        let [a, b, c] = points;
        let bounds = AABB::new_ll_ur(a.min(b).min(c), a.max(b).max(c));
        let span = (bounds.ur - bounds.ll) / super::LAND_TILE_SIZE;
        budget.spend_road_work(
            (span.x.ceil() as usize)
                .saturating_add(2)
                .saturating_mul((span.y.ceil() as usize).saturating_add(2)),
        )?;
        // Pay for both the reservation pass and the authority's visit to the
        // same broad-phase cells, including candidates its filter rejects.
        let spatial = &map.spatial_map;
        spatial
            .reserve_construction_query(bounds, budget.road_work_remaining())
            .map_err(|_| Rejection::RoadWorkLimit)?;
        for candidate in spatial.construction_candidates(
            bounds,
            ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING,
        ) {
            if !map.land_ownership().is_protected(candidate) {
                continue;
            }
            let geometry = match candidate {
                ProjectKind::Road(id) => {
                    map.roads()[id].interfaced_points().len().saturating_mul(2)
                }
                ProjectKind::Intersection(id) => map.intersections()[id].roads.len(),
                ProjectKind::Building(id) => map.buildings()[id].zone.as_ref().map_or(4, |zone| {
                    4usize.saturating_add(zone.poly.len().saturating_pow(2))
                }),
                _ => unreachable!("construction filter"),
            };
            budget.spend_road_work(geometry)?;
        }
        map.authorize_existing_road_triangle(road, triangle)?;
    }
    Ok(())
}

fn reserve_target(road: &Road, budget: &mut PrepareBudget) -> Result<(), Rejection> {
    let points = road
        .points()
        .len()
        .saturating_add(road.interfaced_points().len());
    if points > MAX_PROFILE_POINTS || road.n_lanes() > MAX_LANES {
        return Err(Rejection::RoadWorkLimit);
    }
    // The journal rechecks the stamp and clones the clipped deck before returning it.
    budget.spend_road_work(points * 5 + road.n_lanes() * 5 + 1)
}

pub(super) fn stamp(
    map: &Map,
    road: &Road,
    edit: &[(LaneID, f32)],
) -> Result<RoadEditStamp, Rejection> {
    let geometry = |points: &PolyLine3| {
        common::hash_iter(
            points
                .iter()
                .map(|p| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits())),
        )
    };
    let mut lanes = Vec::with_capacity(road.n_lanes());
    for (id, kind) in road.lanes_iter() {
        let lane = map.get(id).ok_or(Rejection::MissingReference)?;
        let speed = edit
            .iter()
            .find(|&&(key, _)| key == id)
            .map_or(lane.speed_limit, |&(_, speed)| speed);
        lanes.push((
            id.data().as_ffi(),
            kind as u8,
            lane.src.data().as_ffi(),
            lane.dst.data().as_ffi(),
            speed.to_bits(),
        ));
    }
    Ok(RoadEditStamp(common::hash_u64((
        road.id.data().as_ffi(),
        road.src.data().as_ffi(),
        road.dst.data().as_ffi(),
        road.width.to_bits(),
        road.elevated_span(),
        geometry(road.points()),
        geometry(road.interfaced_points()),
        &lanes,
    ))))
}

fn validate_pattern(pattern: &LanePattern) -> Result<(), Rejection> {
    if pattern.is_walking_only() {
        return Err(Rejection::InvalidConnection);
    }
    let count = pattern
        .lanes_forward
        .len()
        .saturating_add(pattern.lanes_backward.len());
    if count > MAX_LANES {
        return Err(Rejection::RoadWorkLimit);
    }
    if pattern
        .lanes()
        .any(|(_, _, speed)| !(4.0..=40.0).contains(&speed))
    {
        return Err(Rejection::InvalidRoadPattern);
    }
    validate_pattern_layout(pattern)
}

// Legacy roads may have speeds outside the live knob range. A replacement
// can bring a supported road layout into range without converting its type.
fn validate_pattern_layout(pattern: &LanePattern) -> Result<(), Rejection> {
    let matches = |a: &[(LaneKind, f32)], b: &[(LaneKind, f32)]| {
        a.iter()
            .map(|&(kind, _)| kind)
            .eq(b.iter().map(|&(kind, _)| kind))
    };
    for reversed in [false, true] {
        let (forward, backward) = if reversed {
            (&pattern.lanes_backward, &pattern.lanes_forward)
        } else {
            (&pattern.lanes_forward, &pattern.lanes_backward)
        };
        let driving = forward
            .iter()
            .take_while(|&&(kind, _)| kind == LaneKind::Driving)
            .count();
        if !(1..=3).contains(&driving) {
            continue;
        }
        // The driving side is the builder's right side and its other side is the left one.
        let has = |side: &[(LaneKind, f32)], kind| side.iter().any(|&(k, _)| k == kind);
        let sides = |kind| RoadSides::new(has(backward, kind), has(forward, kind));
        let candidate = LanePatternBuilder::new()
            .n_lanes(driving as u32)
            .one_way(!has(backward, LaneKind::Driving))
            .parking_sides(sides(LaneKind::Parking))
            .sidewalk_sides(sides(LaneKind::Walking))
            .build();
        if matches(forward, &candidate.lanes_forward)
            && matches(backward, &candidate.lanes_backward)
        {
            return Ok(());
        }
    }
    Err(Rejection::InvalidRoadPattern)
}

#[cfg(test)]
mod clearance_tests {
    use super::overlaps_beyond_junctions;
    use geom::{vec3, PolyLine3};

    fn line(points: &[[f32; 3]]) -> PolyLine3 {
        PolyLine3::new(points.iter().map(|&[x, y, z]| vec3(x, y, z)).collect())
    }

    /// A road that touches a shared junction and then runs on beside the widened one for 400 m
    /// overlaps it there: only the junction itself is exempt.
    #[test]
    fn a_long_overlap_that_starts_at_a_shared_junction_is_an_overlap() {
        let ours = line(&[[0.0, 0.0, 0.0], [400.0, 0.0, 0.0]]);
        let other = line(&[[0.0, 11.0, 0.0], [400.0, 11.0, 0.0]]);
        assert!(overlaps_beyond_junctions(&ours, 9.5, &other, 4.0, [true, false]));
    }

    /// Heights are compared where the decks are close, not only at the nearest pair: a flat and
    /// a sloped deck that start 6 m apart in height meet on one level at the far end.
    #[test]
    fn decks_that_meet_on_one_level_further_along_overlap() {
        let flat = line(&[[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]]);
        let sloped = line(&[[0.0, 1.0, 6.0], [100.0, 10.0, 0.0]]);
        assert!(overlaps_beyond_junctions(&flat, 9.5, &sloped, 4.0, [false, false]));
        assert!(overlaps_beyond_junctions(&sloped, 4.0, &flat, 9.5, [false, false]));
    }

    #[test]
    fn decks_that_stay_clear_or_on_other_levels_do_not_overlap() {
        let flat = line(&[[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]]);
        let apart = line(&[[0.0, 14.0, 0.0], [100.0, 14.0, 0.0]]);
        let bridge = line(&[[0.0, 5.0, 6.0], [100.0, 5.0, 6.0]]);
        assert!(!overlaps_beyond_junctions(&flat, 9.5, &apart, 4.0, [false, false]));
        assert!(!overlaps_beyond_junctions(&flat, 9.5, &bridge, 4.0, [false, false]));
    }
}
