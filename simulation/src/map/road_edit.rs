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
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const MAX_PROFILE_POINTS: usize = 65_536;
const MAX_LANES: usize = 32;

thread_local! {
    static REJECTION_SITE: std::cell::Cell<Option<&'static str>> = const { std::cell::Cell::new(None) };
}

/// Names the check that refuses a road edit and passes the rejection on. Diagnostic only: the
/// site never reaches simulation state, a replay or a hash. Read it back with
/// [`take_rejection_site`].
fn site(site: &'static str, reason: Rejection) -> Rejection {
    REJECTION_SITE.with(|slot| slot.set(Some(site)));
    reason
}

/// The check that produced the most recent refusal on this thread, `None` when none was named
/// since the last call.
pub fn take_rejection_site() -> Option<&'static str> {
    REJECTION_SITE.with(|slot| slot.take())
}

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
    super::traffic_control::validate_tram_policy(
        &map.intersections()[junction], map.roads(), Some(rules),
    )?;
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
                // TRAM-AUDIT: extend the projected-effect guard to tram movements.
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
    TramEdit(LanePattern),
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
    /// Curb bays a tram conversion removes with the parking lanes of the road.
    pub displaced_bays: usize,
    /// What the displaced parking lanes pay back; already taken off `cost`.
    pub refund: Money,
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
    pub displaced_bays: usize,
    pub refund: Money,
}

/// A material stamp is reproducible after loading the same road or replaying its creation.
pub fn road_edit_stamp(
    sim: &Simulation,
    road: RoadID,
    budget: &mut PrepareBudget,
) -> Result<RoadEditStamp, Rejection> {
    let map = sim.map();
    let road = map
        .get(road)
        .ok_or_else(|| site("road_edit_stamp:road", Rejection::MissingReference))?;
    reserve_target(road, budget)
        .map_err(|reason| site("road_edit_stamp:reserve_target", reason))?;
    stamp(&map, road, &[]).map_err(|reason| site("road_edit_stamp:stamp", reason))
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
    take_rejection_site();
    prepare_upgrade(sim, road, expected, change, budget)
        .map(|prepared| prepared.preview)
        .map_err(|reason| {
            REJECTION_SITE.with(|slot| {
                if slot.get().is_none() {
                    slot.set(Some("prepare_upgrade"));
                }
                reason
            })
        })
}

pub(crate) struct PreparedRoadEdit {
    pub(crate) preview: RoadUpgradePreview,
    map_identity: u64,
    topology_revision: (u64, u64, u64, u64, usize),
    lane_edits: Vec<(LaneID, f32)>,
    direction_edits: Option<DirectionEdits>,
    curb_edit: Option<CurbEdit>,
    tram_rebase: Option<super::building_parking::ParkingRebase>,
    new_stamp: RoadEditStamp,
}

/// Parking and sidewalk lanes added to or dropped from a road whose traffic lanes stay as they are.
#[derive(Clone)]
pub(super) struct CurbEdit {
    pub(super) width: f32,
    pub(super) remove: Vec<LaneID>,
    pub(super) lanes: Vec<(LaneDirection, CurbLane)>,
    /// What laying the frontage out again on owned land may spend; reserved in preparation.
    pub(super) frontage_work: usize,
}

#[derive(Clone)]
pub(super) enum CurbLane {
    Retain {
        id: LaneID,
        kind: LaneKind,
        offset: f32,
        speed: f32,
    },
    Add(Lane),
}

#[derive(Clone)]
struct DirectionEdits {
    remove: Vec<LaneID>,
    lanes: Vec<(LaneDirection, LanePlacement)>,
}

#[derive(Clone)]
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
            map.remove_lane(id);
        }
        let mut lanes = Vec::with_capacity(self.lanes.len());
        for (direction, placement) in self.lanes {
            let (id, kind) = match placement {
                LanePlacement::Retain { id, kind } => (id, kind),
                LanePlacement::Add(lane) => {
                    let kind = lane.kind;
                    let id = map.insert_lane(lane);
                    if kind == LaneKind::Parking {
                        map.parking.generate_spots(&map.lanes[id]);
                    }
                    (id, kind)
                }
            };
            lanes.push((id, kind, direction));
        }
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

    pub(crate) fn commit(
        self,
        sim: &mut Simulation,
        remaining: &mut usize,
    ) -> Result<EditReceipt, Rejection> {
        use crate::world_command::{reanchor_parking, stage_single};

        let Self {
            preview,
            map_identity,
            topology_revision,
            lane_edits,
            direction_edits,
            curb_edit,
            tram_rebase,
            new_stamp,
        } = self;
        if preview.projected_topology.is_some() {
            return Err(Rejection::RoadTopologyUnavailable);
        }
        let road_id = preview.road;
        let joints = {
            let map = sim.map();
            if map.identity() != map_identity || map.road_preview_revision() != topology_revision {
                return Err(Rejection::StaleRoadEdit);
            }
            let road = map.get(road_id).ok_or(Rejection::StaleRoadEdit)?;
            if stamp(&map, road, &[])? != preview.stamp {
                return Err(Rejection::StaleRoadEdit);
            }
            BTreeSet::from([road.src, road.dst])
        };
        if preview.cost > Money::ZERO && sim.read::<Government>().money < preview.cost {
            return Err(Rejection::InsufficientFunds);
        }
        let apply = |map: &mut Map, direction: Option<DirectionEdits>, curb: Option<CurbEdit>| {
            for &(id, speed) in &lane_edits {
                map.lanes[id].speed_limit = speed;
            }
            if let Some(edits) = direction {
                edits.commit(map, road_id);
            }
            if let Some(edit) = curb {
                map.install_curb_lanes(road_id, edit);
            }
        };
        let changes_topology = direction_edits.is_some() || curb_edit.is_some();
        let status = if changes_topology || preview.changed_lane_costs != 0 {
            RoadEditStatus::Applied
        } else {
            RoadEditStatus::NoChange
        };
        let new_stamp = if changes_topology {
            let rebase = if let Some(rebase) = tram_rebase {
                Some(rebase)
            } else {
                stage_single(
                    sim,
                    remaining,
                    BTreeSet::new(),
                    |map, remaining| map.reach_around(joints.clone(), BTreeSet::new(), remaining),
                    |twin, _| {
                        apply(twin, direction_edits.clone(), curb_edit.clone());
                        Ok(())
                    },
                )?
            };
            let traffic = crate::map_dynamic::RoadEditTraffic::capture(
                sim,
                &sim.map(),
                [ProjectKind::Road(road_id)],
            );
            apply(&mut sim.map_mut(), direction_edits, curb_edit);
            reanchor_parking(sim, rebase);
            traffic.reconcile(sim, &joints, false);
            let map = sim.map();
            stamp(&map, &map.roads[road_id], &[])
                .expect("committed lane plan contains live lane keys")
        } else {
            apply(&mut sim.map_mut(), None, None);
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
            displaced_bays: preview.displaced_bays,
            refund: preview.refund,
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
    let tram_edit = matches!(change, RoadUpgrade::TramEdit(_));
    let replacement = match change {
        RoadUpgrade::Replace(pattern) => {
            validate_pattern(pattern)?;
            Some(pattern)
        }
        RoadUpgrade::ReverseOneWay => None,
        RoadUpgrade::TramEdit(pattern) => {
            if pattern.has_tram() {
                super::validate_tram_options(pattern)
                    .map_err(|_| site("prepare_upgrade:validate_tram_options(requested)", Rejection::InvalidRoadPattern))?;
            } else {
                validate_pattern(pattern)?;
            }
            Some(pattern)
        }
    };
    let map = sim.map();
    let road = map.get(id).ok_or(Rejection::MissingReference)?;
    reserve_target(road, budget)?;
    let current = stamp(&map, road, &[]).map_err(|reason| site("prepare_upgrade:stamp", reason))?;
    if current != expected {
        return Err(site(
            "prepare_upgrade:stale_stamp",
            Rejection::StaleRoadEdit,
        ));
    }
    let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
    if traffic.properties.protects_surface_road(id) {
        return Err(Rejection::ParkingLotAccess);
    }
    if road.is_walking_path() {
        return Err(Rejection::InvalidRoadPattern);
    }
    let mut existing = road.pattern(map.lanes());
    if tram_edit {
        if existing.has_tram() == replacement.is_some_and(LanePattern::has_tram)
            || existing.local_one_way
            || existing.lanes().any(|(kind, _, _)| kind.is_rail())
        {
            return Err(site("prepare_upgrade:tram_edit_precondition", Rejection::InvalidRoadPattern));
        }
        check_tram_conversion(sim, &map, road, replacement.expect("a tram edit names its layout"), budget)?;
        if existing.has_tram() {
            super::validate_tram_options(&existing).map_err(|_| {
                site(
                    "prepare_upgrade:validate_tram_options(existing)",
                    Rejection::InvalidRoadPattern,
                )
            })?;
        } else {
            validate_pattern_layout(&existing).map_err(|reason| {
                site("prepare_upgrade:validate_pattern_layout(existing)", reason)
            })?;
        }
    } else if existing.has_tram() {
        return Err(Rejection::CurbEditUnsupported);
    } else {
        validate_pattern_layout(&existing)
            .map_err(|reason| site("prepare_upgrade:validate_pattern_layout(existing)", reason))?;
    }
    if map.land_ownership().is_tiled() {
        authorize_road_deck(&map, road, budget)
            .map_err(|reason| site("prepare_upgrade:authorize_road_deck", reason))?;
    }
    let pattern = if let Some(pattern) = replacement {
        pattern
    } else {
        let carries_vehicles = |lanes: &[(LaneKind, f32)]| {
            lanes.iter().any(|&(kind, _)| kind == LaneKind::Driving)
        };
        if carries_vehicles(&existing.lanes_forward) == carries_vehicles(&existing.lanes_backward) {
            return Err(Rejection::InvalidRoadPattern);
        }
        std::mem::swap(&mut existing.lanes_forward, &mut existing.lanes_backward);
        validate_pattern(&existing)?;
        &existing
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
        return Err(site("prepare_upgrade:active_service_road", Rejection::BusyConflict));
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
        return Err(site("prepare_upgrade:footpath_attached", Rejection::FootpathAttached));
    }
    let mut direction_edits = None;
    let mut curb_edit = None;
    let mut tram_rebase = None;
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
    } else if let Some((plan, retained, edits)) = if tram_edit {
        None
    } else {
        prepare_same_width_directions(sim, &map, road, pattern, local_reversal, budget)?
    } {
        let mut effects = super::TramEditEffects::default();
        effects.junctions.extend([road.src, road.dst].into_iter().filter(|&id| map.junction_has_tram(id)));
        crate::map_dynamic::transit::guard_prepared_tram_edit(sim, &effects, false, budget)?;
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
    } else if let Some(curb) = prepare_curb_edit(sim, &map, road, pattern, tram_edit, budget)? {
        tram_rebase = curb.tram_rebase;
        curb_edit = Some(curb.edit);
        (
            curb.deck,
            None,
            curb.material,
            curb.retained,
            curb.speed_edits,
        )
    } else {
        if tram_edit {
            return Err(Rejection::InvalidRoadPattern);
        }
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
        crate::map_dynamic::transit::guard_prepared_tram_edit(
            sim, &projection.tram_effects, false, budget,
        )?;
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
    if projected_topology.is_some() {
        let rail = sim.read::<crate::map_dynamic::transit::RailTransit>();
        if rail.has_occupied_runs() {
            rail.check_egress_crossing(
                &sim.read::<crate::map_dynamic::Transit>(),
                &deck,
                pattern.width(),
                budget,
            )?;
        }
    }
    let mut displaced_bays = 0;
    let mut refund = Money::ZERO;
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
                let added = Government::lane_cost_units(edit.lanes.iter().filter_map(
                    |(_, lane)| match lane {
                        CurbLane::Add(lane) => Some(lane.kind),
                        CurbLane::Retain { .. } => None,
                    },
                ))
                .ok_or(Rejection::CostOverflow)?;
                if tram_edit {
                    // The track takes the curb bays: each parking lane pays back what laying
                    // it costs, setup excluded, and the bays are reported.
                    let parking: Vec<_> = edit
                        .remove
                        .iter()
                        .copied()
                        .filter(|&id| map.lanes()[id].kind == LaneKind::Parking)
                        .collect();
                    displaced_bays = parking.iter().map(|&id| map.apron_spots(id).count()).sum();
                    if !parking.is_empty() {
                        let lanes = Government::lane_edit_cost(length, parking.len())
                            .zip(Government::lane_edit_cost(length, 0))
                            .and_then(|(with, setup)| with.inner().checked_sub(setup.inner()))
                            .ok_or(Rejection::CostOverflow)?;
                        refund = Money::new_inner(lanes);
                    }
                }
                Government::lane_edit_cost(length, added)
                    .map(|gross| Government::net_curb_edit_cost(gross, refund))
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
            displaced_bays,
            refund,
            projected_topology,
        },
        map_identity: map.identity(),
        topology_revision: map.road_preview_revision(),
        lane_edits,
        direction_edits,
        curb_edit,
        tram_rebase,
        new_stamp,
    })
}

fn is_curb(kind: LaneKind) -> bool {
    matches!(kind, LaneKind::Parking | LaneKind::Walking)
}

struct PreparedCurbEdit {
    edit: CurbEdit,
    tram_rebase: Option<super::building_parking::ParkingRebase>,
    deck: PolyLine3,
    material: u64,
    retained: Vec<LaneID>,
    speed_edits: Vec<(LaneID, f32)>,
}

/// Parking and sidewalks may be switched per side on a road that is in use: the traffic
/// lanes keep their keys, the carriageway narrows or widens around them and the junctions at
/// both ends are rebuilt. `None` when the request changes anything else.
fn check_tram_conversion(
    sim: &Simulation,
    map: &Map,
    road: &Road,
    pattern: &LanePattern,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let tram = sim.read::<crate::map_dynamic::transit::TramTransit>();
    for joint in [road.src, road.dst] {
        let junction = &map.intersections()[joint];
        if junction.is_roundabout() || junction.has_rail_arm(map.roads()) {
            return Err(site("check_tram_conversion:roundabout_or_rail_arm", Rejection::TramJunctionPolicy));
        }
        if junction.roads.iter().any(|&id| map.roads()[id].is_walking_path()) {
            return Err(site("check_tram_conversion:walking_path_arm", Rejection::StaleRoadEdit));
        }
    }
    for joint in tram.grants.occupied_junctions() {
        budget.spend_road_work(1)?;
        if [road.src, road.dst].contains(&joint) {
            return Err(site("check_tram_conversion:occupied_junction", Rejection::TramOccupied));
        }
    }
    // A fire apron reaches the carriageway across the strip the track takes: it cannot be kept.
    if map.active_service_road(road.id) {
        return Err(site("check_tram_conversion:active_service_apron", Rejection::BusyConflict));
    }
    // Buildings keep their sidewalk (the layout makes it mandatory) and reach their door by the
    // driving lanes, which the curb edit keeps. A layout without any driving lane cuts them off.
    if !road.connected_buildings.is_empty() && !pattern.lanes().any(|(kind, _, _)| kind == LaneKind::Driving) {
        return Err(site(
            "check_tram_conversion:building_without_driving_lane",
            Rejection::InvalidRoadPattern,
        ));
    }
    Ok(())
}

fn prepare_curb_edit(
    sim: &Simulation,
    map: &Map,
    road: &Road,
    pattern: &LanePattern,
    tram_edit: bool,
    budget: &mut PrepareBudget,
) -> Result<Option<PreparedCurbEdit>, Rejection> {
    let existing = road.pattern(map.lanes());
    let changes_kind = |kind| {
        is_curb(kind) || (tram_edit && matches!(kind, LaneKind::Tram | LaneKind::Driving))
    };
    let traffic = |side: &[(LaneKind, f32)]| {
        side.iter()
            .map(|&(kind, _)| kind)
            .filter(|&kind| !changes_kind(kind))
            .collect::<Vec<_>>()
    };
    if traffic(&existing.lanes_forward) != traffic(&pattern.lanes_forward)
        || traffic(&existing.lanes_backward) != traffic(&pattern.lanes_backward)
        || road.lanes_iter().any(|(_, kind)| kind.is_rail())
    {
        return Ok(None);
    }
    if road.elevated_span() && !tram_edit {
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
        map.authorize_land_effects(PreparedEffects::Junction(id))
            .map_err(|reason| site("prepare_curb_edit:authorize_junction", reason.into()))?;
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
        } else if changes_kind(kind) {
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
    if remove.iter().any(|&id| !changes_kind(map.lanes()[id].kind)) {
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
                        return Err(site("prepare_curb_edit:building_overlap", Rejection::BuildingOverlap));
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
                return Err(site("prepare_curb_edit:junction_rule_names_removed_lane", Rejection::BusyConflict));
            }
        }
    }
    let projection =
        super::prepare_road_replacement(map, road.id, pattern, budget.road_work_remaining())
            .map_err(|error| {
                site(
                    "prepare_curb_edit:prepare_road_replacement",
                    match error {
                        ConnectionError::WorkLimit => Rejection::RoadWorkLimit,
                        ConnectionError::LandDenied(reason) => Rejection::LandDenied(reason),
                        error => Rejection::water_connection_error(error),
                    },
                )
            })?;
    crate::map_dynamic::transit::guard_prepared_tram_edit(
        sim, &projection.tram_effects, tram_edit, budget,
    )
    .map_err(|reason| site("prepare_curb_edit:guard_prepared_tram_edit", reason))?;
    verify_curb_handoff(
        sim,
        map,
        road,
        &remove,
        &lanes,
        width,
        &projection.reclipped_roads,
        tram_edit,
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
            return Err(site("prepare_curb_edit:road_overlap", Rejection::RoadOverlap));
        }
    }
    let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
    if projection
        .reclipped_roads
        .iter()
        .any(|&road| traffic.properties.protects_surface_road(road))
    {
        return Err(site("prepare_curb_edit:parking_lot_access", Rejection::ParkingLotAccess));
    }
    let pattern_key = common::hash_iter(
        pattern
            .lanes()
            .map(|(kind, dir, speed)| (kind as u8, dir as u8, speed.to_bits())),
    );
    let edit = CurbEdit {
        width,
        remove,
        lanes,
        frontage_work: projection.frontage_work,
    };
    let tram_rebase = tram_edit
        .then(|| validate_tram_access(sim, map, road, &projection.reclipped_roads, &edit, budget))
        .transpose()?;
    Ok(Some(PreparedCurbEdit {
        edit,
        tram_rebase,
        deck: projection.preview.deck,
        material: common::hash_u64((projection.material, pattern_key)),
        retained,
        speed_edits,
    }))
}

fn validate_tram_access(
    sim: &Simulation,
    live: &Map,
    road: &Road,
    reclipped: &[RoadID],
    edit: &CurbEdit,
    budget: &mut PrepareBudget,
) -> Result<super::building_parking::ParkingRebase, Rejection> {
    use crate::map_dynamic::ParkingManagement;
    use crate::transportation::DrivewayTraffic;

    let reach = live
        .reach_around(
            BTreeSet::from([road.src, road.dst]),
            BTreeSet::new(),
            budget.road_work_remaining(),
        )
        .map_err(|_| site("validate_tram_access:road_reach", Rejection::RoadWorkLimit))?;
    let traffic = sim.read::<DrivewayTraffic>();
    let protected = traffic
        .protected_motion_roads(live, budget.road_work_remaining())
        .map_err(|_| {
            site(
                "validate_tram_access:driveway_motion_work",
                Rejection::RoadWorkLimit,
            )
        })?;
    if !protected.is_disjoint(&reach) {
        return Err(site(
            "validate_tram_access:driveway_motion",
            Rejection::BusyConflict,
        ));
    }
    let affected: BTreeSet<_> = reclipped.iter().copied().chain([road.id]).collect();
    budget
        .spend_road_work(live.stage_cost())
        .map_err(|reason| site("validate_tram_access:stage", reason))?;
    let mut staged = live.clone();
    staged.install_curb_lanes(road.id, edit.clone());
    let rebase = traffic
        .properties
        .prepare_rebase(
            &mut staged,
            &reach,
            &sim.read::<ParkingManagement>(),
            &BTreeSet::new(),
            budget.road_work_remaining(),
        )
        .map_err(|reason| site("validate_tram_access:entrance_rebase", reason))?;
    if let Some(frontage) = rebase.retired_frontage() {
        return Err(site(
            "validate_tram_access:entrance_rebase",
            Rejection::TramFrontageAccess(frontage),
        ));
    }
    crate::map_dynamic::transit::verify_projected_road_stops(sim, live, &staged, &affected, budget)
        .map_err(|reason| site("validate_tram_access:stop_or_service_leg", reason))?;

    let mut before_parking = traffic.properties.projected_curb_masks(
        live,
        &Default::default(),
        budget.road_work_remaining(),
    )?;
    let mut after_parking =
        traffic
            .properties
            .projected_curb_masks(&staged, &rebase, budget.road_work_remaining())?;
    // Freight matching can search over several junctions, so a depot's loading bay may
    // be on a different road. Check matching and the truck router's curb fallback.
    let mut matching_components = BTreeMap::new();
    for depot in depot_buildings(sim, budget)? {
        let Some((before, after)) = live.get(depot).zip(staged.get(depot)) else {
            continue;
        };
        if !crate::map_dynamic::freight_bays_eligible(before.kind) {
            continue;
        }
        let matching_lost = if let Some(lane) = freight_access_lane(live, depot, budget)? {
            let before_component = live.driving_component(lane).unwrap();
            if let Some(after_component) = freight_access_lane(&staged, depot, budget)?
                .and_then(|lane| staged.driving_component(lane))
            {
                // Dispatch matches depots by equality within each map's driving components.
                // Component IDs themselves can change when a map is rebuilt.
                let (first_component, first_depot) = *matching_components
                    .entry(before_component)
                    .or_insert((after_component, depot));
                if first_component != after_component {
                    let frontage = if staged.driving_component(lane) == Some(after_component) {
                        first_depot
                    } else {
                        depot
                    };
                    return Err(site(
                        "validate_tram_access:freight_component",
                        Rejection::TramFrontageAccess(frontage),
                    ));
                }
                false
            } else {
                true
            }
        } else {
            false
        };
        let loading_work = |reason| site("validate_tram_access:loading_work", reason);
        let loading_lost = before_parking
            .projected_loading_access(live, before, budget.road_work_remaining())
            .map_err(loading_work)?
            && !after_parking
                .projected_loading_access(&staged, after, budget.road_work_remaining())
                .map_err(loading_work)?;
        if matching_lost || loading_lost {
            return Err(site(
                "validate_tram_access:freight_loading",
                Rejection::TramFrontageAccess(depot),
            ));
        }
    }

    // Curb removal also affects nearby buildings on neighbouring roads. A car can
    // look for a bay within its parking radius, even beyond the roads that reclip.
    let changed_curbs: Vec<_> = affected
        .iter()
        .filter_map(|&id| {
            let road = &live.roads()[id];
            road.lanes_iter()
                .any(|(_, kind)| kind == LaneKind::Parking)
                .then_some(road)
        })
        .collect();
    let radius = crate::map_dynamic::PERSONAL_CAR_ACCESS_RADIUS;
    let influence_work = changed_curbs
        .iter()
        .map(|road| road.points().len())
        .sum::<usize>();
    for (frontage, building) in live.buildings().iter() {
        budget.spend_road_work(1 + influence_work)?;
        let door = building.door_pos;
        if !building
            .connected_road
            .is_some_and(|id| affected.contains(&id))
            && !changed_curbs.iter().any(|road| {
                road.points()
                    .project_2d(door.xy())
                    .xy()
                    .is_close(door.xy(), radius + road.width * 0.5)
            })
        {
            continue;
        }
        let projected = &staged.buildings()[frontage];
        if personal_curb_access(live, building, &mut before_parking, budget)?
            && !personal_curb_access(&staged, projected, &mut after_parking, budget)?
            && !traffic
                .properties
                .projected_car_access(
                    &staged,
                    &rebase,
                    frontage,
                    projected.door_pos,
                    budget.road_work_remaining(),
                )
                .map_err(|reason| site("validate_tram_access:garage_walk_work", reason))?
        {
            return Err(site(
                "validate_tram_access:car_parking",
                Rejection::TramFrontageAccess(frontage),
            ));
        }
    }
    Ok(rebase)
}

fn personal_curb_access(
    map: &Map,
    building: &super::Building,
    parking: &mut crate::map_dynamic::ParkingManagement,
    budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    let Some(road) = building.connected_road.and_then(|id| map.get(id)) else {
        return Ok(false);
    };
    let parking = parking.projected_parking_access(
        building.door_pos,
        map,
        crate::map_dynamic::PERSONAL_CAR_ACCESS_RADIUS,
        budget.road_work_remaining(),
        |spot| {
            map.parking_to_drive(spot).is_none_or(|target| {
                !road.lanes_iter().any(|(lane, kind)| {
                    kind == LaneKind::Driving
                        && map.driving_component(lane) == map.driving_component(target)
                })
            })
        },
    )?;
    Ok(parking.is_some())
}

pub(crate) fn driving_leg_reaches(
    map: &Map,
    from: (LaneID, f32),
    to: (LaneID, f32),
    budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    EditedGraph::unchanged(map).reaches(from, to, budget)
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
    tram_edit: bool,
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
    verify_direction_handoff(sim, road, removed, &moved, &[], tram_edit, budget)?;
    // A walker on a lane the track moves is put back on the nearest sidewalk and routed again
    // when the edit commits (`RoadEditTraffic::reconcile`), as it is after any rebuilt junction.
    if tram_edit {
        return Ok(());
    }
    let world = sim.world();
    budget.spend_road_work(world.humans.len())?;
    let walking = |kind| match kind {
        TraverseKind::Lane(id) => moved.contains(&id),
        TraverseKind::Turn(turn) => turn.parent == road.src || turn.parent == road.dst,
    };
    for human in world.humans.values() {
        if human.location != crate::transportation::Location::Outside {
            continue;
        }
        if human
            .it
            .get_travers()
            .is_some_and(|path| walking(path.kind))
        {
            return Err(site("verify_curb_handoff:pedestrian_on_moved_lane", Rejection::BusyConflict));
        }
    }
    Ok(())
}

/// Work to regenerate one junction's turns: the pairs of vehicle lanes that
/// can face each other (at most a quarter of the square of their number),
/// the walking turns around its arms, and the curve each turn is given. A
/// roundabout layout is generated up to three times.
fn turn_rebuild_work(vehicle_lanes: usize, arms: usize) -> usize {
    const TURN_BUILD_WORK: usize = 64;
    const LAYOUTS: usize = 3;

    let pairs = (vehicle_lanes.saturating_mul(vehicle_lanes) / 4)
        .saturating_add(arms.saturating_mul(3))
        .saturating_add(arms.saturating_mul(arms));
    pairs
        .saturating_add(1)
        .saturating_mul(TURN_BUILD_WORK * LAYOUTS)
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
        // Reserve the turn generation the edit triggers even where no movement
        // is made: the junction's turns are rebuilt from its lanes as they
        // stand afterwards.
        let intersection = map.get(id).ok_or(Rejection::MissingReference)?;
        let mut lanes = MAX_LANES;
        // TRAM-AUDIT: This turn budget covers stock road vehicles. Meter tram turns separately.
        let mut vehicle_lanes = 0usize;
        for &id in &intersection.roads {
            let neighbor = map.get(id).ok_or(Rejection::MissingReference)?;
            // TRAM-AUDIT: Include tram track when deciding whether to defer this edit to projection.
            if neighbor.lanes_iter().any(|(_, kind)| kind.is_rail()) {
                return Ok(None);
            }
            lanes += neighbor.n_lanes();
            vehicle_lanes += neighbor
                .lanes_iter()
                .filter(|&(_, kind)| kind.vehicles())
                .count();
        }
        if lanes > 128 {
            return Err(Rejection::RoadWorkLimit);
        }
        let current = road
            .lanes_iter()
            .filter(|&(_, kind)| kind.vehicles())
            .count();
        let planned = pattern
            .lanes()
            .filter(|&(kind, _, _)| kind.vehicles())
            .count();
        vehicle_lanes = vehicle_lanes
            .saturating_sub(current)
            .saturating_add(planned);
        budget.spend_road_work(turn_rebuild_work(vehicle_lanes, intersection.roads.len()))?;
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
        remove.push(id);
    }
    let added: Vec<_> = lanes
        .iter()
        .filter_map(|(_, placement)| match placement {
            LanePlacement::Add(lane) if lane.kind == LaneKind::Driving => {
                Some((lane.src, lane.dst))
            }
            _ => None,
        })
        .collect();
    verify_direction_handoff(sim, road, &remove, &remove, &added, false, budget)?;
    Ok(Some((
        DirectionEdits { remove, lanes },
        retained,
        speed_edits,
    )))
}

/// A lane of the driving graph once the edit is made.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Node {
    Lane(LaneID),
    /// The `n`th lane the edit adds.
    Added(usize),
}

/// A lane the edit adds. Its turns come from the junction turn policy once the
/// edit is made, which a preview cannot project from `&Simulation`, so it is
/// given every turn a driving lane at its junctions could have. The check
/// therefore denies an edit only when no turn layout could keep a route; a
/// route that survives only through turns the policy withholds goes unseen.
struct AddedLane {
    src: IntersectionID,
    dst: IntersectionID,
    /// Driving lanes that can turn onto it at `src`.
    entering: Vec<LaneID>,
    /// Driving lanes it can turn onto at `dst`.
    leaving: Vec<LaneID>,
}

/// The driving graph with some lanes taken out and others added.
struct EditedGraph<'a> {
    map: &'a Map,
    removed: &'a [LaneID],
    added: Vec<AddedLane>,
}

impl<'a> EditedGraph<'a> {
    fn unchanged(map: &'a Map) -> Self {
        Self {
            map,
            removed: &[],
            added: Vec::new(),
        }
    }

    /// The graph without `removed` and with a lane from `src` to `dst` for
    /// each pair of `added`.
    fn new(
        map: &'a Map,
        removed: &'a [LaneID],
        added: &[(IntersectionID, IntersectionID)],
        budget: &mut PrepareBudget,
    ) -> Result<Self, Rejection> {
        let mut graph = Self::unchanged(map);
        graph.removed = removed;
        for &(src, dst) in added {
            let entering = graph.driving_lanes_at(src, false, budget)?;
            let leaving = graph.driving_lanes_at(dst, true, budget)?;
            graph.added.push(AddedLane {
                src,
                dst,
                entering,
                leaving,
            });
        }
        Ok(graph)
    }

    /// The driving lanes that start, or end, at `junction` and outlast the edit.
    fn driving_lanes_at(
        &self,
        junction: IntersectionID,
        starting: bool,
        budget: &mut PrepareBudget,
    ) -> Result<Vec<LaneID>, Rejection> {
        let joint = self.map.get(junction).ok_or(Rejection::MissingReference)?;
        let mut lanes = Vec::new();
        for &arm in &joint.roads {
            let arm = self.map.get(arm).ok_or(Rejection::MissingReference)?;
            budget.spend_road_work(arm.n_lanes().saturating_mul(self.removed.len() + 1))?;
            for (id, kind) in arm.lanes_iter() {
                if kind != LaneKind::Driving || self.removed.contains(&id) {
                    continue;
                }
                let lane = self.map.get(id).ok_or(Rejection::MissingReference)?;
                if (if starting { lane.src } else { lane.dst }) == junction {
                    lanes.push(id);
                }
            }
        }
        Ok(lanes)
    }

    fn survives(&self, node: Node) -> bool {
        match node {
            Node::Lane(lane) => !self.removed.contains(&lane),
            Node::Added(_) => true,
        }
    }

    /// Calls `visit` with each lane that follows `node`, or that precedes it
    /// when not `forward`.
    fn step(
        &self,
        node: Node,
        forward: bool,
        budget: &mut PrepareBudget,
        visit: &mut impl FnMut(Node),
    ) -> Result<(), Rejection> {
        match node {
            Node::Lane(lane) => {
                let data = self.map.get(lane).ok_or(Rejection::MissingReference)?;
                let junction = self
                    .map
                    .get(if forward { data.dst } else { data.src })
                    .ok_or(Rejection::MissingReference)?;
                budget.spend_road_work(
                    junction
                        .raw_turns()
                        .len()
                        .saturating_add(self.added.len())
                        .saturating_add(1),
                )?;
                for turn in junction.raw_turns() {
                    let (near, far) = if forward {
                        (turn.id.src, turn.id.dst)
                    } else {
                        (turn.id.dst, turn.id.src)
                    };
                    if near == lane
                        // TRAM-AUDIT: projected driving walks will need a separate tram proof.
                        && turn.kind == super::TurnKind::Driving
                        && !self.removed.contains(&far)
                        && self.map.allows_turn(turn.id)
                    {
                        visit(Node::Lane(far));
                    }
                }
                for (index, added) in self.added.iter().enumerate() {
                    let meets = if forward {
                        added.src == data.dst
                    } else {
                        added.dst == data.src
                    };
                    if meets {
                        visit(Node::Added(index));
                    }
                }
            }
            Node::Added(index) => {
                let added = self.added.get(index).ok_or(Rejection::MissingReference)?;
                let lanes = if forward {
                    &added.leaving
                } else {
                    &added.entering
                };
                budget.spend_road_work(
                    lanes
                        .len()
                        .saturating_add(self.added.len())
                        .saturating_add(1),
                )?;
                lanes.iter().for_each(|&lane| visit(Node::Lane(lane)));
                for (other, next) in self.added.iter().enumerate() {
                    let meets = if forward {
                        next.src == added.dst
                    } else {
                        next.dst == added.src
                    };
                    if meets {
                        visit(Node::Added(other));
                    }
                }
            }
        }
        Ok(())
    }

    /// Lanes reachable from `seeds` along traffic when `forward`, against it
    /// otherwise. The flood stops as soon as every lane of `until` is reached.
    fn flood(
        &self,
        seeds: impl IntoIterator<Item = Node>,
        forward: bool,
        until: &BTreeSet<Node>,
        budget: &mut PrepareBudget,
    ) -> Result<BTreeSet<Node>, Rejection> {
        let mut visited: BTreeSet<_> = seeds
            .into_iter()
            .filter(|&node| self.survives(node))
            .collect();
        let mut missing = until.iter().filter(|node| !visited.contains(node)).count();
        if missing == 0 && !until.is_empty() {
            return Ok(visited);
        }
        let mut frontier: VecDeque<_> = visited.iter().copied().collect();
        let mut next = Vec::new();
        while let Some(node) = frontier.pop_front() {
            next.clear();
            self.step(node, forward, budget, &mut |found| next.push(found))?;
            for &found in &next {
                if visited.insert(found) {
                    if until.contains(&found) {
                        missing -= 1;
                        if missing == 0 {
                            return Ok(visited);
                        }
                    }
                    frontier.push_back(found);
                }
            }
        }
        Ok(visited)
    }

    /// Whether a vehicle can drive from `from` to `to`: along the same lane
    /// when `to` lies ahead of `from`, otherwise through one or more turns.
    fn reaches(
        &self,
        from: (LaneID, f32),
        to: (LaneID, f32),
        budget: &mut PrepareBudget,
    ) -> Result<bool, Rejection> {
        let (start, end) = (Node::Lane(from.0), Node::Lane(to.0));
        if !self.survives(start) || !self.survives(end) {
            return Ok(false);
        }
        if from.0 == to.0 && from.1 <= to.1 {
            return Ok(true);
        }
        let mut visited = BTreeSet::from([start]);
        let mut frontier = VecDeque::from([start]);
        let mut next = Vec::new();
        while let Some(node) = frontier.pop_front() {
            next.clear();
            self.step(node, true, budget, &mut |found| next.push(found))?;
            for &found in &next {
                if found == end {
                    return Ok(true);
                }
                if visited.insert(found) {
                    frontier.push_back(found);
                }
            }
        }
        Ok(false)
    }
}

/// Work charged for one lookup of a lane's driving component or a building's
/// record.
const LOOKUP_WORK: usize = 2;
/// Work charged for the bookkeeping of resolving one depot's truck access,
/// besides the lookups and searches it metes out.
const ACCESS_WORK: usize = 16;
/// Work charged for asking the route index whether a route may exist: the
/// most component edges it visits before leaving the answer to a search.
const ROUTE_INDEX_WORK: usize = 256;
/// How many rounds outward from the nearest lane a curb search takes before it
/// gives up, as in `ParkingManagement::reserve_near`.
const CURB_SEARCH_ROUNDS: usize = 7;

fn nearest_driving_lane(
    map: &Map,
    pos: geom::Vec3,
    budget: &mut PrepareBudget,
) -> Result<Option<LaneID>, Rejection> {
    map.nearest_driving_lane_metered(pos, None, budget.road_work_remaining())
        .map_err(|_| Rejection::RoadWorkLimit)
}

/// Charges the search `ParkingManagement::reserve_near` makes for a curb bay
/// starting from the driving lane `start`, before it is made. The search
/// widens by junction turns for up to `CURB_SEARCH_ROUNDS` rounds, scanning the
/// turns of both junctions of each lane and the bays of its curb lane. A
/// manager without reservations takes the first bay it meets, so the search
/// ends at the first lane that has one.
fn charge_curb_search(
    map: &Map,
    start: LaneID,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let mut potential = BTreeSet::from([start]);
    let mut next = BTreeSet::new();
    let mut visited = BTreeSet::new();
    for _ in 0..CURB_SEARCH_ROUNDS {
        if potential.is_empty() {
            break;
        }
        for &id in &potential {
            budget.spend_road_work(1)?;
            let Some(lane) = map.get(id).filter(|_| visited.insert(id)) else {
                continue;
            };
            if let Some((dst, src)) = map.get(lane.dst).zip(map.get(lane.src)) {
                budget.spend_road_work(dst.raw_turns().len() + src.raw_turns().len())?;
                next.extend(dst.turns_from(id).map(|(turn, _)| turn.dst));
                next.extend(src.turns_to(id).map(|(turn, _)| turn.src));
            }
            let bays = map
                .get(lane.parent)
                .and_then(|road| road.parking_next_to(lane))
                .and_then(|curb| map.parking.lane_spots.get(curb))
                .map_or(0, |spots| spots.len());
            if bays > 0 {
                return budget.spend_road_work(bays);
            }
        }
        std::mem::swap(&mut potential, &mut next);
        next.clear();
    }
    Ok(())
}

/// The driving lane a freight truck parks beside for `building`, resolved the
/// way `economy::cargo` resolves a depot's road access: the building needs a
/// road connection, the truck takes the curb bay nearest its door, and the lane
/// beside that bay must be in the same strongly connected driving component as
/// a lane of the building's own road. A depot without such access takes no
/// part in freight routes.
fn freight_access_lane(
    map: &Map,
    building: crate::map::BuildingID,
    budget: &mut PrepareBudget,
) -> Result<Option<LaneID>, Rejection> {
    use crate::map_dynamic::ParkingManagement;

    let Some(building) = map.get(building) else {
        return Ok(None);
    };
    let Some(connected) = building.connected_road.and_then(|road| map.get(road)) else {
        return Ok(None);
    };
    budget.spend_road_work(ACCESS_WORK + connected.n_lanes())?;
    // The curb search starts from the lane nearest the door.
    let Some(start) = nearest_driving_lane(map, building.door_pos, budget)? else {
        return Ok(None);
    };
    charge_curb_search(map, start, budget)?;
    let Ok(spot) = ParkingManagement::default().reserve_near(building.door_pos, map) else {
        return Ok(None);
    };
    let Some(drive_pos) = spot.park_pos(map) else {
        return Ok(None);
    };
    let Some(lane) = nearest_driving_lane(map, drive_pos, budget)? else {
        return Ok(None);
    };
    let Some(component) = map.driving_component(lane) else {
        return Ok(None);
    };
    Ok(connected
        .lanes_iter()
        .any(|(lane, _)| map.driving_component(lane) == Some(component))
        .then_some(lane))
}

/// Every company and freight station: the depots trucks route between.
fn depot_buildings(
    sim: &Simulation,
    budget: &mut PrepareBudget,
) -> Result<BTreeSet<crate::map::BuildingID>, Rejection> {
    let world = sim.world();
    budget.spend_road_work(world.companies.len() + world.freight_stations.len())?;
    let companies = world
        .companies
        .values()
        .map(|company| company.comp.building);
    let stations = world
        .freight_stations
        .values()
        .map(|station| station.f.building);
    Ok(companies.chain(stations).collect())
}

/// A transit leg: the lane and offset of one stop, and of the next.
type Leg = ((LaneID, u32), (LaneID, u32));

/// The legs of every running line. Each stop is looked up and each leg stored
/// once, however many lines share them.
fn transit_legs(
    transit: &crate::map_dynamic::Transit,
    budget: &mut PrepareBudget,
) -> Result<BTreeSet<Leg>, Rejection> {
    let mut legs = BTreeSet::new();
    for line in transit.lines.values().filter(|line| !line.suspended) {
        budget.spend_road_work(line.stops.len().saturating_mul(2).saturating_add(1))?;
        for (&from, &to) in line.stops.iter().zip(line.stops.iter().cycle().skip(1)) {
            let lanes = transit
                .stored_stop_lane(from)
                .zip(transit.stored_stop_lane(to));
            if let Some(((from, from_at), (to, to_at))) = lanes {
                legs.insert(((from, from_at.to_bits()), (to, to_at.to_bits())));
            }
        }
    }
    Ok(legs)
}

/// Driving lanes the removed lanes' junction turns lead into and out of.
struct RemovedFringe {
    entering: BTreeSet<LaneID>,
    leaving: BTreeSet<LaneID>,
}

impl RemovedFringe {
    fn new(map: &Map, removed: &[LaneID], budget: &mut PrepareBudget) -> Result<Self, Rejection> {
        let mut fringe = Self {
            entering: BTreeSet::new(),
            leaving: BTreeSet::new(),
        };
        for &lane in removed {
            let data = map.get(lane).ok_or(Rejection::MissingReference)?;
            for (joint, entering) in [(data.src, true), (data.dst, false)] {
                let joint = map.get(joint).ok_or(Rejection::MissingReference)?;
                budget.spend_road_work(joint.raw_turns().len())?;
                for turn in joint.raw_turns() {
                    let (near, far) = if entering {
                        (turn.id.dst, turn.id.src)
                    } else {
                        (turn.id.src, turn.id.dst)
                    };
                    if near == lane
                        // TRAM-AUDIT: parameterize the removed fringe by the movement mode.
                        && turn.kind == super::TurnKind::Driving
                        && !removed.contains(&far)
                        && map.allows_turn(turn.id)
                    {
                        let side = if entering {
                            &mut fringe.entering
                        } else {
                            &mut fringe.leaving
                        };
                        side.insert(far);
                    }
                }
            }
        }
        Ok(fringe)
    }
}

/// Whether the lanes around the removed ones, and the lanes added in their
/// place, stay together in one strongly connected part of the edited graph.
/// That keeps every lane of the removed lanes' own component connected both
/// ways, and so every route between two of them: a lane of the component that
/// loses a path through the removed lanes finds one by way of their ends, which
/// lie on a cycle with them. Lanes outside the component, such as a one-way
/// dead end the road's turns lead into, have no say. The floods stop as soon as
/// they have found every end, so in a connected network this costs about the
/// distance between the junctions.
fn component_stays_connected(
    map: &Map,
    graph: &EditedGraph,
    removed: &[LaneID],
    core: &BTreeSet<usize>,
    budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    let fringe = RemovedFringe::new(map, removed, budget)?;
    let mut ends: BTreeMap<usize, BTreeSet<Node>> = BTreeMap::new();
    for &lane in fringe.entering.iter().chain(&fringe.leaving) {
        budget.spend_road_work(1)?;
        if let Some(component) = map.driving_component(lane).filter(|c| core.contains(c)) {
            ends.entry(component).or_default().insert(Node::Lane(lane));
        }
    }
    for ends in ends.values_mut() {
        ends.extend((0..graph.added.len()).map(Node::Added));
        let Some(&seed) = ends.first().filter(|_| ends.len() > 1) else {
            continue;
        };
        for forward in [true, false] {
            if !ends.is_subset(&graph.flood([seed], forward, ends, budget)?) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Fails with `BusyConflict` when two depots that trucks route between now,
/// all in the removed lanes' component, would no longer reach each other. A
/// depot whose access lane is removed uses the lane that replaces it.
fn verify_depots_connected(
    map: &Map,
    graph: &EditedGraph,
    core: &BTreeSet<usize>,
    depots: &[crate::map::BuildingID],
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let mut groups: BTreeMap<usize, (BTreeSet<Node>, usize)> = BTreeMap::new();
    for &id in depots {
        let Some(lane) = freight_access_lane(map, id, budget)? else {
            continue;
        };
        let Some(component) = map.driving_component(lane).filter(|c| core.contains(c)) else {
            continue;
        };
        let (nodes, stranded) = groups.entry(component).or_default();
        if !graph.survives(Node::Lane(lane)) {
            if graph.added.is_empty() {
                *stranded += 1;
            } else {
                nodes.insert(Node::Added(0));
            }
        } else {
            nodes.insert(Node::Lane(lane));
        }
    }
    for (nodes, stranded) in groups.into_values() {
        // A stranded depot and any other depot of the component are cut.
        if stranded > 0 && stranded + nodes.len() > 1 {
            return Err(site("verify_depots_connected:depot_pair_disconnected", Rejection::BusyConflict));
        }
        let Some(&seed) = nodes.first().filter(|_| nodes.len() > 1) else {
            continue;
        };
        for forward in [true, false] {
            if !nodes.is_subset(&graph.flood([seed], forward, &nodes, budget)?) {
                return Err(site("verify_depots_connected:depot_pair_disconnected", Rejection::BusyConflict));
            }
        }
    }
    Ok(())
}

/// The driving edit's added edges are stock lanes. Tram service is proved
/// separately when the set of removed lanes includes reserved tracks.
fn verify_tram_service_routes(
    sim: &Simulation,
    map: &Map,
    removed: &[LaneID],
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    use crate::map::tram_routes::TramRoutes;
    use crate::map::TramRouteError;

    if !removed.iter().any(|&id| map.get(id).is_some_and(|lane| lane.kind.is_tram())) {
        return Ok(());
    }
    let tram = sim.read::<crate::map_dynamic::transit::TramTransit>();
    if tram.stops.is_empty() {
        return Ok(());
    }
    let transit = sim.read::<crate::map_dynamic::Transit>();
    let before = map.tram_routes_for_work(budget.road_work_remaining())
        .map_err(|_| Rejection::TransitWorkLimit)?;
    let after = TramRoutes::projected(map, removed, budget)?;
    let check = |graph: &TramRoutes, a, b, work: &mut usize| {
        match graph.path(map, a, b, work) {
            Ok(_) => Ok(true),
            Err(TramRouteError::NoRoute | TramRouteError::EndpointNotTram) => Ok(false),
            Err(TramRouteError::Budget) => Err(Rejection::TransitWorkLimit),
        }
    };
    for line in transit.lines.values().filter(|line| !line.suspended) {
        budget.spend_road_work(line.stops.len() + 1)?;
        if !line.stops.iter().any(|id| tram.stops.contains(id)) {
            continue;
        }
        for (&from, &to) in line.stops.iter().zip(line.stops.iter().cycle().skip(1)) {
            let from = transit.stored_stop_lane(from).ok_or(Rejection::BusyConflict)?;
            let to = transit.stored_stop_lane(to).ok_or(Rejection::BusyConflict)?;
            if removed.contains(&from.0) || removed.contains(&to.0) {
                return Err(site("verify_tram_service_routes:stop_lane_removed", Rejection::BusyConflict));
            }
            if from.0 == to.0 && from.1 <= to.1 {
                continue;
            }
            if !check(&after, from.0, to.0, budget.road_work_remaining())?
                && check(before, from.0, to.0, budget.road_work_remaining())?
            {
                return Err(site("verify_tram_service_routes:tram_leg_disconnected", Rejection::BusyConflict));
            }
        }
    }
    Ok(())
}

/// Fails with `BusyConflict` when the edit would cut a route between two
/// driving lanes that is open now: a transit leg, or the way between two
/// depots. Routes that were already closed are not the edit's doing.
///
/// Dispatch serves two depots whose access lanes share a strongly connected
/// component, and a route that stays inside one never leaves it, so only
/// services in the component of the removed lanes can lose routes between
/// them; a leg between components is checked by search when the route index
/// says it may cross them. The component itself stays connected when the
/// removed lanes' neighbours do, and `component_stays_connected` proves that
/// near the edit. The depots are resolved, each at the cost of a curb search,
/// only when it does not hold.
fn verify_service_routes(
    sim: &Simulation,
    map: &Map,
    removed: &[LaneID],
    added: &[(IntersectionID, IntersectionID)],
    projected_stops: bool,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    verify_tram_service_routes(sim, map, removed, budget)?;
    let legs = transit_legs(&sim.read::<crate::map_dynamic::Transit>(), budget)?;
    let depots = depot_buildings(sim, budget)?;
    if legs.is_empty() && depots.len() < 2 {
        return Ok(());
    }
    budget.spend_road_work(removed.len())?;
    let driving: Vec<_> = removed
        .iter()
        .copied()
        .filter(|&lane| {
            map.get(lane)
                .is_some_and(|lane| lane.kind == LaneKind::Driving)
        })
        .collect();
    if driving.is_empty() {
        return Ok(());
    }
    let core: BTreeSet<_> = driving
        .iter()
        .filter_map(|&lane| map.driving_component(lane))
        .collect();
    let graph = EditedGraph::new(map, removed, added, budget)?;

    // Legs inside the component may lose their route, and legs that are not
    // inside any one component may cross the removed lanes on the way.
    let mut inside = Vec::new();
    let mut crossing = Vec::new();
    for (from, to) in legs {
        budget.spend_road_work(LOOKUP_WORK)?;
        if projected_stops && (removed.contains(&from.0) || removed.contains(&to.0)) {
            continue; // Check the replacement berths on the staged topology.
        }
        let leg = (
            (from.0, f32::from_bits(from.1)),
            (to.0, f32::from_bits(to.1)),
        );
        match (map.driving_component(from.0), map.driving_component(to.0)) {
            (Some(a), Some(b)) if a == b => {
                if core.contains(&a) {
                    inside.push(leg);
                }
            }
            _ => crossing.push(leg),
        }
    }
    let mut candidates = Vec::new();
    if depots.len() >= 2 {
        for &id in &depots {
            budget.spend_road_work(LOOKUP_WORK)?;
            let road = map
                .get(id)
                .and_then(|building| building.connected_road)
                .and_then(|road| map.get(road));
            let Some(road) = road else {
                continue;
            };
            budget.spend_road_work(road.n_lanes())?;
            if road.lanes_iter().any(|(lane, _)| {
                map.driving_component(lane)
                    .is_some_and(|component| core.contains(&component))
            }) {
                candidates.push(id);
            }
        }
    }
    if (!inside.is_empty() || candidates.len() >= 2)
        && !component_stays_connected(map, &graph, &driving, &core, budget)?
    {
        for &(from, to) in &inside {
            if !graph.reaches(from, to, budget)? {
                return Err(site("verify_service_routes:transit_leg_disconnected", Rejection::BusyConflict));
            }
        }
        verify_depots_connected(map, &graph, &core, &candidates, budget)?;
    }

    let unchanged = EditedGraph::unchanged(map);
    for (from, to) in crossing {
        // Only a leg that can use a removed lane can lose its route.
        let mut touches = false;
        for &lane in &driving {
            budget.spend_road_work(2 * ROUTE_INDEX_WORK)?;
            touches = (from.0 == lane || map.can_drive_between(from.0, lane))
                && (to.0 == lane || map.can_drive_between(lane, to.0));
            if touches {
                break;
            }
        }
        if touches && !graph.reaches(from, to, budget)? && unchanged.reaches(from, to, budget)? {
            return Err(site("verify_service_routes:transit_leg_crossing_disconnected", Rejection::BusyConflict));
        }
    }
    Ok(())
}

/// `removed` are the lanes the edit deletes, `changed` every lane it deletes or moves and `added`
/// the driving lanes it adds, as the junctions they join.
fn verify_direction_handoff(
    sim: &Simulation,
    road: &Road,
    removed: &[LaneID],
    changed: &[LaneID],
    added: &[(IntersectionID, IntersectionID)],
    projected_stops: bool,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    if !projected_stops {
        let transit = sim.read::<crate::map_dynamic::Transit>();
        for stop in transit.stops.values() {
            budget.spend_road_work(road.interfaced_points().len())?;
            if road
                .interfaced_points()
                .project(stop.berth)
                .is_close(stop.berth, road.width * 0.5 + 0.25)
            {
                return Err(site(
                    "verify_direction_handoff:stop_berth_near_road",
                    Rejection::BusyConflict,
                ));
            }
        }
    }
    let map = sim.map();
    verify_service_routes(sim, &map, removed, added, projected_stops, budget)?;
    let vehicles = &sim.world().vehicles;
    budget.spend_road_work(vehicles.len())?;
    let affected = |kind| match kind {
        TraverseKind::Lane(id) => changed.contains(&id),
        TraverseKind::Turn(turn) => turn.parent == road.src || turn.parent == road.dst,
    };
    for vehicle in vehicles.values() {
        if vehicle.vehicle.state.is_parked() || vehicle.collider.is_none() {
            continue;
        }
        if let Some(path) = vehicle.it.get_travers() {
            if affected(path.kind) {
                return Err(site(
                    "verify_direction_handoff:vehicle_on_changed_lane_or_turn",
                    if matches!(vehicle.vehicle.kind, crate::transportation::VehicleKind::Tram) {
                        Rejection::TramOccupied
                    } else {
                        Rejection::BusyConflict
                    },
                ));
            }
            // The nose can already be on an unchanged lane while the rear is
            // still sweeping the junction that will be rebuilt.
            if let TraverseKind::Lane(id) = path.kind {
                if let Some(lane) = map.get(id).filter(|lane| lane.kind.vehicles()) {
                    let (entrance, start) = match path.dir {
                        super::TraverseDirection::Forward => (lane.src, lane.points.first()),
                        super::TraverseDirection::Backward => (lane.dst, lane.points.last()),
                    };
                    let rear = vehicle.vehicle.kind.width() * 0.5;
                    if (entrance == road.src || entrance == road.dst)
                        && start.is_close(vehicle.trans.pos, rear + 0.8)
                    {
                        return Err(site("verify_direction_handoff:vehicle_nose_at_end_junction", Rejection::BusyConflict));
                    }
                }
            }
            continue;
        }
        // A vehicle between traversals can still occupy a lane the edit moves.
        let pos = vehicle.trans.pos;
        let extent = vehicle.vehicle.kind.width() * 0.5;
        for &id in changed {
            let lane = &map.lanes()[id];
            if !lane.kind.vehicles() {
                continue;
            }
            budget.spend_road_work(lane.points.len())?;
            if lane.points.project_dist2(pos) < (extent + lane.kind.width() * 0.5).powi(2) {
                return Err(site("verify_direction_handoff:vehicle_between_traversals_on_lane", Rejection::BusyConflict));
            }
        }
        for joint in [road.src, road.dst] {
            let joint = &map.intersections()[joint];
            if !joint.pos.is_close(pos, joint.radius + extent) {
                continue;
            }
            for turn in joint
                .raw_turns()
                // TRAM-AUDIT: lane handoff will need a separate tram movement check.
                .filter(|turn| turn.kind == super::TurnKind::Driving)
            {
                budget.spend_road_work(turn.points.len())?;
                if turn.points.project_dist2(pos) < (extent + 1.0).powi(2) {
                    return Err(site("verify_direction_handoff:vehicle_between_traversals_in_junction", Rejection::BusyConflict));
                }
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
    if pattern.has_tram() {
        return Err(Rejection::TransitNotImplemented);
    }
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
mod tests {
    use super::*;
    use crate::map::BuildingID;
    use crate::tests::TestCtx;
    use crate::world_command::{CommandOutcomes, WorldCommand};
    use geom::{vec2, vec3, OBB};
    use prototypes::GoodsCompanyID;

    /// A goods company building beside `road`, connected to it.
    fn depot(ctx: &mut TestCtx, pos: geom::Vec2, road: RoadID) -> BuildingID {
        let proto = GoodsCompanyID::new("flour-factory").prototype();
        ctx.g
            .apply_commands([&WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(pos, vec2(1.0, 0.0), 20.0, 20.0),
                kind: crate::map::BuildingKind::GoodsCompany(proto.id),
                gen: proto.bgen,
                zone: None,
                connected_road: Some(road),
            }]);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);
        let map = ctx.g.map();
        map.buildings()
            .iter()
            .find(|(_, building)| building.obb.center() == pos)
            .map(|(id, _)| id)
            .unwrap()
    }

    fn driving_lanes(map: &Map, road: RoadID) -> Vec<LaneID> {
        map.get(road)
            .unwrap()
            .lanes_iter()
            .filter(|&(_, kind)| kind == LaneKind::Driving)
            .map(|(id, _)| id)
            .collect()
    }

    #[test]
    fn nearest_lane_lookup_matches_the_map_and_charges_what_it_visits() {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        let map = ctx.g.map();
        // Within 20 m, within 100 m, and with no road in reach.
        for pos in [vec3(245., 110., 0.), vec3(245., 170., 0.), vec3(245., 400., 0.)] {
            let mut budget = PrepareBudget::for_preview(1_000_000);
            let lane = nearest_driving_lane(&map, pos, &mut budget).unwrap();
            assert_eq!(lane, map.nearest_lane(pos, LaneKind::Driving, None));
            let spent = 1_000_000 - *budget.road_work_remaining();
            assert!(spent >= 3, "spent {spent} at {pos:?}");
            // The lookup fails safe when its work runs out.
            let mut budget = PrepareBudget::for_preview(spent - 1);
            assert_eq!(
                nearest_driving_lane(&map, pos, &mut budget),
                Err(Rejection::RoadWorkLimit)
            );
        }
        // The lookup with no road in reach scans every lane.
        let mut near = PrepareBudget::for_preview(1_000_000);
        nearest_driving_lane(&map, vec3(245., 110., 0.), &mut near).unwrap();
        let mut far = PrepareBudget::for_preview(1_000_000);
        nearest_driving_lane(&map, vec3(245., 400., 0.), &mut far).unwrap();
        assert!(*far.road_work_remaining() < *near.road_work_remaining());
    }

    #[test]
    fn nearest_lane_lookup_charges_the_cells_and_lanes_it_scans() {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        let map = ctx.g.map();
        // With no road in reach the lookup scans every lane and projects onto
        // each driving one: it pays for all their points.
        let points: usize = map
            .lanes()
            .values()
            .filter(|lane| lane.kind == LaneKind::Driving)
            .map(|lane| lane.points.len())
            .sum();
        let mut budget = PrepareBudget::for_preview(1_000_000);
        nearest_driving_lane(&map, vec3(245., 400., 0.), &mut budget).unwrap();
        let spent = 1_000_000 - *budget.road_work_remaining();
        assert!(spent >= map.lanes().len() + points, "spent {spent}");
        // Within reach it pays for the cells under its query instead.
        let (center, radius) = (vec3(245., 110., 0.), 20.0);
        let reach = vec2(radius, radius);
        let mut cells = 1_000_000;
        map.spatial_map()
            .reserve_construction_query(
                AABB::new_ll_ur(center.xy() - reach, center.xy() + reach),
                &mut cells,
            )
            .unwrap();
        let mut near = PrepareBudget::for_preview(1_000_000);
        nearest_driving_lane(&map, center, &mut near).unwrap();
        let spent = 1_000_000 - *near.road_work_remaining();
        assert!(spent >= 1_000_000 - cells, "spent {spent}");
        assert!(*near.road_work_remaining() > *budget.road_work_remaining());
    }

    #[test]
    fn a_depots_truck_access_is_the_lane_dispatch_resolves_and_is_charged() {
        let mut ctx = TestCtx::new();
        let street = |y| {
            ctx.build_roads(&[vec3(75., y, 0.), vec3(450., y, 0.)]);
            let map = ctx.g.map();
            map.roads()
                .iter()
                .find(|(_, road)| road.points()[0].y == y)
                .map(|(id, _)| id)
                .unwrap()
        };
        let (near, far) = (street(100.), street(400.));
        let a = depot(&mut ctx, vec2(245., 130.), near);
        let b = depot(&mut ctx, vec2(245., 430.), far);
        let map = ctx.g.map();
        for (depot, road) in [(a, near), (b, far)] {
            let mut budget = PrepareBudget::for_preview(1_000_000);
            let lane = freight_access_lane(&map, depot, &mut budget)
                .unwrap()
                .unwrap();
            assert_eq!(map.get(lane).unwrap().parent, road);
            // Resolving it is charged, down to the curb search, and fails
            // safe when the work runs out.
            let spent = 1_000_000 - *budget.road_work_remaining();
            assert!(spent >= ACCESS_WORK, "spent {spent}");
            let mut budget = PrepareBudget::for_preview(spent - 1);
            assert_eq!(
                freight_access_lane(&map, depot, &mut budget),
                Err(Rejection::RoadWorkLimit)
            );
        }
    }

    #[test]
    fn tram_street_preserves_freight_pairs_when_the_replacement_bay_changes_component() {
        use crate::map::MapProject;

        let mut ctx = TestCtx::new();
        let (road, north) = {
            let mut map = ctx.g.map_mut();
            let a = (250.0, 300.0);
            let b = (550.0, 300.0);
            let mut connect = |from: (f32, f32), to: (f32, f32), one_way, parking, speed| {
                let ground = |(x, y)| vec3(x, y, 0.0);
                let from = map.project(ground(from), 0.0, ProjectFilter::ALL);
                let to_pos = ground(to);
                let to = map.project(to_pos, 0.0, ProjectFilter::ALL);
                let to = if to.kind == ProjectKind::Ground {
                    MapProject::ground(to_pos)
                } else {
                    to
                };
                let pattern = LanePatternBuilder::new()
                    .one_way(one_way)
                    .parking(parking)
                    .speed_limit(speed)
                    .build();
                map.make_connection(from, to, None, &pattern).unwrap().1
            };
            let road = connect(a, b, false, true, 12.0);
            // Each direction of the frontage belongs to its own loop.
            let north_path = [
                b,
                (550.0, 420.0),
                (550.0, 540.0),
                (250.0, 540.0),
                (250.0, 420.0),
                a,
            ];
            let south_path = [a, (250.0, 160.0), (550.0, 160.0), b];
            let mut north = Vec::new();
            for (i, pair) in north_path.windows(2).enumerate() {
                north.push(connect(pair[0], pair[1], true, i == 2, 13.0 + i as f32));
            }
            let mut south = Vec::new();
            for (i, pair) in south_path.windows(2).enumerate() {
                south.push(connect(pair[0], pair[1], true, i == 2, 13.0 + i as f32));
            }
            // Keep the transfer from the south loop to the north loop at B,
            // but disallow the reverse at A. The curb search traverses turns
            // in either direction and can discover the south loop's bay.
            let joint = map.roads()[road].src;
            let turn = map.intersections()[joint]
                .turns()
                .find(|turn| {
                    map.lanes()[turn.id.src].parent == north[4]
                        && map.lanes()[turn.id.dst].parent == south[0]
                        && turn.kind == crate::map::TurnKind::Driving
                })
                .unwrap()
                .id;
            map.install_junction_rules(joint, JunctionRules::new(vec![], vec![turn]).unwrap());
            (road, north[2])
        };
        let a = depot(&mut ctx, vec2(475.0, 275.0), road);
        let b = depot(&mut ctx, vec2(400.0, 565.0), north);
        let mut budget = PrepareBudget::for_preview(crate::map::MAX_WATER_BATCH_WORK);
        let component = |map: &Map, depot, budget: &mut PrepareBudget| {
            let lane = freight_access_lane(map, depot, budget).unwrap().unwrap();
            map.driving_component(lane).unwrap()
        };
        let convert = {
            let map = ctx.g.map();
            assert_eq!(
                component(&map, a, &mut budget),
                component(&map, b, &mut budget)
            );
            let mut projected = map.clone();
            let bare = LanePatternBuilder::new()
                .parking(false)
                .speed_limit(12.0)
                .build();
            let curb =
                prepare_curb_edit(&ctx.g, &map, &map.roads()[road], &bare, false, &mut budget)
                    .unwrap()
                    .unwrap();
            projected.install_curb_lanes(road, curb.edit);
            assert_ne!(
                component(&projected, a, &mut budget),
                component(&projected, b, &mut budget),
                "both depots still have parking, but on separate driving loops",
            );
            let mut pattern = map.roads()[road].pattern(map.lanes());
            for side in [&mut pattern.lanes_forward, &mut pattern.lanes_backward] {
                let curb = side
                    .iter_mut()
                    .find(|(kind, _)| *kind == LaneKind::Parking)
                    .unwrap();
                curb.0 = LaneKind::Tram;
            }
            RoadUpgrade::TramEdit(pattern)
        };
        let proto = GoodsCompanyID::new("flour-factory");
        for building in [a, b] {
            crate::souls::goods_company::company_soul(&mut ctx.g, building, proto)
                .expect("a depot with a freight fleet");
        }
        let stamp = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
        assert_eq!(
            preview_road_upgrade(&ctx.g, road, stamp, &convert, &mut budget).err(),
            Some(Rejection::TramFrontageAccess(a)),
        );
        assert_eq!(
            take_rejection_site(),
            Some("validate_tram_access:freight_component")
        );
    }

    #[test]
    fn tram_street_reports_the_existing_layout_rejection_site() {
        let ctx = TestCtx::new();
        let road = {
            let mut map = ctx.g.map_mut();
            let ground = |x| crate::map::MapProject::ground(vec3(x, 100.0, 0.0));
            let mut unsupported = LanePatternBuilder::new().build();
            unsupported.lanes_forward.insert(0, (LaneKind::Bus, 12.0));
            map.make_connection(ground(75.0), ground(450.0), None, &unsupported)
                .unwrap()
                .1
        };
        let mut budget = PrepareBudget::for_preview(crate::map::MAX_WATER_BATCH_WORK);
        let stamp = road_edit_stamp(&ctx.g, road, &mut budget).unwrap();
        let change = RoadUpgrade::TramEdit(LanePatternBuilder::tram(1).unwrap());
        assert_eq!(
            preview_road_upgrade(&ctx.g, road, stamp, &change, &mut budget).err(),
            Some(Rejection::InvalidRoadPattern),
        );
        assert_eq!(
            take_rejection_site(),
            Some("prepare_upgrade:validate_pattern_layout(existing)")
        );
    }

    #[test]
    fn tram_street_meters_projected_loading_lookup_and_rejected_bays() {
        let ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75.0, 100.0, 0.0), vec3(450.0, 100.0, 0.0)]);
        let road = {
            let map = ctx.g.map();
            let lane = map
                .nearest_lane(vec3(245.0, 100.0, 0.0), LaneKind::Driving, None)
                .unwrap();
            map.lanes()[lane].parent
        };
        let mut ctx = ctx;
        let depot = depot(&mut ctx, vec2(245.0, 130.0), road);
        let map = ctx.g.map();
        let site = &map.buildings()[depot];
        let mut parking = crate::map_dynamic::ParkingManagement::default();
        let mut tiny = 1;
        assert_eq!(
            parking.projected_loading_access(&map, site, &mut tiny),
            Err(Rejection::RoadWorkLimit),
        );

        let lane = map
            .nearest_lane(site.door_pos, LaneKind::Driving, None)
            .unwrap();
        let curb = map.roads()[road]
            .parking_next_to(&map.lanes()[lane])
            .unwrap();
        let bays = map
            .parking
            .closest_spots(curb, site.door_pos)
            .unwrap()
            .collect::<Vec<_>>();
        let mut open = 1_000_000;
        assert!(parking
            .projected_loading_access(&map, site, &mut open)
            .unwrap());
        for &bay in &bays[..bays.len() - 1] {
            parking.mask(bay);
        }
        let mut masked = 1_000_000;
        assert!(parking
            .projected_loading_access(&map, site, &mut masked)
            .unwrap());
        assert!(open - masked >= bays.len() - 1);
    }

    #[test]
    fn the_curb_search_is_charged_for_the_lanes_it_wanders_over() {
        use crate::map::LanePatternBuilder;
        use crate::map_dynamic::ParkingManagement;

        let ctx = TestCtx::new();
        let xs = [75., 175., 275., 375., 475.];
        let first = {
            let mut map = ctx.g.map_mut();
            let mut first = None;
            for (i, w) in xs.windows(2).enumerate() {
                let a = map.project(vec3(w[0], 100., 0.), 0.0, crate::map::ProjectFilter::ALL);
                let b = map.project(vec3(w[1], 100., 0.), 0.0, crate::map::ProjectFilter::ALL);
                // Each block differs in speed, so none of them merge.
                let pattern = LanePatternBuilder {
                    speed_limit: 10.0 + i as f32,
                    parking: RoadSides::new(i == 3, i == 3),
                    ..LanePatternBuilder::default()
                }
                .build();
                let road = map.make_connection(a, b, None, &pattern).unwrap().1;
                first.get_or_insert(road);
            }
            first.unwrap()
        };
        let map = ctx.g.map();
        // A door beside the bare first block, whose trucks park three blocks
        // on, and a door beside the last block, where bays are at hand.
        let charge = |door: geom::Vec3| {
            let start = map.nearest_lane(door, LaneKind::Driving, None).unwrap();
            let mut budget = PrepareBudget::for_preview(1_000_000);
            charge_curb_search(&map, start, &mut budget).unwrap();
            let spent = 1_000_000 - *budget.road_work_remaining();
            let mut short = PrepareBudget::for_preview(spent - 1);
            assert_eq!(
                charge_curb_search(&map, start, &mut short),
                Err(Rejection::RoadWorkLimit)
            );
            spent
        };
        let (wandering, direct) = (charge(vec3(100., 120., 0.)), charge(vec3(450., 120., 0.)));
        let bay = ParkingManagement::default()
            .reserve_near(vec3(100., 120., 0.), &map)
            .unwrap();
        let bay_road = map
            .get(map.parking.get(bay.id()).unwrap().parent)
            .unwrap()
            .parent;
        assert_ne!(bay_road, first, "the truck must wander off the bare block");
        assert!(wandering >= 2 * direct, "{wandering} against {direct}");
    }

    #[test]
    fn every_stop_of_a_line_is_charged_when_its_legs_are_collected() {
        use crate::map_dynamic::Transit;

        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
        let stops: Vec<_> = {
            let map = ctx.g.map();
            let lane = map
                .lanes()
                .values()
                .find(|lane| lane.kind == LaneKind::Driving)
                .unwrap();
            (1..=16)
                .map(|i| {
                    let (pos, dir) = lane
                        .points
                        .point_dir_along(lane.points.length() * i as f32 / 17.0);
                    WorldCommand::TransitAddStop { pos, dir: dir.xy() }
                })
                .collect()
        };
        ctx.g.apply_commands(&stops);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted.len(), stops.len());
        let ids: Vec<_> = ctx.g.read::<Transit>().stops.keys().collect();
        ctx.g
            .apply_commands([&WorldCommand::TransitCreateLine { stops: ids.clone() }]);
        assert_eq!(ctx.g.read::<CommandOutcomes>().accepted, [0]);

        let transit = ctx.g.read::<Transit>();
        let mut budget = PrepareBudget::for_preview(1_000_000);
        let legs = transit_legs(&transit, &mut budget).unwrap();
        assert_eq!(legs.len(), ids.len());
        let spent = 1_000_000 - *budget.road_work_remaining();
        assert!(spent >= ids.len(), "spent {spent} on {} stops", ids.len());
        let mut short = PrepareBudget::for_preview(spent - 1);
        assert_eq!(
            transit_legs(&transit, &mut short),
            Err(Rejection::RoadWorkLimit)
        );
    }

    #[test]
    fn rebuilding_a_junctions_turns_is_charged_at_least_what_it_generates() {
        let ctx = TestCtx::new();
        let center = vec3(300., 300., 0.);
        let hub = {
            let mut map = ctx.g.map_mut();
            for angle in 0..5 {
                let theta = angle as f32 * std::f32::consts::TAU / 5.0;
                let end = center + vec3(theta.cos(), theta.sin(), 0.) * 150.;
                let at = map.project(center, 0.0, crate::map::ProjectFilter::ALL);
                let end = map.project(end, 0.0, crate::map::ProjectFilter::ALL);
                map.make_connection(
                    at,
                    end,
                    None,
                    &crate::map::LanePatternBuilder::default().build(),
                )
                .unwrap();
            }
            map.project(center, 0.0, crate::map::ProjectFilter::INTER)
        };
        let map = ctx.g.map();
        let ProjectKind::Intersection(hub) = hub.kind else {
            panic!("no junction at the hub");
        };
        let junction = map.get(hub).unwrap();
        assert_eq!(junction.roads.len(), 5);
        let vehicle_lanes: usize = junction
            .roads
            .iter()
            .map(|&arm| {
                map.get(arm)
                    .unwrap()
                    .lanes_iter()
                    .filter(|&(_, kind)| kind.vehicles())
                    .count()
            })
            .sum();
        let generated: usize = junction.raw_turns().map(|turn| 1 + turn.points.len()).sum();
        let charged = turn_rebuild_work(vehicle_lanes, junction.roads.len());
        assert!(charged >= generated, "{charged} charged for {generated}");
        // A four-way crossing, the commonest junction a reversal touches, is
        // far below the preview's budget.
        assert!(turn_rebuild_work(8, 4) < 16_384);
    }

    /// Three streets end to end with a depot beside the first and the last,
    /// and the lanes of the middle street.
    fn street_of_three() -> (TestCtx, [crate::map::BuildingID; 2], [RoadID; 3]) {
        use crate::map::LanePatternBuilder;

        let mut ctx = TestCtx::new();
        let xs = [75., 175., 275., 375.];
        let roads: Vec<_> = {
            let mut map = ctx.g.map_mut();
            xs.windows(2)
                .enumerate()
                .map(|(i, w)| {
                    let a = map.project(vec3(w[0], 100., 0.), 0.0, crate::map::ProjectFilter::ALL);
                    let b = map.project(vec3(w[1], 100., 0.), 0.0, crate::map::ProjectFilter::ALL);
                    // Each block differs in speed, so none of them merge.
                    let pattern = LanePatternBuilder {
                        speed_limit: 10.0 + i as f32,
                        ..LanePatternBuilder::default()
                    }
                    .build();
                    map.make_connection(a, b, None, &pattern).unwrap().1
                })
                .collect()
        };
        let first = depot(&mut ctx, vec2(125., 130.), roads[0]);
        let last = depot(&mut ctx, vec2(325., 130.), roads[2]);
        (ctx, [first, last], [roads[0], roads[1], roads[2]])
    }

    #[test]
    fn depots_separated_by_the_removed_lanes_are_cut_unless_a_lane_replaces_them() {
        let (ctx, depots, [_, middle, _]) = street_of_three();
        let map = ctx.g.map();
        let removed = driving_lanes(&map, middle);
        let road = map.get(middle).unwrap();
        let (src, dst) = (road.src, road.dst);
        let core: BTreeSet<_> = removed
            .iter()
            .filter_map(|&lane| map.driving_component(lane))
            .collect();
        assert_eq!(core.len(), 1, "one two-way street is one component");
        let mut budget = PrepareBudget::for_preview(1_000_000);

        // The street has nothing to take the middle block's place.
        let gap = EditedGraph::new(&map, &removed, &[], &mut budget).unwrap();
        assert_eq!(
            component_stays_connected(&map, &gap, &removed, &core, &mut budget),
            Ok(false)
        );
        assert_eq!(
            verify_depots_connected(&map, &gap, &core, &depots, &mut budget),
            Err(Rejection::BusyConflict)
        );

        // With a lane each way across it the street is whole again.
        let bridged =
            EditedGraph::new(&map, &removed, &[(src, dst), (dst, src)], &mut budget).unwrap();
        assert_eq!(
            component_stays_connected(&map, &bridged, &removed, &core, &mut budget),
            Ok(true)
        );
        assert_eq!(
            verify_depots_connected(&map, &bridged, &core, &depots, &mut budget),
            Ok(())
        );

        // A lone depot has no other to reach.
        assert_eq!(
            verify_depots_connected(&map, &gap, &core, &depots[..1], &mut budget),
            Ok(())
        );
    }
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

#[cfg(test)]
mod tram_edit_tests {
    use super::*;
    use crate::map::MapProject;
    use crate::map_dynamic::Transit;
    use crate::world_command::WorldCommand;
    use geom::vec3;

    #[test]
    fn p8_tram_fix_conversion_uses_elevated_deck() {
        use crate::map::RoadSegmentKind;
        use crate::{SnapshotRevision, MAX_SNAPSHOT_BYTES};

        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 64).unwrap();
        let stock = LanePatternBuilder::new().parking(false).build();
        let road = {
            let mut map = sim.map_mut();
            let a = map.add_intersection(vec3(100.0, 100.0, 17.0));
            let b = map.add_intersection(vec3(350.0, 100.0, 17.0));
            let road = map.connect(a, b, &stock, RoadSegmentKind::Straight).unwrap();
            map.finalize_import(&[a, b], &[road]);
            assert!(map.roads()[road].elevated_span());
            road
        };
        let deck = sim.map().roads()[road].points().clone();
        let mut budget = PrepareBudget::for_preview(crate::map::MAX_WATER_BATCH_WORK);
        let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
        let edit = RoadUpgrade::TramEdit(LanePatternBuilder::tram(1).unwrap());
        prepare_upgrade(&sim, road, stamp, &edit, &mut budget)
            .unwrap()
            .commit(&mut sim, budget.road_work_remaining())
            .unwrap();
        let map = sim.map();
        assert!(map.roads()[road].elevated_span());
        assert!(map.roads()[road].points().iter().eq(deck.iter()));
        assert!(map.roads()[road].pattern(map.lanes()).has_tram());
        drop(map);
        let bytes = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        assert_eq!(Simulation::load_compressed_snapshot(&bytes, MAX_SNAPSHOT_BYTES).unwrap().hashes(), sim.hashes());

        let short_span = {
            let mut map = sim.map_mut();
            let a = map.add_intersection(vec3(100.0, 200.0, 17.0));
            let b = map.add_intersection(vec3(133.0, 200.0, 17.0));
            let road = map.connect(a, b, &stock, RoadSegmentKind::Straight).unwrap();
            map.finalize_import(&[a, b], &[road]);
            assert!(map.roads()[road].elevated_span());
            road
        };
        let before = sim.hashes();
        let stamp = road_edit_stamp(&sim, short_span, &mut budget).unwrap();
        assert!(matches!(prepare_upgrade(&sim, short_span, stamp, &edit, &mut budget),
            Err(Rejection::TramClearance)));
        assert_eq!(sim.hashes(), before);
    }

    #[test]
    fn p8_tram_map_conversion_preserves_other_transit_and_refuses_to_remove_a_tram_berth() {
        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 64).unwrap();
        let stock = LanePatternBuilder::new().parking(false).build();
        let track = LanePatternBuilder::tram(1).unwrap();
        for y in [100.0, 400.0] {
            sim.apply_commands([&WorldCommand::MapMakeConnection {
                from: MapProject::ground(vec3(100.0, y, 10.0)),
                to: MapProject::ground(vec3(350.0, y, 10.0)),
                inter: None,
                pat: stock.clone(),
            }]);
        }
        let (road, bus_road) = {
            let map = sim.map();
            let mut ids = map.roads().keys();
            (ids.next().unwrap(), ids.next().unwrap())
        };
        let add_stop = |sim: &mut Simulation, road: RoadID, fraction: f32| {
            let (pos, dir) = {
                let map = sim.map();
                let lane = map.roads()[road].lanes_iter()
                    .find_map(|(id, kind)| (kind == LaneKind::Driving).then_some(id)).unwrap();
                let path = &map.lanes()[lane].points;
                path.point_dir_along(path.length() * fraction)
            };
            sim.apply_commands([&WorldCommand::TransitAddStop { pos, dir: dir.xy() }]);
        };
        add_stop(&mut sim, bus_road, 0.3);
        add_stop(&mut sim, bus_road, 0.7);
        let stops: Vec<_> = sim.read::<Transit>().stops.keys().collect();
        assert_eq!(stops.len(), 2);
        sim.apply_commands([&WorldCommand::TransitCreateLine { stops }]);
        assert_eq!(sim.read::<Transit>().lines.len(), 1);
        let mut budget = PrepareBudget::for_preview(4_194_304);
        let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
        let change = RoadUpgrade::TramEdit(track);
        // Call map preparation directly while the authoritative tool is gated.
        let prepared = prepare_upgrade(&sim, road, stamp, &change, &mut budget).unwrap();
        assert!(prepared.preview.projected_topology.is_none());
        let before = sim.hashes();
        prepared.commit(&mut sim, budget.road_work_remaining()).unwrap();
        assert_eq!(sim.hashes()["transit"], before["transit"]);
        assert!(sim.map().roads()[road].pattern(sim.map().lanes()).has_tram());

        let (pos, dir) = {
            let map = sim.map();
            let lane = map.roads()[road]
                .lanes_iter()
                .find_map(|(id, kind)| (kind == LaneKind::Tram).then_some(id))
                .unwrap();
            let path = &map.lanes()[lane].points;
            path.point_dir_along(path.length() * 0.5)
        };
        crate::world_command::with_tram_commands_fixture(|| {
            sim.apply_commands([&WorldCommand::TransitAddTramStop { pos, dir }]);
        });
        assert_eq!(sim.read::<Transit>().stops.len(), 3);
        let before = sim.hashes();
        let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
        assert!(matches!(
            prepare_upgrade(&sim, road, stamp, &RoadUpgrade::TramEdit(stock), &mut budget),
            Err(Rejection::BusyConflict)
        ));
        assert_eq!(sim.hashes(), before);
    }
}

#[cfg(test)]
mod tram_claim_edit_tests {
    use super::*;
    use crate::map::{RoadSegmentKind, TurnKind};
    use crate::map_dynamic::transit::TramTransit;
    use crate::VehicleID;
    use geom::vec3;

    #[test]
    fn p8_tram_map_claim_bearing_conversion_has_no_effect() {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 65).unwrap();
        let track = LanePatternBuilder::tram(1).unwrap();
        let (road, turn) = {
            let mut map = sim.map_mut();
            let a = map.add_intersection(vec3(100.0, 100.0, 10.0));
            let b = map.add_intersection(vec3(250.0, 100.0, 10.0));
            let c = map.add_intersection(vec3(400.0, 100.0, 10.0));
            let first = map.connect(a, b, &track, RoadSegmentKind::Straight).unwrap();
            let second = map.connect(b, c, &track, RoadSegmentKind::Straight).unwrap();
            map.finalize_import(&[a, b, c], &[first, second]);
            let turn = map.intersections()[b].turns().find(|t| t.kind == TurnKind::Tram).unwrap().id;
            (first, turn)
        };
        sim.write::<TramTransit>().grants.reserve_fixture(
            &sim.map(), VehicleID::default(), turn, 0,
        );
        let before = sim.hashes();
        let mut budget = PrepareBudget::for_preview(4_194_304);
        let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
        let street = LanePatternBuilder::new().parking(false).build();
        assert!(matches!(
            prepare_upgrade(&sim, road, stamp, &RoadUpgrade::TramEdit(street), &mut budget),
            Err(Rejection::TramOccupied)
        ));
        assert_eq!(sim.hashes(), before);
    }

    /// TRAM-STREET-f: a conversion pattern can displace pricier curb than the track it adds —
    /// e.g. six parking bays refunded against one added tram lane, which charges four cost units
    /// (government.rs). On a long street the per-bay charge outweighs the 50 $ setup fee, so the
    /// refund outgrows the gross. The net cost then clamps to zero: there is nothing to charge,
    /// and that must not fail as a cost overflow.
    #[test]
    fn a_curb_refund_over_the_gross_clamps_the_net_cost_to_zero() {
        // A 1 km street: each lane unit costs 30 $ (0.03 $/m), the setup fee 50 $.
        let length = 1_000.0;
        let gross = Government::lane_edit_cost(length, 4).unwrap(); // one tram lane = 4 units
        let refund = Government::lane_edit_cost(length, 6)
            .unwrap()
            .inner()
            - Government::lane_edit_cost(length, 0).unwrap().inner(); // six parking bays
        assert_eq!(gross, Money::new_inner(170 * 10_000));
        assert_eq!(Money::new_inner(refund), Money::new_inner(180 * 10_000));
        assert_eq!(
            Government::net_curb_edit_cost(gross, Money::new_inner(refund)),
            Money::ZERO,
            "a refund larger than the gross must charge nothing, not overflow"
        );
        // The normal direction still nets out.
        let gross = Government::lane_edit_cost(length, 8).unwrap();
        assert_eq!(
            Government::net_curb_edit_cost(gross, Money::new_inner(refund)),
            Money::new_inner(110 * 10_000)
        );
    }
}
