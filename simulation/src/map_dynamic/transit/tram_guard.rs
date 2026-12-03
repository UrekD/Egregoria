use std::collections::BTreeSet;

use crate::map::{IntersectionID, LaneID, LaneKind, Map, TraverseKind};
use crate::map_dynamic::itinerary::ItineraryTarget;
use crate::transportation::VehicleKind;
use crate::world_command::{PrepareBudget, Rejection};
use crate::Simulation;

use super::{TramTransit, Transit};

/// The topology prepared for commit and the complete local edit frontier.
/// Retained lanes are listed even when IDs survived a move or a split.
pub(crate) struct TramProjection<'a> {
    pub projected: &'a Map,
    pub removed_lanes: &'a [LaneID],
    pub added_lanes: &'a [LaneID],
    pub retained: &'a [(LaneID, LaneID)],
    pub changed_junctions: &'a [IntersectionID],
    pub walking_changed: bool,
    pub deck_changed: bool,
}

pub(crate) fn guard_tram_effects(
    sim: &Simulation,
    map: &Map,
    projection: &TramProjection<'_>,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    let next = projection.projected;
    let mut touched = BTreeSet::new();
    let mut joints = BTreeSet::new();
    let mut old_track = BTreeSet::new();
    let mut lane_pairs = BTreeSet::new();
    for &id in projection.removed_lanes {
        spend(budget, 1)?;
        touched.insert(id);
        lane_pairs.insert((Some(id), None));
    }
    for &id in projection.added_lanes {
        spend(budget, 1)?;
        touched.insert(id);
        lane_pairs.insert((None, Some(id)));
    }
    for &(before, after) in projection.retained {
        spend(budget, 1)?;
        touched.extend([before, after]);
        lane_pairs.insert((Some(before), Some(after)));
    }
    for (before, after) in lane_pairs.iter().copied() {
        for lane in before
            .and_then(|id| map.get(id))
            .into_iter()
            .chain(after.and_then(|id| next.get(id)))
        {
            joints.extend([lane.src, lane.dst]);
        }
        if let Some(id) = before.filter(|&id| map.get(id).is_some_and(|lane| lane.kind.is_tram())) {
            old_track.insert(id);
        }
    }
    for &id in projection.changed_junctions {
        spend(budget, 1)?;
        joints.insert(id);
    }

    let mut tram_joints = BTreeSet::new();
    let mut walking_effect = projection.walking_changed;
    for id in joints {
        let Some(joint) = map.get(id) else { continue };
        let mut has_track = false;
        for &road in &joint.roads {
            spend(budget, 1)?;
            let Some(road) = map.get(road) else { continue };
            let mut arm_tracks = Vec::new();
            let mut moved_walk = false;
            for (lane, _) in road.lanes_iter() {
                spend(budget, 1)?;
                match map.get(lane).map(|lane| lane.kind) {
                    Some(LaneKind::Tram) => arm_tracks.push(lane),
                    Some(LaneKind::Walking) => {
                        moved_walk |= !same_lane(map, next, lane, lane, budget)?;
                    }
                    _ => {}
                }
            }
            if !arm_tracks.is_empty() {
                has_track = true;
                walking_effect |= moved_walk;
            }
            for lane in arm_tracks {
                // A changed sidewalk can move a berth's walking endpoint.
                if moved_walk
                    || touched.contains(&lane)
                    || !same_lane(map, next, lane, lane, budget)?
                {
                    old_track.insert(lane);
                }
            }
        }
        if has_track {
            tram_joints.insert(id);
        }
    }
    // New isolated track is checked by the track geometry validator.
    if old_track.is_empty() && tram_joints.is_empty() {
        return Ok(());
    }

    let overlay = sim.read::<TramTransit>();
    if claims_touch(&overlay, &tram_joints, budget)? {
        return Err(Rejection::TramOccupied);
    }
    let transit = sim.read::<Transit>();
    for (&id, run) in &transit.runs {
        spend(budget, 1)?;
        let Some(vehicle) = sim
            .world()
            .vehicles
            .get(id)
            .filter(|vehicle| matches!(vehicle.vehicle.kind, VehicleKind::Tram))
        else {
            continue;
        };
        if let Some(route) = vehicle.it.get_route() {
            for step in std::iter::once(&route.cur).chain(&route.reversed_route) {
                spend(budget, 1)?;
                let hit = match step.kind {
                    TraverseKind::Lane(lane) => old_track.contains(&lane),
                    TraverseKind::Turn(turn) => tram_joints.contains(&turn.parent),
                };
                if hit {
                    return Err(Rejection::TramOccupied);
                }
            }
        }
        if matches!(vehicle.it.target(), Some(ItineraryTarget::DirectedLane(lane, _)) if old_track.contains(&lane))
        {
            return Err(Rejection::TramOccupied);
        }
        if let Some(line) = transit.lines.get(run.line) {
            spend(budget, line.stops.len())?;
            if line.stops.iter().any(|stop| {
                transit
                    .stored_stop_lane(*stop)
                    .is_some_and(|(lane, _)| old_track.contains(&lane))
            }) {
                return Err(Rejection::BusyConflict);
            }
        }
    }
    for &lane in &old_track {
        spend(budget, 1)?;
        if transit
            .stops_by_lane
            .get(&lane)
            .is_some_and(|stops| !stops.is_empty())
        {
            return Err(Rejection::BusyConflict);
        }
        if !same_lane(map, next, lane, lane, budget)? {
            return Err(Rejection::TramClearance);
        }
    }
    for (before, after) in lane_pairs {
        let has_new_track =
            after.is_some_and(|id| next.get(id).is_some_and(|lane| lane.kind.is_tram()));
        if before != after
            && (has_new_track || before.is_some_and(|lane| old_track.contains(&lane)))
        {
            return Err(Rejection::TramClearance);
        }
    }
    if projection.deck_changed || walking_effect {
        return Err(Rejection::TramClearance);
    }
    for id in tram_joints {
        let (Some(before), Some(after)) = (map.get(id), next.get(id)) else {
            return Err(Rejection::TramClearance);
        };
        if before.light_policy != after.light_policy
            || before.turn_policy != after.turn_policy
            || map.junction_rules(id) != next.junction_rules(id)
        {
            return Err(Rejection::TramJunctionPolicy);
        }
        if before.pos != after.pos
            || before.roads != after.roads
            || before.radius != after.radius
            || before.turns().len() != after.turns().len()
        {
            return Err(Rejection::TramClearance);
        }
        for (old, new) in before.turns().zip(after.turns()) {
            spend(budget, 1 + old.points.len() + new.points.len())?;
            if old.id != new.id
                || old.kind != new.kind
                || !old.points.iter().eq(new.points.iter())
                || !same_conflicts(before, after, old.id, budget)?
            {
                return Err(Rejection::TramClearance);
            }
        }
    }
    Ok(())
}

fn spend(budget: &mut PrepareBudget, units: usize) -> Result<(), Rejection> {
    budget
        .spend_road_work(units)
        .map_err(|_| Rejection::TransitWorkLimit)
}

fn same_lane(
    before: &Map,
    after: &Map,
    old: LaneID,
    new: LaneID,
    budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    let (Some(a), Some(b)) = (before.get(old), after.get(new)) else {
        return Ok(false);
    };
    spend(budget, 1 + a.points.len() + b.points.len())?;
    Ok(a.kind == b.kind
        && a.parent == b.parent
        && a.src == b.src
        && a.dst == b.dst
        && a.speed_limit == b.speed_limit
        && a.dist_from_bottom == b.dist_from_bottom
        && a.points.iter().eq(b.points.iter()))
}

fn claims_touch(
    overlay: &TramTransit, junctions: &BTreeSet<IntersectionID>, budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    if junctions.is_empty() {
        return Ok(false);
    }
    for id in overlay.grants.occupied_junctions() {
        spend(budget, 1)?;
        if junctions.contains(&id) {
            return Ok(true);
        }
    }
    Ok(false)
}

fn same_conflicts(
    before: &crate::map::Intersection, after: &crate::map::Intersection,
    turn: crate::map::TurnID, budget: &mut PrepareBudget,
) -> Result<bool, Rejection> {
    let before = before.tram_conflicts(turn);
    let after = after.tram_conflicts(turn);
    spend(budget, before.len() + after.len())?;
    Ok(before == after)
}
