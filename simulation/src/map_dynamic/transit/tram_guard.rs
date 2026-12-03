use std::collections::BTreeSet;

use crate::map::{IntersectionID, LaneID, TraverseKind};
use crate::map_dynamic::itinerary::ItineraryTarget;
use crate::transportation::VehicleKind;
use crate::world_command::{PrepareBudget, Rejection};
use crate::Simulation;

use super::{TramTransit, Transit};

/// Checks the live references to a finalized, local topology edit.
pub(crate) fn guard_prepared_tram_edit(
    sim: &Simulation,
    effects: &crate::map::TramEditEffects,
    allow_track_changes: bool,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    guard_tram_references(sim, &effects.lanes, &effects.junctions, budget)?;
    if !allow_track_changes && (!effects.lanes.is_empty() || !effects.junctions.is_empty()) {
        return Err(Rejection::TramClearance);
    }
    Ok(())
}

pub(crate) fn guard_tram_references(
    sim: &Simulation,
    old_track: &BTreeSet<LaneID>,
    tram_joints: &BTreeSet<IntersectionID>,
    budget: &mut PrepareBudget,
) -> Result<(), Rejection> {
    if old_track.is_empty() && tram_joints.is_empty() {
        return Ok(());
    }
    let overlay = sim.read::<TramTransit>();
    if claims_touch(&overlay, tram_joints, budget)? {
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
    for &lane in old_track {
        spend(budget, 1)?;
        if transit
            .stops_by_lane
            .get(&lane)
            .is_some_and(|stops| !stops.is_empty())
        {
            return Err(Rejection::BusyConflict);
        }
    }
    Ok(())
}

fn spend(budget: &mut PrepareBudget, units: usize) -> Result<(), Rejection> {
    budget
        .spend_road_work(units)
        .map_err(|_| Rejection::TransitWorkLimit)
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
