//! P9B-G0 — truck-stop spike (agent-docs P9B-SERVICES §4, parallel with 0a1, no framework
//! dependency).
//!
//! Two ways to serve a door with a truck are measured against the §4 acceptance criteria:
//!
//! * **Candidate A, lane dwell**: the truck stands on the driving lane nearest the door.
//! * **Candidate B, curb stop**: the truck takes a span of consecutive curb bays reserved by
//!   `ParkingManagement::reserve_truck_curb`.
//!
//! Everything the stop needs from a future dispatch kernel is emulated here by `StopBook`, a
//! small serialisable state machine that drives real vehicles through the real simulation. The
//! simulation itself is untouched: the truck "dwells" because its itinerary has ended on the lane
//! (A) or because it is parked (B), exactly the states the stock systems already understand.
//! Frozen numbers (`PINNED_*`) are the first measured run of this file; the §14.1 ceiling rule
//! applies, so they are never edited in the same commit as the code they gate.

use super::TestCtx;
use crate::map::ParkingSpotID;
use crate::map::{LaneID, LaneKind, LanePatternBuilder, LightPolicy, Map, PathKind, ProjectFilter};
use crate::map_dynamic::{
    Itinerary, ParkingManagement, SpotReservation, TruckCurb, TruckCurbError, TRUCK_CURB_CLEARANCE,
    TRUCK_CURB_MARGIN,
};
use crate::souls::service_access::AccessBudget;
use crate::transportation::junction_admission::{JunctionAdmission, VEHICLE_BODY_RADIUS};
use crate::transportation::road::BODY_OVERLAP_TOLERANCE;
use crate::transportation::{
    spawn_driving_vehicle, unpark, TransportGrid, TransportationGroup, VehicleKind, VehicleState,
};
use crate::utils::par_command_buffer::SimDrop;
use crate::utils::scheduler::SeqSchedule;
use crate::{Simulation, VehicleID};
use common::saveload::{Bincode, Encoder};
use geom::{vec3, Transform, Vec3};
use prototypes::{game_secs_to_ticks, Tick};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// `max_stop_dwell_s`, validated ≤ 90 s of game time (§4 criterion 3).
const MAX_STOP_DWELL_S: u64 = 90;
const MAX_STOP_DWELL_TICKS: u64 = game_secs_to_ticks(MAX_STOP_DWELL_S);
/// Distance kept between the truck's body and either end of the dwell lane, beyond its length.
const CLEARANCE: f32 = 8.0;
/// The stock stuck watchdog: the sim declares gridlock after 20 real seconds (`Panicking`, road.rs)
/// and a returning truck gives up after 1,000 stopped ticks (`MAX_STOPPED_TICKS`); both are 1,000
/// ticks. A vehicle that has not moved for that long is stuck.
const WATCHDOG_TICKS: u64 = 1_000;
const SPAWN_SPEED: f32 = 7.0;
/// No vehicle within this many metres of a spawn point (the P7 soaks stage cars the same way).
const STAGING_CLEARANCE: f32 = 14.0;
const SAME_LANE: f32 = 2.5;
const PLATOON_SPACING: f32 = 14.0;
/// How close a truck must be to its anchor, once its itinerary has ended, to count as arrived.
const ARRIVED_WITHIN: f32 = 1.5;
/// How close to its exit a follower with an ended itinerary counts as arrived. A map edit can move
/// the end of a lane (a junction that loses a road grows or shrinks), and with it the ended route.
const ARRIVED_AT_EXIT: f32 = 15.0;

// ------------------------------------------------------------------------------------------
// Candidate A: the dwell anchor on a driving lane
// ------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
struct LaneAnchor {
    lane: LaneID,
    offset: f32,
}

impl LaneAnchor {
    /// Where the anchor is; a lane a map edit removed has no position (the stops that used it
    /// are released before anything relies on it), so callers get the origin.
    fn pos(self, map: &Map) -> Vec3 {
        map.get(self.lane)
            .map_or(Vec3::ZERO, |lane| lane.points.point_along(self.offset))
    }

    /// Claim key: the anchor in centimetres, so it is `Ord` and exact across a reload.
    fn key(self) -> (LaneID, i32) {
        (self.lane, (self.offset * 100.0).round() as i32)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Reject {
    NoDrivingLane,
    /// The lane cannot hold the truck with its margins (and, under the storage rule, the queue
    /// that forms behind it) at both ends.
    LaneTooShort {
        length: f32,
        needed: f32,
    },
}

/// The saturated discharge headway of the stock car-following (measured on the straight fixture,
/// one car per 45 ticks). Cars can join a queue no faster than this.
const SATURATED_HEADWAY_TICKS: u64 = 45;
/// Road a standing car uses: its length plus the stopped gap (`STOPPED_BLOCK_DISTANCE`).
const QUEUE_SLOT: f32 = 6.0;

/// What a dwell lane must provide beyond the truck's own margins.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Rule {
    /// Room behind the truck for the cars that can queue during one dwell at saturated arrival
    /// (`ceil(dwell / SATURATED_HEADWAY_TICKS)` slots).
    storage: bool,
    /// Extra metres kept from a lane touching a yield roundabout.
    ring_reach: f32,
}

impl Rule {
    /// §4 criterion 1 as first written: only the margin at each lane end.
    const PLAIN: Rule = Rule {
        storage: false,
        ring_reach: 0.0,
    };
    /// The rule candidate A is adopted with.
    const ADOPTED: Rule = Rule {
        storage: true,
        ring_reach: 0.0,
    };

    fn storage_for(self, dwell: u64) -> f32 {
        if self.storage {
            dwell.div_ceil(SATURATED_HEADWAY_TICKS) as f32 * QUEUE_SLOT
        } else {
            0.0
        }
    }
}

/// The dwell anchor for a door: the driving lane nearest to it, at the door's station clamped to
/// `[m + storage, length - m]` with `m = truck_length + CLEARANCE`. A lane that cannot give that
/// at both ends rejects the site (§4 criterion 1).
fn lane_dwell_anchor(
    map: &Map,
    door: Vec3,
    kind: VehicleKind,
    dwell: u64,
    rule: Rule,
) -> Result<LaneAnchor, Reject> {
    let id = map
        .nearest_lane(door, LaneKind::Driving, Some(40.0))
        .ok_or(Reject::NoDrivingLane)?;
    let lane = map.get(id).ok_or(Reject::NoDrivingLane)?;
    let length = lane.points.length();
    let at_ring = map.is_yield_roundabout(lane.src) || map.is_yield_roundabout(lane.dst);
    let m = kind.width() + CLEARANCE + if at_ring { rule.ring_reach } else { 0.0 };
    let (rear, front) = (m + rule.storage_for(dwell), m);
    if length < rear + front {
        return Err(Reject::LaneTooShort {
            length,
            needed: rear + front,
        });
    }
    let station = lane.points.length_at_proj(lane.points.project(door));
    Ok(LaneAnchor {
        lane: id,
        offset: station.clamp(rear, length - front),
    })
}

// ------------------------------------------------------------------------------------------
// The stop state machine (what the future kernel owns; persisted, so reload resumes it)
// ------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
enum Mode {
    /// Candidate A.
    Lane,
    /// Candidate B.
    Curb,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
enum Phase {
    /// Driving to the anchor (or, in curb mode, to the lane position before the curb span).
    Approach,
    /// Curb mode only: pulling into the span.
    Pulling,
    Dwell {
        until: u64,
    },
    Departing,
    /// The stop was abandoned (claim lost, lane removed): the truck is routed on.
    Released,
    Done,
}

/// What a competing arrival does when the stop is already claimed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
enum Contention {
    Wait,
    Skip,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
enum Release {
    AnchorRemoved,
    ClaimedByAnother,
}

#[derive(Debug, Serialize, Deserialize)]
struct Stop {
    truck: VehicleID,
    mode: Mode,
    /// A: the dwell anchor. B: the lane position abeam the curb span (the claim key).
    anchor: LaneAnchor,
    /// Where the truck drives to before it stops (A: the anchor; B: before the span).
    approach: LaneAnchor,
    /// Where the anchor was when the stop was dispatched (the lane may be edited away later).
    anchor_pos: Vec3,
    exit: LaneAnchor,
    dwell: u64,
    contention: Contention,
    phase: Phase,
    claimed: bool,
    arrived: Option<u64>,
    dwell_start: Option<u64>,
    dwell_end: Option<u64>,
    done: Option<u64>,
    skipped: bool,
    released_because: Option<Release>,
    /// Curb mode: ticks the truck has waited, parked, for a gap to pull out into.
    pull_out_wait: u64,
    /// Curb mode: whether it pulled out without a gap after waiting the longest it may.
    forced_pull_out: bool,
    /// Curb mode: the span until the truck pulls in, then its flank bays.
    curb: Option<TruckCurb>,
    flank: Vec<SpotReservation>,
    span: Vec<ParkingSpotID>,
}

#[derive(Default, Serialize, Deserialize)]
struct StopBook {
    claims: BTreeMap<(LaneID, i32), VehicleID>,
    stops: Vec<Stop>,
    /// Stops that claimed an anchor another truck held: must stay empty.
    claim_violations: Vec<(u64, VehicleID, VehicleID)>,
    curb_units_used: usize,
    curb_attempts: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DispatchError {
    /// The truck could not be put on the road yet (entry occupied): retry next tick.
    Staging,
    /// No curb span within reach after the allowed metered attempts: skip until the next pass.
    NoCurbAccess,
    WorkLimit,
}

/// Curb search allowance per attempt and attempts per pass (§4 criterion 6: bounded, metered).
/// A parked truck leaves only with no vehicle this close (metres), for at most this many ticks.
const PULL_OUT_GAP: f32 = 40.0;
const MAX_PULL_OUT_WAIT: u64 = 600;
const CURB_ATTEMPT_UNITS: usize = 256;
const CURB_ATTEMPTS: usize = 3;
const CURB_SEARCH_RADIUS: f32 = 100.0;

struct Dispatch {
    from: LaneAnchor,
    /// A: the dwell anchor. B: ignored (the span decides).
    anchor: LaneAnchor,
    door: Vec3,
    exit: LaneAnchor,
    dwell: u64,
    contention: Contention,
}

impl StopBook {
    fn dispatch(
        &mut self,
        sim: &mut Simulation,
        mode: Mode,
        order: &Dispatch,
    ) -> Result<usize, DispatchError> {
        let (anchor, approach, curb) = match mode {
            Mode::Lane => (order.anchor, order.anchor, None),
            Mode::Curb => {
                let curb = self.reserve_span(sim, order.door)?;
                let primary = curb.primary_bay();
                let (anchor, approach) = {
                    let map = sim.map();
                    let lane = map.parking_to_drive(primary).unwrap();
                    let abeam = map.parking_to_drive_pos(primary).unwrap();
                    let points = &map.get(lane).unwrap().points;
                    let before = LaneAnchor {
                        lane,
                        offset: points.length_at_proj(points.project(abeam)),
                    };
                    // `parking_to_drive_pos` is where parking cars start their spline: 4 m
                    // before the bay. The claim key is the bay's own station.
                    let station = points.length_at_proj(
                        points.project(map.parking.get(primary).unwrap().trans.pos),
                    );
                    (
                        LaneAnchor {
                            lane,
                            offset: station,
                        },
                        before,
                    )
                };
                (anchor, approach, Some(curb))
            }
        };
        let Some(truck) = try_spawn(sim, VehicleKind::Truck, order.from, approach) else {
            if let Some(curb) = curb {
                sim.write::<ParkingManagement>().free_truck_curb(curb);
            }
            return Err(DispatchError::Staging);
        };
        let span = curb
            .as_ref()
            .map(|curb| curb.bays().collect())
            .unwrap_or_default();
        self.stops.push(Stop {
            truck,
            mode,
            anchor,
            approach,
            anchor_pos: anchor.pos(&sim.map()),
            exit: order.exit,
            dwell: order.dwell,
            contention: order.contention,
            phase: Phase::Approach,
            claimed: false,
            arrived: None,
            dwell_start: None,
            dwell_end: None,
            done: None,
            skipped: false,
            released_because: None,
            pull_out_wait: 0,
            forced_pull_out: false,
            curb,
            flank: Vec::new(),
            span,
        });
        Ok(self.stops.len() - 1)
    }

    /// Up to `CURB_ATTEMPTS` metered attempts; the units they used are reported through
    /// `curb_units_used`.
    fn reserve_span(
        &mut self,
        sim: &mut Simulation,
        door: Vec3,
    ) -> Result<TruckCurb, DispatchError> {
        let mut last = TruckCurbError::NoCurbAccess;
        for _ in 0..CURB_ATTEMPTS {
            let mut budget = AccessBudget(CURB_ATTEMPT_UNITS);
            let result = {
                let map = sim.map();
                sim.write::<ParkingManagement>().reserve_truck_curb(
                    door,
                    &map,
                    CURB_SEARCH_RADIUS,
                    VehicleKind::Truck,
                    &mut budget,
                )
            };
            self.curb_units_used += CURB_ATTEMPT_UNITS - budget.0;
            self.curb_attempts += 1;
            match result {
                Ok(curb) => return Ok(curb),
                Err(error) => last = error,
            }
            // The curb does not change between attempts inside one tick, so a failure that
            // searched everything is final; only a work-limit failure is worth another pass.
            if last == TruckCurbError::NoCurbAccess {
                break;
            }
        }
        Err(match last {
            TruckCurbError::NoCurbAccess => DispatchError::NoCurbAccess,
            TruckCurbError::WorkLimit => DispatchError::WorkLimit,
        })
    }

    /// Advance every stop one tick. Called before the simulation tick.
    fn step(&mut self, sim: &mut Simulation, tick: u64) {
        for index in 0..self.stops.len() {
            if self.stops[index].phase == Phase::Done {
                continue;
            }
            self.step_one(sim, tick, index);
        }
    }

    fn release_claim(&mut self, index: usize) {
        let stop = &mut self.stops[index];
        if stop.claimed {
            stop.claimed = false;
            let key = stop.anchor.key();
            if self.claims.get(&key) == Some(&stop.truck) {
                self.claims.remove(&key);
            }
        }
    }

    fn finish(&mut self, sim: &mut Simulation, index: usize, tick: u64) {
        self.release_claim(index);
        self.free_curb(sim, index);
        let stop = &mut self.stops[index];
        stop.done = Some(tick);
        stop.phase = Phase::Done;
        if let Some(vehicle) = sim.world.vehicles.remove(stop.truck) {
            vehicle.sim_drop(stop.truck, sim);
        }
    }

    fn route_on(&mut self, sim: &mut Simulation, index: usize, phase: Phase) {
        let tick = sim.get_tick();
        let truck = self.stops[index].truck;
        let Some(vehicle) = sim.world.vehicles.get(truck) else {
            self.stops[index].phase = Phase::Done;
            return;
        };
        let from = vehicle.trans.pos;
        let it = {
            let map = sim.map();
            let to = self.stops[index].exit.pos(&map);
            Itinerary::route(Tick(tick), from, to, &map, PathKind::Vehicle)
        };
        match it {
            Some(it) => {
                sim.world.vehicles[truck].it = it;
                self.stops[index].phase = phase;
            }
            // Nowhere to go: the stop ends and the truck is removed rather than stranded.
            None => self.finish(sim, index, tick),
        }
    }

    fn step_one(&mut self, sim: &mut Simulation, tick: u64, index: usize) {
        let (truck, phase, mode) = {
            let stop = &self.stops[index];
            (stop.truck, stop.phase.clone(), stop.mode)
        };
        if sim.world.vehicles.get(truck).is_none() {
            self.release_claim(index);
            self.free_curb(sim, index);
            self.stops[index].phase = Phase::Done;
            return;
        }
        // Edit while stopped: the lane (or its curb) is gone. Release and route on.
        if !matches!(phase, Phase::Departing | Phase::Released)
            && !anchor_valid(sim, &self.stops[index])
        {
            // The stock precedent for a truck that cannot go on (`respawn_truck_at_depot`): it is
            // taken off the road and re-created at its depot, so a removed road never strands it
            // and its followers do not meet a truck re-planning across the gap.
            self.abandon_curb(sim, index);
            self.stops[index].released_because = Some(Release::AnchorRemoved);
            self.finish(sim, index, tick);
            return;
        }
        match phase {
            Phase::Approach => self.approach(sim, tick, index),
            Phase::Pulling => {
                if matches!(
                    sim.world.vehicles[truck].vehicle.state,
                    VehicleState::Parked(_)
                ) {
                    let stop = &mut self.stops[index];
                    stop.dwell_start = Some(tick);
                    stop.phase = Phase::Dwell {
                        until: tick + stop.dwell,
                    };
                }
            }
            Phase::Dwell { until } => {
                if tick >= until {
                    // A curb truck pulls out only into a gap (a parked truck blocks nobody, so
                    // waiting costs the street nothing), but not for ever.
                    if mode == Mode::Curb && !self.merge_clear(sim, index) {
                        let stop = &mut self.stops[index];
                        stop.pull_out_wait += 1;
                        if stop.pull_out_wait < MAX_PULL_OUT_WAIT {
                            return;
                        }
                        stop.forced_pull_out = true;
                    }
                    self.depart(sim, tick, index);
                }
            }
            Phase::Departing | Phase::Released => {
                let vehicle = &sim.world.vehicles[truck];
                let from_anchor = self.stops[index].anchor_pos.distance(vehicle.trans.pos);
                // The claim frees once the body has cleared the anchor.
                if from_anchor > VehicleKind::Truck.width() + 1.0 {
                    self.release_claim(index);
                }
                let finished = vehicle.it.get_point().is_none()
                    && matches!(vehicle.vehicle.state, VehicleState::Driving);
                if finished {
                    self.finish(sim, index, tick);
                }
            }
            Phase::Done => {}
        }
    }

    fn approach(&mut self, sim: &mut Simulation, tick: u64, index: usize) {
        let truck = self.stops[index].truck;
        let mode = self.stops[index].mode;
        let anchor = self.stops[index].anchor;
        let approach = self.stops[index].approach;
        let arrived = {
            let vehicle = &sim.world.vehicles[truck];
            let target = approach.pos(&sim.map());
            vehicle.it.get_point().is_none() && vehicle.trans.pos.is_close(target, ARRIVED_WITHIN)
        };
        let held = self.claims.get(&anchor.key()).copied();
        // A competing arrival that finds the stop claimed waits or skips.
        let contested = held.is_some_and(|owner| owner != truck);
        if contested && self.stops[index].contention == Contention::Skip {
            let near = sim.world.vehicles[truck].trans.pos.is_close(
                self.stops[index].anchor_pos,
                3.0 * VehicleKind::Truck.width(),
            );
            if near {
                self.stops[index].skipped = true;
                self.stops[index].released_because = Some(Release::ClaimedByAnother);
                self.abandon_curb(sim, index);
                self.route_on(sim, index, Phase::Released);
                return;
            }
        }
        if !arrived || contested {
            return; // Wait: held back by the leader, retried every tick.
        }
        self.stops[index].arrived = Some(tick);
        if let Some(other) = self
            .claims
            .insert(anchor.key(), truck)
            .filter(|&o| o != truck)
        {
            self.claim_violations.push((tick, truck, other));
        }
        self.stops[index].claimed = true;
        match mode {
            Mode::Lane => {
                let stop = &mut self.stops[index];
                stop.dwell_start = Some(tick);
                stop.phase = Phase::Dwell {
                    until: tick + stop.dwell,
                };
            }
            Mode::Curb => self.pull_in(sim, index),
        }
    }

    /// Whether no vehicle is within `PULL_OUT_GAP` of the parked truck's merge point.
    fn merge_clear(&self, sim: &Simulation, index: usize) -> bool {
        let stop = &self.stops[index];
        let at = sim.world.vehicles[stop.truck].trans.pos.xy();
        let grid = sim.read::<TransportGrid>();
        let busy = grid.query_around(at, PULL_OUT_GAP).any(|(id, other)| {
            grid.get(id).is_some_and(|(_, state)| {
                state.group == TransportationGroup::Vehicles && at.is_close(other, PULL_OUT_GAP)
            })
        });
        !busy
    }

    /// Curb mode: the truck takes the primary bay through the stock parking spline.
    fn pull_in(&mut self, sim: &mut Simulation, index: usize) {
        let stop = &mut self.stops[index];
        let (primary, flank) = stop
            .curb
            .take()
            .expect("a curb stop holds its span")
            .split();
        stop.flank = flank;
        let trans = primary
            .get(&sim.map().parking)
            .expect("the span exists")
            .trans;
        sim.world.vehicles[stop.truck].begin_parking(trans, primary);
        stop.phase = Phase::Pulling;
    }

    /// Frees whatever curb the stop still holds (not the primary bay once the truck is parked in
    /// it: `unpark` frees that one).
    fn free_curb(&mut self, sim: &mut Simulation, index: usize) {
        let stop = &mut self.stops[index];
        let mut parking = sim.write::<ParkingManagement>();
        if let Some(curb) = stop.curb.take() {
            parking.free_truck_curb(curb);
        }
        for spot in std::mem::take(&mut stop.flank) {
            parking.free(spot);
        }
        stop.span.clear();
    }

    /// Release for an abandoned curb stop: a truck parked in (or pulling into) a removed bay is
    /// put back on the road by `reanchor_parked`/`unpark`; the bays it held are freed.
    fn abandon_curb(&mut self, sim: &mut Simulation, index: usize) {
        let truck = self.stops[index].truck;
        if matches!(
            sim.world.vehicles[truck].vehicle.state,
            VehicleState::Parked(_)
        ) {
            unpark(sim, truck);
        }
        self.free_curb(sim, index);
    }

    fn depart(&mut self, sim: &mut Simulation, tick: u64, index: usize) {
        let truck = self.stops[index].truck;
        self.stops[index].dwell_end = Some(tick);
        if self.stops[index].mode == Mode::Curb {
            unpark(sim, truck);
            self.free_curb(sim, index);
        }
        self.route_on(sim, index, Phase::Departing);
    }
}

fn anchor_valid(sim: &Simulation, stop: &Stop) -> bool {
    let map = sim.map();
    let lane_ok = map
        .get(stop.anchor.lane)
        .is_some_and(|lane| stop.anchor.offset <= lane.points.length());
    match stop.mode {
        Mode::Lane => lane_ok,
        Mode::Curb => lane_ok && stop.span.iter().all(|&spot| map.parking.contains(spot)),
    }
}

// ------------------------------------------------------------------------------------------
// Traffic, measurement
// ------------------------------------------------------------------------------------------

/// A background stream of cars from one lane position to another, one every `period` ticks.
#[derive(Clone, Debug)]
struct Stream {
    from: LaneAnchor,
    to: LaneAnchor,
    period: u64,
    first: u64,
    last: u64,
    kind: VehicleKind,
    /// Whether the stream's route crosses the stop's anchor lane (these are the "followers").
    follows: bool,
    /// Cars released together at each arrival, `PLATOON_SPACING` metres apart on the entry lane.
    platoon: u32,
    /// Release the stream once, when the truck is this close to its anchor, instead of on a clock.
    trigger_lead: Option<f32>,
}

struct Live {
    stream: usize,
    to_pos: Vec3,
    spawned: u64,
    anchor_pos: Vec3,
    last_progress: u64,
}

#[derive(Default)]
struct Report {
    completed: Vec<u32>,
    spawned: Vec<u32>,
    longest_stop: u64,
    deepest_overlap: f32,
    overlaps: usize,
    /// Where and when the deepest overlap happened, and the two vehicles' kinds.
    overlap_at: Option<(u64, Vec3, VehicleKind, VehicleKind, bool)>,
    stuck: usize,
    panics: usize,
    dwell: Option<(u64, u64)>,
    queue_at_dwell_end: usize,
    discharge_ticks: Option<u64>,
    peak_standing: usize,
    /// Most vehicles standing at once on the fixture's spill lane.
    spilled: usize,
    truck_done: Option<u64>,
    claim_violations: usize,
    /// Dwell ticks in which the truck stood on a turn or held an admission wait clock.
    dwell_in_junction: usize,
    skipped: usize,
    dispatch_error: Option<DispatchError>,
    release_tick: Option<u64>,
    /// The least distance, in metres, from either end of its lane the truck stood at in a dwell.
    min_end_margin: Option<f32>,
    curb_units_used: usize,
    curb_attempts: usize,
}

fn try_spawn(
    sim: &mut Simulation,
    kind: VehicleKind,
    from: LaneAnchor,
    to: LaneAnchor,
) -> Option<VehicleID> {
    let (pos, dir) = sim
        .map()
        .get(from.lane)?
        .points
        .point_dir_along(from.offset);
    let it = Itinerary::route_between_lanes(
        Tick(sim.get_tick()),
        &sim.map(),
        (from.lane, from.offset),
        (to.lane, to.offset),
    )
    .expect("the fixture's streams are routable");
    // A car goes on the road only where nothing is within its braking reach (the P7 soaks' rule).
    let occupied = {
        let map = sim.map();
        let lane = map.get(from.lane)?;
        let grid = sim.read::<TransportGrid>();
        let occupied = grid
            .query_around(pos.xy(), STAGING_CLEARANCE)
            .any(|(id, other)| {
                grid.get(id).is_some_and(|(_, state)| {
                    state.group == TransportationGroup::Vehicles
                    && (pos.z - state.height).abs() <= 5.0
                    && pos.xy().is_close(other, STAGING_CLEARANCE)
                    // Only traffic in this lane, not the opposite carriageway beside it.
                    && lane.points.project_dist2(other.z(pos.z)) < SAME_LANE * SAME_LANE
                })
            });
        occupied
    };
    if occupied {
        return None;
    }
    let id = spawn_driving_vehicle(sim, kind, Transform::new_dir(pos, dir))?;
    sim.world.vehicles[id].it = it;
    sim.world.vehicles[id].speed.0 = SPAWN_SPEED;
    Some(id)
}

/// How deep the two closest vehicle bodies sink into each other; every standing or moving
/// vehicle with a collider counts, the dwelling truck included.
fn deepest_overlap(sim: &Simulation) -> Option<(f32, VehicleID, VehicleID)> {
    let bodies = sim
        .world()
        .vehicles
        .iter()
        .filter(|(_, car)| car.collider.is_some() && !car.vehicle.state.is_parked())
        .map(|(id, car)| {
            let half = (car.vehicle.kind.width() * 0.5 - VEHICLE_BODY_RADIUS).max(0.0);
            let body = car.trans.dir * half;
            let body = geom::Segment3::new(car.trans.pos - body, car.trans.pos + body);
            (id, car.trans.pos.z, body.flatten())
        })
        .collect::<Vec<_>>();
    let mut deepest = None::<(f32, VehicleID, VehicleID)>;
    for (i, (a, a_height, a_body)) in bodies.iter().enumerate() {
        for (b, b_height, b_body) in &bodies[i + 1..] {
            if (a_height - b_height).abs() > 5.0 {
                continue;
            }
            let sunk = 2.0 * VEHICLE_BODY_RADIUS - a_body.distance(b_body);
            if deepest.is_none_or(|(most, ..)| sunk > most) {
                deepest = Some((sunk, *a, *b));
            }
        }
    }
    deepest
}

fn along(map: &Map, anchor: LaneAnchor, pos: Vec3) -> f32 {
    let lane = map.get(anchor.lane).unwrap();
    lane.points.length_at_proj(lane.points.project(pos))
}

/// Whether the vehicle has already driven past the anchor on its own route.
fn passed_anchor(map: &Map, anchor: LaneAnchor, pos: Vec3, it: &Itinerary) -> bool {
    use crate::map::{Traversable, TraverseKind};
    let on_lane = |step: &Traversable| step.kind == TraverseKind::Lane(anchor.lane);
    let ahead = it.get_travers().is_some_and(on_lane)
        || it
            .get_route()
            .is_some_and(|route| route.reversed_route.iter().any(on_lane));
    if !ahead {
        return true;
    }
    it.get_travers().is_some_and(on_lane) && along(map, anchor, pos) > anchor.offset + 1.0
}

struct Fixture {
    ctx: TestCtx,
    name: &'static str,
    /// The door the stop serves.
    door: Vec3,
    anchor: LaneAnchor,
    /// Where the truck and the followers start.
    entry: LaneAnchor,
    /// Where the followers leave.
    exit: LaneAnchor,
    /// Where the truck leaves the flow after its stop (it turns off shortly after the stop).
    truck_exit: LaneAnchor,
    streams: Vec<Stream>,
    /// A lane upstream of the stop whose standing vehicles show the queue spilled back to it.
    spill_lane: Option<LaneID>,
}

struct Run {
    sim_ticks: u64,
    truck_at: Option<u64>,
    dwell: u64,
    mode: Mode,
    contention: Contention,
    /// A second truck, dispatched at the given tick (competing arrivals).
    second_at: Option<u64>,
    /// The tick the triggered streams are released at when there is no truck to trigger them (the
    /// baseline replays the truck run's release so both carry the same traffic).
    release_at: Option<u64>,
    /// The "fixture without the stop": the truck drives the same route and does not stop.
    pass_through: bool,
}

impl Run {
    fn baseline(ticks: u64) -> Self {
        Run {
            sim_ticks: ticks,
            truck_at: None,
            dwell: MAX_STOP_DWELL_TICKS,
            mode: Mode::Lane,
            contention: Contention::Wait,
            second_at: None,
            release_at: None,
            pass_through: false,
        }
    }

    fn with_truck(ticks: u64, at: u64, mode: Mode) -> Self {
        Run {
            truck_at: Some(at),
            mode,
            ..Self::baseline(ticks)
        }
    }
}

struct Harness {
    schedule: SeqSchedule,
    book: StopBook,
    live: BTreeMap<VehicleID, Live>,
    pending: Vec<(usize, f32)>,
    next_due: Vec<u64>,
    report: Report,
    dwell_cohort: Option<BTreeSet<VehicleID>>,
    truck_staged: bool,
    second_staged: bool,
    triggered: BTreeSet<usize>,
    standing_since: BTreeMap<VehicleID, (Vec3, u64)>,
    stuck: BTreeSet<VehicleID>,
    panicked: BTreeSet<VehicleID>,
}

impl Harness {
    fn new(fixture: &Fixture) -> Self {
        Harness {
            schedule: Simulation::schedule(),
            book: StopBook::default(),
            live: BTreeMap::new(),
            pending: Vec::new(),
            next_due: fixture.streams.iter().map(|s| s.first).collect(),
            report: Report {
                completed: vec![0; fixture.streams.len()],
                spawned: vec![0; fixture.streams.len()],
                ..Default::default()
            },
            dwell_cohort: None,
            truck_staged: false,
            second_staged: false,
            triggered: BTreeSet::new(),
            standing_since: BTreeMap::new(),
            stuck: BTreeSet::new(),
            panicked: BTreeSet::new(),
        }
    }
}

fn run_fixture(fixture: &mut Fixture, run: &Run) -> Report {
    run_full(fixture, run).0
}

fn run_full(fixture: &mut Fixture, run: &Run) -> (Report, Harness) {
    let mut h = Harness::new(fixture);
    for tick in 0..run.sim_ticks {
        tick_once(fixture, &mut h, run, tick);
    }
    (finish(&mut h), h)
}

/// Save the simulation and the stop book, drop them and load them again: the stop state machine
/// (what the future kernel persists) and the world it drives resume together.
fn reload(fixture: &mut Fixture, h: &mut Harness) {
    let world = Bincode::encode(&fixture.ctx.g).unwrap();
    let book = Bincode::encode(&h.book).unwrap();
    fixture.ctx.g = Bincode::decode(&world).unwrap();
    h.book = Bincode::decode(&book).unwrap();
    h.schedule = Simulation::schedule();
}

fn finish(h: &mut Harness) -> Report {
    let mut report = std::mem::take(&mut h.report);
    report.stuck = h.stuck.len();
    report.panics = h.panicked.len();
    report.claim_violations = h.book.claim_violations.len();
    report.skipped = h.book.stops.iter().filter(|stop| stop.skipped).count();
    report.curb_units_used = h.book.curb_units_used;
    report.curb_attempts = h.book.curb_attempts;
    report
}

fn tick_once(fixture: &mut Fixture, h: &mut Harness, run: &Run, tick: u64) {
    let sim = &mut fixture.ctx.g;
    // Streams released by the truck's approach.
    for (i, stream) in fixture.streams.iter().enumerate() {
        let Some(lead) = stream.trigger_lead else {
            continue;
        };
        if h.triggered.contains(&i) {
            continue;
        }
        let near = h.book.stops.first().is_some_and(|stop| {
            sim.world
                .vehicles
                .get(stop.truck)
                .is_some_and(|truck| truck.trans.pos.is_close(stop.anchor.pos(&sim.map()), lead))
        });
        if near || run.release_at == Some(tick) {
            h.triggered.insert(i);
            h.next_due[i] = tick;
            h.report.release_tick.get_or_insert(tick);
        }
    }
    // Stream arrivals join the staging queue; a car goes on the road only when nothing is there.
    for (i, stream) in fixture.streams.iter().enumerate() {
        if tick >= h.next_due[i] && h.next_due[i] <= stream.last {
            let room = sim
                .map()
                .get(stream.from.lane)
                .map_or(0.0, |l| l.points.length());
            for car in 0..stream.platoon {
                let offset = stream.from.offset + car as f32 * PLATOON_SPACING;
                if offset < room - 20.0 {
                    h.pending.push((i, offset));
                }
            }
            h.next_due[i] += stream.period;
        }
    }
    let mut keep = Vec::new();
    for (i, offset) in std::mem::take(&mut h.pending) {
        let stream = &fixture.streams[i];
        let from = LaneAnchor {
            offset,
            ..stream.from
        };
        match try_spawn(sim, stream.kind, from, stream.to) {
            Some(id) => {
                let (to_pos, anchor_pos) = {
                    let map = sim.map();
                    (stream.to.pos(&map), fixture.anchor.pos(&map))
                };
                let pos = sim.world.vehicles[id].trans.pos;
                h.live.insert(
                    id,
                    Live {
                        stream: i,
                        to_pos,
                        spawned: tick,
                        anchor_pos,
                        last_progress: tick,
                    },
                );
                h.standing_since.insert(id, (pos, tick));
                h.report.spawned[i] += 1;
            }
            None => keep.push((i, offset)),
        }
    }
    h.pending = keep;

    // A truck is staged at the first tick at or after its due tick where its entry is clear.
    for (due, staged) in [
        (run.truck_at, &mut h.truck_staged),
        (run.second_at, &mut h.second_staged),
    ] {
        if !*staged && due.is_some_and(|due| tick >= due) {
            let order = Dispatch {
                from: fixture.entry,
                anchor: if run.pass_through {
                    fixture.truck_exit
                } else {
                    fixture.anchor
                },
                door: fixture.door,
                exit: fixture.truck_exit,
                dwell: if run.pass_through { 0 } else { run.dwell },
                contention: run.contention,
            };
            let mode = if run.pass_through {
                Mode::Lane
            } else {
                run.mode
            };
            match h.book.dispatch(sim, mode, &order) {
                Ok(_) => *staged = true,
                Err(DispatchError::Staging) => {}
                Err(error) => {
                    h.report.dispatch_error = Some(error);
                    *staged = true;
                }
            }
        }
    }
    h.book.step(sim, tick);

    sim.tick(&mut h.schedule, []);

    observe(fixture, h, tick);
}

fn observe(fixture: &mut Fixture, h: &mut Harness, tick: u64) {
    let sim = &mut fixture.ctx.g;
    // Completions.
    let done: Vec<VehicleID> = h
        .live
        .iter()
        .filter(|(&id, live)| {
            sim.world.vehicles.get(id).is_some_and(|car| {
                car.it.get_point().is_none() && car.trans.pos.is_close(live.to_pos, ARRIVED_AT_EXIT)
            })
        })
        .map(|(&id, _)| id)
        .collect();
    for id in done {
        let live = h.live.remove(&id).unwrap();
        h.report.completed[live.stream] += 1;
        h.standing_since.remove(&id);
        if let Some(car) = sim.world.vehicles.remove(id) {
            car.sim_drop(id, sim);
        }
    }

    // Overlap.
    if let Some((sunk, a, b)) = deepest_overlap(sim) {
        if sunk > BODY_OVERLAP_TOLERANCE {
            h.report.overlaps += 1;
        }
        if sunk > h.report.deepest_overlap {
            h.report.deepest_overlap = sunk;
            let (va, vb) = (&sim.world.vehicles[a], &sim.world.vehicles[b]);
            let truck = h
                .book
                .stops
                .iter()
                .any(|stop| stop.truck == a || stop.truck == b);
            h.report.overlap_at =
                Some((tick, va.trans.pos, va.vehicle.kind, vb.vehicle.kind, truck));
        }
    }

    // The stock watchdog: no traffic vehicle stands still for five game minutes.
    let mut standing = 0;
    for &id in h.live.keys() {
        let car = &sim.world.vehicles[id];
        if car.speed.0.abs() < 0.2 {
            standing += 1;
        }
        let entry = h.standing_since.entry(id).or_insert((car.trans.pos, tick));
        if !car.trans.pos.is_close(entry.0, 0.5) {
            *entry = (car.trans.pos, tick);
        }
        let stopped = tick - entry.1;
        h.report.longest_stop = h.report.longest_stop.max(stopped);
        if stopped > WATCHDOG_TICKS {
            h.stuck.insert(id);
        }
        if matches!(car.vehicle.state, VehicleState::Panicking(_)) {
            h.panicked.insert(id);
        }
    }
    h.report.peak_standing = h.report.peak_standing.max(standing);
    if let Some(spill) = fixture.spill_lane {
        let on_spill = h
            .live
            .keys()
            .filter(|&&id| {
                let car = &sim.world.vehicles[id];
                car.speed.0.abs() < 0.2
                    && car
                        .it
                        .get_travers()
                        .is_some_and(|step| step.kind == crate::map::TraverseKind::Lane(spill))
            })
            .count();
        h.report.spilled = h.report.spilled.max(on_spill);
    }

    // The truck.
    for stop in &h.book.stops {
        if let Phase::Dwell { .. } = stop.phase {
            let Some(car) = sim.world.vehicles.get(stop.truck) else {
                continue;
            };
            let on_turn = car
                .it
                .get_travers()
                .is_some_and(|step| matches!(step.kind, crate::map::TraverseKind::Turn(_)));
            let waiting = sim
                .read::<JunctionAdmission>()
                .vehicle_wait(stop.truck, tick)
                > 0;
            if on_turn || waiting {
                h.report.dwell_in_junction += 1;
            }
            if stop.mode == Mode::Lane && sim.map().get(stop.anchor.lane).is_some() {
                let map = sim.map();
                let station = along(&map, stop.anchor, car.trans.pos);
                let margin = station.min(lane_len(&map, stop.anchor.lane) - station);
                h.report.min_end_margin =
                    Some(h.report.min_end_margin.map_or(margin, |m| m.min(margin)));
            }
        }
        if stop.done.is_some() && h.report.truck_done.is_none() {
            h.report.truck_done = stop.done;
        }
    }
    // Queue discharge after the longest dwell.
    let Some(stop) = h.book.stops.first() else {
        return;
    };
    if let (Some(start), Some(end)) = (stop.dwell_start, stop.dwell_end) {
        h.report.dwell = Some((start, end));
        if h.dwell_cohort.is_none() && tick == end {
            let map = sim.map();
            let cohort: BTreeSet<VehicleID> = h
                .live
                .iter()
                .filter(|(&id, live)| {
                    let car = &sim.world.vehicles[id];
                    fixture.streams[live.stream].follows
                        && car.it.get_travers().is_some_and(|step| {
                            step.kind == crate::map::TraverseKind::Lane(fixture.anchor.lane)
                        })
                        && car.speed.0.abs() < 0.2
                        && !passed_anchor(&map, fixture.anchor, car.trans.pos, &car.it)
                })
                .map(|(&id, _)| id)
                .collect();
            drop(map);
            h.report.queue_at_dwell_end = cohort.len();
            h.dwell_cohort = Some(cohort);
        }
        if let Some(cohort) = &h.dwell_cohort {
            if h.report.discharge_ticks.is_none() && tick >= end {
                let map = sim.map();
                let pending = cohort.iter().any(|id| {
                    h.live.contains_key(id) && {
                        let car = &sim.world.vehicles[*id];
                        !passed_anchor(&map, fixture.anchor, car.trans.pos, &car.it)
                    }
                });
                if !pending {
                    h.report.discharge_ticks = Some(tick - end);
                }
            }
        }
    }
}

// ------------------------------------------------------------------------------------------
// Map helpers
// ------------------------------------------------------------------------------------------

fn build(ctx: &TestCtx, points: &[Vec3], pattern: &crate::map::LanePattern) {
    let mut map = ctx.g.map_mut();
    for pair in points.windows(2) {
        let a = map.project(pair[0], 0.0, ProjectFilter::ALL);
        let b = map.project(pair[1], 0.0, ProjectFilter::ALL);
        map.make_connection(a, b, None, pattern);
    }
}

fn junction_at(map: &Map, position: Vec3) -> crate::map::IntersectionID {
    map.intersections()
        .values()
        .find(|inter| inter.pos.xy().is_close(position.xy(), 0.5))
        .unwrap_or_else(|| panic!("no intersection at {position:?}"))
        .id
}

fn lane_between(map: &Map, from: Vec3, to: Vec3) -> LaneID {
    let source = junction_at(map, from);
    let destination = junction_at(map, to);
    map.lanes()
        .values()
        .find(|lane| {
            lane.kind == LaneKind::Driving && lane.src == source && lane.dst == destination
        })
        .unwrap_or_else(|| panic!("no driving lane {from:?} -> {to:?}"))
        .id
}

fn lane_len(map: &Map, lane: LaneID) -> f32 {
    map.get(lane).unwrap().points.length()
}

/// A point `side` metres off a lane's centre line, on the side away from the road's other
/// driving lane (or to the right on a one-way road): a door that is closest to this lane.
fn door_beside(map: &Map, lane: LaneID, offset: f32, side: f32) -> Vec3 {
    let l = map.get(lane).unwrap();
    let (p, dir) = l.points.point_dir_along(offset);
    let road = map.get(l.parent).unwrap();
    let away = road
        .lanes_iter()
        .filter(|&(id, kind)| id != lane && kind == LaneKind::Driving)
        .map(|(id, _)| map.get(id).unwrap().points.project(p))
        .min_by(|a, b| a.distance2(p).partial_cmp(&b.distance2(p)).unwrap())
        .map(|other| (p - other).normalize())
        .unwrap_or_else(|| dir.cross(Vec3::Z).normalize());
    p + away * side
}

// ------------------------------------------------------------------------------------------
// Fixtures
// ------------------------------------------------------------------------------------------

const TOTAL: u64 = 10_000;

fn main_stream(entry: LaneAnchor, exit: LaneAnchor, period: u64) -> Stream {
    Stream {
        from: entry,
        to: exit,
        period,
        first: 20,
        last: TOTAL,
        kind: VehicleKind::Car,
        follows: true,
        platoon: 1,
        trigger_lead: None,
    }
}

/// A straight two-way road with followers behind the stop. With `lanes > 1` the stop is on the
/// outer lane and a second stream drives the inner lane past it.
fn straight(lanes: u32) -> Fixture {
    let ctx = TestCtx::new();
    let (a, b) = (vec3(70.0, 200.0, 0.0), vec3(370.0, 200.0, 0.0));
    build(
        &ctx,
        &[a, b],
        &LanePatternBuilder::new().n_lanes(lanes).build(),
    );
    let (anchor, entry, exit, door, back, inner) = {
        let map = ctx.g.map();
        let (ja, jb) = (junction_at(&map, a), junction_at(&map, b));
        let forward: Vec<LaneID> = map
            .lanes()
            .values()
            .filter(|l| l.kind == LaneKind::Driving && l.src == ja && l.dst == jb)
            .map(|l| l.id)
            .collect();
        let back = lane_between(&map, b, a);
        let middle = map.get(back).unwrap().points.point_along(100.0);
        let far = |lane: &&LaneID| {
            ordered_float::OrderedFloat(map.get(**lane).unwrap().points.project_dist(middle))
        };
        let outer = *forward.iter().max_by_key(far).unwrap();
        let inner = forward.iter().copied().find(|&lane| lane != outer);
        let len = lane_len(&map, outer);
        let door = door_beside(&map, outer, len * 0.55, 9.0);
        let anchor = lane_dwell_anchor(
            &map,
            door,
            VehicleKind::Truck,
            MAX_STOP_DWELL_TICKS,
            Rule::ADOPTED,
        )
        .unwrap();
        assert_eq!(anchor.lane, outer);
        (
            anchor,
            LaneAnchor {
                lane: outer,
                offset: 6.0,
            },
            LaneAnchor {
                lane: outer,
                offset: len - 8.0,
            },
            door,
            back,
            inner,
        )
    };
    let carriageway = |lane: LaneID, first: u64, period: u64| {
        let map = ctx.g.map();
        Stream {
            from: LaneAnchor { lane, offset: 6.0 },
            to: LaneAnchor {
                lane,
                offset: lane_len(&map, lane) - 8.0,
            },
            period,
            first,
            last: TOTAL,
            kind: VehicleKind::Car,
            follows: false,
            platoon: 1,
            trigger_lead: None,
        }
    };
    let mut streams = vec![main_stream(entry, exit, 150), carriageway(back, 40, 120)];
    if let Some(inner) = inner {
        streams.push(carriageway(inner, 60, 130));
    }
    let truck_exit = LaneAnchor {
        lane: anchor.lane,
        offset: anchor.offset + 40.0,
    };
    Fixture {
        ctx,
        name: "straight",
        door,
        anchor,
        entry,
        exit,
        truck_exit,
        spill_lane: None,
        streams,
    }
}

/// A one-way approach feeding a T junction, with cross traffic joining beside the stop.
fn one_way() -> Fixture {
    let ctx = TestCtx::new();
    let (a, b, c, d) = (
        vec3(70.0, 260.0, 0.0),
        vec3(250.0, 260.0, 0.0),
        vec3(430.0, 260.0, 0.0),
        vec3(250.0, 100.0, 0.0),
    );
    build(
        &ctx,
        &[a, b],
        &LanePatternBuilder::local_one_way(true).build(),
    );
    build(&ctx, &[b, c], &LanePatternBuilder::new().build());
    build(&ctx, &[d, b], &LanePatternBuilder::new().build());
    let (anchor, entry, exit, door, cross) = {
        let map = ctx.g.map();
        let lane = lane_between(&map, a, b);
        let len = lane_len(&map, lane);
        let door = door_beside(&map, lane, len * 0.5, 9.0);
        let anchor = lane_dwell_anchor(
            &map,
            door,
            VehicleKind::Truck,
            MAX_STOP_DWELL_TICKS,
            Rule::ADOPTED,
        )
        .unwrap();
        assert_eq!(anchor.lane, lane);
        let out = lane_between(&map, b, c);
        let side = lane_between(&map, d, b);
        (
            anchor,
            LaneAnchor { lane, offset: 6.0 },
            LaneAnchor {
                lane: out,
                offset: lane_len(&map, out) - 8.0,
            },
            door,
            LaneAnchor {
                lane: side,
                offset: 6.0,
            },
        )
    };
    let cross_exit = exit;
    let truck_exit = LaneAnchor {
        lane: anchor.lane,
        offset: (anchor.offset + 40.0)
            .min(ctx.g.map().get(anchor.lane).unwrap().points.length() - 2.0),
    };
    Fixture {
        ctx,
        name: "one_way",
        door,
        anchor,
        entry,
        exit,
        truck_exit,
        spill_lane: None,
        streams: vec![
            main_stream(entry, exit, 160),
            Stream {
                from: cross,
                to: cross_exit,
                period: 230,
                first: 50,
                last: TOTAL,
                kind: VehicleKind::Car,
                follows: false,
                platoon: 1,
                trigger_lead: None,
            },
        ],
    }
}

/// Two junctions joined by the shortest lane that still accepts a truck stop; followers queue back
/// towards the first junction while cross traffic crosses both.
fn junction_mouth(link: f32, lights: bool, rule: Rule) -> Fixture {
    let ctx = TestCtx::new();
    let y = 300.0;
    let (w, j1, j2, e) = (
        vec3(60.0, y, 0.0),
        vec3(200.0, y, 0.0),
        vec3(200.0 + link, y, 0.0),
        vec3(470.0, y, 0.0),
    );
    let pattern = LanePatternBuilder::new().build();
    build(&ctx, &[w, j1, j2, e], &pattern);
    let cross = |x: f32| [vec3(x, 140.0, 0.0), vec3(x, y, 0.0), vec3(x, 460.0, 0.0)];
    build(&ctx, &cross(j1.x), &pattern);
    build(&ctx, &cross(j2.x), &pattern);
    if !lights {
        // Signals make the baseline a function of their cycle; the stop is measured against a
        // junction that admits by the stock rules alone.
        for at in [j1, j2] {
            let id = junction_at(&ctx.g.map(), at);
            ctx.g
                .map_mut()
                .update_intersection(id, |inter| inter.light_policy = LightPolicy::NoLights);
        }
    }
    let (anchor, entry, exit, door, flows) = {
        let map = ctx.g.map();
        let into = lane_between(&map, w, j1);
        let mid = lane_between(&map, j1, j2);
        let out = lane_between(&map, j2, e);
        let len = lane_len(&map, mid);
        let door = door_beside(&map, mid, len * 0.5, 9.0);
        let anchor = lane_dwell_anchor(&map, door, VehicleKind::Truck, MAX_STOP_DWELL_TICKS, rule)
            .unwrap_or_else(|reject| panic!("link {link}: lane {len:.1} m: {reject:?}"));
        assert_eq!(anchor.lane, mid);
        let flows: Vec<(LaneAnchor, LaneAnchor)> = [j1.x, j2.x]
            .into_iter()
            .map(|x| {
                let from = lane_between(&map, vec3(x, 140.0, 0.0), vec3(x, y, 0.0));
                let to = lane_between(&map, vec3(x, y, 0.0), vec3(x, 460.0, 0.0));
                (
                    LaneAnchor {
                        lane: from,
                        offset: 6.0,
                    },
                    LaneAnchor {
                        lane: to,
                        offset: lane_len(&map, to) - 8.0,
                    },
                )
            })
            .collect();
        (
            anchor,
            LaneAnchor {
                lane: into,
                offset: 6.0,
            },
            LaneAnchor {
                lane: out,
                offset: lane_len(&map, out) - 8.0,
            },
            door,
            flows,
        )
    };
    let mut streams = vec![main_stream(entry, exit, 200)];
    for (i, (from, to)) in flows.into_iter().enumerate() {
        streams.push(Stream {
            from,
            to,
            period: 260 + 40 * i as u64,
            first: 30 + 15 * i as u64,
            last: TOTAL,
            kind: VehicleKind::Car,
            follows: false,
            platoon: 1,
            trigger_lead: None,
        });
    }
    let truck_exit = LaneAnchor {
        lane: exit.lane,
        offset: 30.0,
    };
    Fixture {
        ctx,
        name: "junction_mouth",
        door,
        anchor,
        entry,
        exit,
        truck_exit,
        streams,
        spill_lane: Some(entry.lane),
    }
}

/// Adds a platoon of `count` followers released when the truck is about to arrive at its stop, so
/// that they reach it while it dwells (the truck drives at about 7 m/s, the cars at about 9 m/s).
fn with_platoon(mut fixture: Fixture, count: u32) -> Fixture {
    let distance = {
        let map = fixture.ctx.g.map();
        fixture.entry.pos(&map).distance(fixture.anchor.pos(&map))
    };
    fixture.streams.push(Stream {
        from: fixture.entry,
        to: fixture.exit,
        period: u64::MAX / 4,
        first: u64::MAX / 4,
        last: u64::MAX / 4,
        kind: VehicleKind::Car,
        follows: true,
        platoon: count,
        trigger_lead: Some(0.8 * distance + 4.0),
    });
    fixture
}

/// A main road with a bypass: removing the stop's road leaves the followers (and the truck) a way
/// round.
fn edit_bypass() -> Fixture {
    let ctx = TestCtx::new();
    let y = 200.0;
    let (a, b, c, d, e) = (
        vec3(70.0, y, 0.0),
        vec3(200.0, y, 0.0),
        vec3(340.0, y, 0.0),
        vec3(470.0, y, 0.0),
        vec3(270.0, y + 90.0, 0.0),
    );
    let pattern = LanePatternBuilder::new().build();
    build(&ctx, &[a, b, c, d], &pattern);
    build(&ctx, &[b, e, c], &pattern);
    let (anchor, entry, exit, door) = {
        let map = ctx.g.map();
        let into = lane_between(&map, a, b);
        let mid = lane_between(&map, b, c);
        let out = lane_between(&map, c, d);
        let len = lane_len(&map, mid);
        let door = door_beside(&map, mid, len * 0.5, 9.0);
        let anchor = lane_dwell_anchor(
            &map,
            door,
            VehicleKind::Truck,
            MAX_STOP_DWELL_TICKS,
            Rule::ADOPTED,
        )
        .unwrap();
        assert_eq!(anchor.lane, mid);
        (
            anchor,
            LaneAnchor {
                lane: into,
                offset: 6.0,
            },
            LaneAnchor {
                lane: out,
                offset: lane_len(&map, out) - 8.0,
            },
            door,
        )
    };
    let truck_exit = exit;
    Fixture {
        ctx,
        name: "edit_bypass",
        door,
        anchor,
        entry,
        exit,
        truck_exit,
        spill_lane: None,
        streams: vec![main_stream(entry, exit, 200)],
    }
}

/// A four-arm yield roundabout whose arm 2 carries the stop on its exit lane, `door_at` metres
/// from the ring. Followers come in on arm 0 and leave on arm 2; the other arms carry cross traffic
/// through the ring.
fn roundabout_exit(door_at: f32, rule: Rule) -> Fixture {
    use crate::map::{MapProject, RoundaboutPolicy};
    use geom::Radians;

    let ctx = TestCtx::new();
    let center = vec3(260.0, 260.0, 0.0);
    let ends: Vec<Vec3> = (0..4)
        .map(|arm| {
            let dir = Radians::from_deg(90.0 * arm as f32).vec2();
            (center.xy() + dir * 155.0).z(0.0)
        })
        .collect();
    {
        let mut map = ctx.g.map_mut();
        for &end in &ends {
            let start = map.project(center, 0.0, ProjectFilter::INTER);
            map.make_connection(
                start,
                MapProject::ground(end),
                None,
                &LanePatternBuilder::new().n_lanes(1).parking(true).build(),
            )
            .unwrap();
        }
        let junction = junction_at(&map, center);
        map.update_intersection(junction, |inter| {
            inter.turn_policy.roundabout = Some(RoundaboutPolicy { radius: 20.0 })
        });
    }
    let (anchor, truck_exit, door, into, out) = {
        let map = ctx.g.map();
        let into: Vec<LaneID> = ends
            .iter()
            .map(|&end| lane_between(&map, end, center))
            .collect();
        let out: Vec<LaneID> = ends
            .iter()
            .map(|&end| lane_between(&map, center, end))
            .collect();
        let door = door_beside(&map, out[2], door_at, 9.0);
        let anchor = lane_dwell_anchor(&map, door, VehicleKind::Truck, MAX_STOP_DWELL_TICKS, rule)
            .unwrap_or_else(|reject| panic!("{reject:?}"));
        assert_eq!(anchor.lane, out[2]);
        let truck_exit = LaneAnchor {
            lane: out[2],
            offset: (anchor.offset + 40.0).min(lane_len(&map, out[2]) - 2.0),
        };
        (anchor, truck_exit, door, into, out)
    };
    let map = ctx.g.map();
    let at = |lane: LaneID, offset: f32| LaneAnchor { lane, offset };
    let end = |lane: LaneID| at(lane, lane_len(&map, lane) - 8.0);
    let entry = at(into[0], 6.0);
    let exit = end(out[2]);
    let flows = [(1, 3), (3, 1), (2, 0)];
    let mut streams = vec![main_stream(entry, exit, 150)];
    for (i, (from, to)) in flows.into_iter().enumerate() {
        streams.push(Stream {
            from: at(into[from], 6.0),
            to: end(out[to]),
            period: 170 + 30 * i as u64,
            first: 30 + 20 * i as u64,
            last: TOTAL,
            kind: VehicleKind::Car,
            follows: false,
            platoon: 1,
            trigger_lead: None,
        });
    }
    drop(map);
    Fixture {
        ctx,
        name: "roundabout_exit",
        door,
        anchor,
        entry,
        exit,
        truck_exit,
        streams,
        spill_lane: None,
    }
}

// ------------------------------------------------------------------------------------------
// Measurement helpers
// ------------------------------------------------------------------------------------------

/// The tick at which the truck is sent: late enough for the road to be carrying traffic.
const TRUCK_AT: u64 = 800;
/// Followers in the platoon that builds the queue behind the stop.
const PLATOON: u32 = 5;

struct Outcome {
    base: Report,
    with: Report,
    dwell: u64,
}

impl Outcome {
    fn followers(report: &Report, fixture: &Fixture) -> u32 {
        fixture
            .streams
            .iter()
            .zip(&report.completed)
            .filter(|(stream, _)| stream.follows)
            .map(|(_, &n)| n)
            .sum()
    }
}

fn measure(make: impl Fn() -> Fixture, mode: Mode) -> (Outcome, Fixture) {
    let mut fixture = make();
    let with = run_fixture(&mut fixture, &Run::with_truck(TOTAL, TRUCK_AT, mode));
    let mut baseline = Run::with_truck(TOTAL, TRUCK_AT, Mode::Lane);
    baseline.pass_through = true;
    baseline.release_at = with.release_tick;
    let mut fixture_base = make();
    let base = run_fixture(&mut fixture_base, &baseline);
    (
        Outcome {
            base,
            with,
            dwell: MAX_STOP_DWELL_TICKS,
        },
        fixture,
    )
}

fn print_outcome(label: &str, outcome: &Outcome, fixture: &Fixture) {
    let (base, with) = (&outcome.base, &outcome.with);
    let followers = (
        Outcome::followers(base, fixture),
        Outcome::followers(with, fixture),
    );
    let total = (
        base.completed.iter().sum::<u32>(),
        with.completed.iter().sum::<u32>(),
    );
    eprintln!(
        "MEASURE {label}: followers {}/{} total {}/{} queue {} spilled {}/{} discharge {:?} (k={:.2}) longest_stop {}/{} overlap {:.2}/{:.2} {:?} stuck {} panics {} in_junction {} margin {:?} dwell {:?} done {:?} violations {} skipped {} dispatch {:?}",
        followers.1, followers.0, total.1, total.0, with.queue_at_dwell_end, with.spilled, base.spilled,
        with.discharge_ticks,
        with.discharge_ticks.map_or(f64::NAN, |d| d as f64 / outcome.dwell as f64),
        with.longest_stop, base.longest_stop, with.deepest_overlap, base.deepest_overlap, with.overlap_at, with.stuck, with.panics,
        with.dwell_in_junction, with.min_end_margin, with.dwell, with.truck_done,
        with.claim_violations, with.skipped, with.dispatch_error,
    );
}

/// The throughput gate of §4 criterion 4: with the stop at least this fraction of the same fixture
/// without it.
const THROUGHPUT_FLOOR: f64 = 0.85;

fn ratio(with: u32, base: u32) -> f64 {
    with as f64 / base.max(1) as f64
}

/// The checks every fixture must pass whatever the candidate: criteria 2, 3 (completion), 4.
fn assert_fixture_clean(label: &str, outcome: &Outcome, fixture: &Fixture) {
    let (base, with) = (&outcome.base, &outcome.with);
    assert!(
        with.deepest_overlap <= BODY_OVERLAP_TOLERANCE,
        "{label}: two bodies sank {:.2} m into each other",
        with.deepest_overlap
    );
    assert_eq!(
        (base.stuck, base.panics),
        (0, 0),
        "{label}: the baseline is not clean"
    );
    assert_eq!(
        with.stuck, 0,
        "{label}: a vehicle exceeded the stuck watchdog"
    );
    assert_eq!(with.panics, 0, "{label}: the sim declared gridlock");
    assert_eq!(
        with.claim_violations, 0,
        "{label}: two trucks held one stop"
    );
    assert!(
        with.dispatch_error.is_none(),
        "{label}: {:?}",
        with.dispatch_error
    );
    let (start, end) = with
        .dwell
        .unwrap_or_else(|| panic!("{label}: the truck never dwelt"));
    assert!(
        end - start >= outcome.dwell,
        "{label}: the dwell was cut short"
    );
    assert!(
        with.truck_done.is_some(),
        "{label}: the truck never finished its stop"
    );
    let followers = ratio(
        Outcome::followers(with, fixture),
        Outcome::followers(base, fixture),
    );
    let total = ratio(with.completed.iter().sum(), base.completed.iter().sum());
    assert!(
        followers >= THROUGHPUT_FLOOR && total >= THROUGHPUT_FLOOR,
        "{label}: throughput with the stop fell to {followers:.2} (followers) / {total:.2} (all)"
    );
    for (i, stream) in fixture.streams.iter().enumerate() {
        if !stream.follows {
            assert!(
                ratio(with.completed[i], base.completed[i]) >= THROUGHPUT_FLOOR,
                "{label}: cross traffic {i} fell to {}/{}",
                with.completed[i],
                base.completed[i]
            );
        }
    }
}

// ------------------------------------------------------------------------------------------
// §4 criteria 1–5, candidate A (lane dwell)
// ------------------------------------------------------------------------------------------

fn adopted_fixtures() -> Vec<(&'static str, Box<dyn Fn() -> Fixture>)> {
    vec![
        ("straight", Box::new(|| with_platoon(straight(1), PLATOON))),
        ("two_lanes", Box::new(|| with_platoon(straight(2), PLATOON))),
        ("one_way", Box::new(|| with_platoon(one_way(), PLATOON))),
        (
            "junction_mouth",
            Box::new(|| with_platoon(junction_mouth(JUNCTION_LINK, false, Rule::ADOPTED), PLATOON)),
        ),
        (
            "junction_mouth_signals",
            Box::new(|| with_platoon(junction_mouth(JUNCTION_LINK, true, Rule::ADOPTED), PLATOON)),
        ),
        (
            "roundabout_exit",
            Box::new(|| with_platoon(roundabout_exit(8.0, Rule::ADOPTED), PLATOON)),
        ),
    ]
}

/// The link between the two junctions, chosen so its lane is the shortest the adopted rule accepts
/// (the lane is 30.4 m shorter than the link: the junctions take 15.2 m at each end).
const JUNCTION_LINK: f32 = 86.0;

/// Two junctions `link` metres apart on a straight road, and the lane between them.
fn link_lane(link: f32) -> (TestCtx, LaneID, Vec3) {
    let ctx = TestCtx::new();
    let pattern = LanePatternBuilder::new().build();
    let y = 300.0;
    let points = [60.0, 200.0, 200.0 + link, 470.0].map(|x| vec3(x, y, 0.0));
    build(&ctx, &points, &pattern);
    for x in [points[1].x, points[2].x] {
        build(
            &ctx,
            &[vec3(x, 140.0, 0.0), vec3(x, y, 0.0), vec3(x, 460.0, 0.0)],
            &pattern,
        );
    }
    let (lane, door) = {
        let map = ctx.g.map();
        let lane = lane_between(&map, points[1], points[2]);
        let door = door_beside(&map, lane, lane_len(&map, lane) * 0.5, 9.0);
        (lane, door)
    };
    (ctx, lane, door)
}

#[test]
fn a_criterion_1_the_anchor_keeps_clear_of_both_lane_ends_and_short_lanes_are_rejected() {
    let m = VehicleKind::Truck.width() + CLEARANCE;
    let storage = Rule::ADOPTED.storage_for(MAX_STOP_DWELL_TICKS);
    assert_eq!(storage, 24.0, "ceil(150 / 45) = 4 cars of 6 m");
    for (link, plain_ok, adopted_ok) in [
        (56.0, false, false),
        (62.0, true, false),
        (JUNCTION_LINK, true, true),
        (140.0, true, true),
    ] {
        let (ctx, lane, door) = link_lane(link);
        let map = ctx.g.map();
        let len = lane_len(&map, lane);
        for (rule, ok) in [(Rule::PLAIN, plain_ok), (Rule::ADOPTED, adopted_ok)] {
            let found =
                lane_dwell_anchor(&map, door, VehicleKind::Truck, MAX_STOP_DWELL_TICKS, rule);
            assert_eq!(
                found.is_ok(),
                ok,
                "link {link} (lane {len:.1} m), {rule:?}: {found:?}"
            );
            match found {
                Ok(anchor) => {
                    assert_eq!(anchor.lane, lane);
                    assert!(anchor.offset >= m + rule.storage_for(MAX_STOP_DWELL_TICKS) - 1e-3);
                    assert!(anchor.offset <= len - m + 1e-3);
                }
                Err(reject) => assert!(matches!(reject, Reject::LaneTooShort { .. }), "{reject:?}"),
            }
        }
    }
}

/// §4 criteria 1–4 for one fixture under the adopted rule.
fn lane_fixture(label: &str, make: &dyn Fn() -> Fixture) -> (Outcome, Fixture) {
    let (outcome, fixture) = measure(make, Mode::Lane);
    print_outcome(label, &outcome, &fixture);
    assert_fixture_clean(label, &outcome, &fixture);
    assert_eq!(
        outcome.with.dwell_in_junction, 0,
        "{label}: the truck held a junction while dwelling"
    );
    let margin = outcome.with.min_end_margin.unwrap();
    assert!(
        margin >= VehicleKind::Truck.width() + CLEARANCE - 0.5,
        "{label}: the truck stood {margin:.1} m from a lane end"
    );
    if fixture.spill_lane.is_some() {
        assert!(
            outcome.with.spilled <= outcome.base.spilled + SPILL_ALLOWANCE,
            "{label}: the queue behind the stop reached the upstream mouth ({} vs {})",
            outcome.with.spilled,
            outcome.base.spilled
        );
    }
    (outcome, fixture)
}

/// Cars the stop may add to the lane before the upstream junction beyond the same fixture's own
/// queue there (the platoon is one car larger than the storage the rule reserves).
const SPILL_ALLOWANCE: usize = 1;

/// §4 criterion 3: after the longest dwell the queue behind the truck discharges within
/// `k × dwell` ticks. `k` is the first measured run of each fixture, rounded up to a quarter of a
/// dwell; ceilings are frozen (§14.1) and never edited in the commit they gate.
const PINNED_K: &[(&str, f64)] = &[
    ("straight", 2.50),       // measured 2.40: 360 ticks after a 150-tick dwell
    ("two_lanes", 1.75),      // 1.51
    ("one_way", 2.50),        // 2.50
    ("junction_mouth", 1.25), // 1.07
    ("junction_mouth_signals", 1.25), // 1.02
    ("roundabout_exit", 2.50), // 2.38
];

/// §4 criterion 4: followers completed with the stop over the same fixture without it, the first
/// measured run rounded down to a hundredth (never below `THROUGHPUT_FLOOR`).
const PINNED_RATIO: &[(&str, f64)] = &[
    ("straight", 1.00),               // 62 / 62
    ("two_lanes", 1.00),              // 63 / 63
    ("one_way", 1.00),                // 52 / 52
    ("junction_mouth", 1.00),         // 45 / 45
    ("junction_mouth_signals", 0.96), // 30 / 31
    ("roundabout_exit", 1.00),        // 60 / 60
];

fn pinned(table: &[(&str, f64)], label: &str) -> f64 {
    table.iter().find(|(name, _)| *name == label).unwrap().1
}

fn assert_pinned(label: &str, outcome: &Outcome, fixture: &Fixture) {
    let discharge = outcome
        .with
        .discharge_ticks
        .unwrap_or_else(|| panic!("{label}: the queue never discharged"));
    let k = discharge as f64 / outcome.dwell as f64;
    assert!(
        k <= pinned(PINNED_K, label),
        "{label}: the queue took k = {k:.2} dwells to discharge, pinned {:.2}",
        pinned(PINNED_K, label)
    );
    let followers = ratio(
        Outcome::followers(&outcome.with, fixture),
        Outcome::followers(&outcome.base, fixture),
    );
    assert!(
        followers >= pinned(PINNED_RATIO, label).max(THROUGHPUT_FLOOR),
        "{label}: follower throughput {followers:.3} fell below its pin"
    );
}

#[test]
fn a_criteria_1_to_4_hold_on_every_fixture() {
    for (label, make) in adopted_fixtures() {
        let (outcome, fixture) = lane_fixture(label, &*make);
        assert_pinned(label, &outcome, &fixture);
    }
}

/// The negative control: criterion 1's margin alone (the plain rule) lets a truck stand on a
/// lane too short to hold its queue; with signals at the upstream junction the queue backs into
/// it and bodies sink into each other. The adopted rule refuses that lane.
#[test]
fn a_plain_margin_rule_fails_the_signalised_junction_mouth_the_adopted_rule_refuses() {
    let make = || with_platoon(junction_mouth(62.0, true, Rule::PLAIN), PLATOON);
    let (outcome, fixture) = measure(make, Mode::Lane);
    print_outcome("junction_mouth_signals_plain", &outcome, &fixture);
    let with = &outcome.with;
    assert!(
        with.deepest_overlap > BODY_OVERLAP_TOLERANCE
            && outcome.base.deepest_overlap <= BODY_OVERLAP_TOLERANCE,
        "the stop made two bodies sink {:.2} m into each other (baseline {:.2})",
        with.deepest_overlap,
        outcome.base.deepest_overlap
    );
    assert!(
        with.stuck > outcome.base.stuck,
        "and left vehicles past the watchdog"
    );
    let (map, door) = (fixture.ctx.g.map(), fixture.door);
    assert!(matches!(
        lane_dwell_anchor(
            &map,
            door,
            VehicleKind::Truck,
            MAX_STOP_DWELL_TICKS,
            Rule::ADOPTED
        ),
        Err(Reject::LaneTooShort { .. })
    ));
}

/// Two identical runs end in the same world and the same stop book.
#[test]
fn a_dwell_is_deterministic_run_to_run() {
    let run = Run::with_truck(TOTAL, TRUCK_AT, Mode::Lane);
    let hashes = || {
        let mut fixture =
            with_platoon(junction_mouth(JUNCTION_LINK, false, Rule::ADOPTED), PLATOON);
        let (report, h) = run_full(&mut fixture, &run);
        (
            fixture.ctx.g.hashes(),
            Bincode::encode(&h.book).unwrap(),
            report.completed,
            report.dwell,
        )
    };
    assert_eq!(hashes(), hashes());
}

// ------------------------------------------------------------------------------------------
// Competing arrivals, edits and reloads (§4 criteria 2 and 5), both candidates
// ------------------------------------------------------------------------------------------

fn competing(mode: Mode, contention: Contention) -> (Report, Harness, Fixture) {
    let mut fixture = straight(1);
    let run = Run {
        second_at: Some(TRUCK_AT + 120),
        contention,
        ..Run::with_truck(TOTAL, TRUCK_AT, mode)
    };
    let (report, h) = run_full(&mut fixture, &run);
    (report, h, fixture)
}

#[test]
fn a_competing_arrival_waits_for_the_stop_and_never_overlaps() {
    let (report, h, _) = competing(Mode::Lane, Contention::Wait);
    let [first, second] = &h.book.stops[..] else {
        panic!("{} stops", h.book.stops.len())
    };
    assert!(
        report.deepest_overlap <= BODY_OVERLAP_TOLERANCE,
        "overlap {:.2}",
        report.deepest_overlap
    );
    assert_eq!(
        (report.stuck, report.panics, report.claim_violations),
        (0, 0, 0)
    );
    assert!(!first.skipped && !second.skipped);
    // Two dwells at one anchor never overlap in time, and the second starts only once the first
    // truck has cleared the stop.
    let (_, first_end) = (first.dwell_start.unwrap(), first.dwell_end.unwrap());
    let (second_start, second_end) = (second.dwell_start.unwrap(), second.dwell_end.unwrap());
    assert!(
        second_start > first_end,
        "second dwelt from {second_start}, first until {first_end}"
    );
    assert!(second_end - second_start >= first.dwell);
    assert!(first.done.is_some() && second.done.is_some());
    assert!(
        h.book.claims.is_empty(),
        "claims left behind: {:?}",
        h.book.claims
    );
}

#[test]
fn a_competing_arrival_may_skip_and_still_never_overlaps() {
    let (report, h, _) = competing(Mode::Lane, Contention::Skip);
    let [first, second] = &h.book.stops[..] else {
        panic!("{} stops", h.book.stops.len())
    };
    assert!(
        report.deepest_overlap <= BODY_OVERLAP_TOLERANCE,
        "overlap {:.2}",
        report.deepest_overlap
    );
    assert_eq!(
        (report.stuck, report.panics, report.claim_violations),
        (0, 0, 0)
    );
    assert!(second.skipped && second.released_because == Some(Release::ClaimedByAnother));
    assert!(second.dwell_start.is_none(), "a skipped stop never dwells");
    assert_eq!(
        first.dwell_end.unwrap() - first.dwell_start.unwrap(),
        first.dwell
    );
    assert!(first.done.is_some() && second.done.is_some());
    assert!(h.book.claims.is_empty());
}

/// Runs `edit_bypass` and removes the road holding the stop at `edit_at` (or, when `None`, 60 ticks
/// into the truck's dwell). Returns the tick of the edit.
fn run_with_edit(
    fixture: &mut Fixture,
    run: &Run,
    edit_at: Option<u64>,
) -> (Report, Harness, Option<u64>) {
    use crate::world_command::WorldCommand;
    let mut h = Harness::new(fixture);
    let mut removed = None;
    for tick in 0..run.sim_ticks {
        let since = h
            .book
            .stops
            .first()
            .filter(|stop| matches!(stop.phase, Phase::Dwell { .. }))
            .and_then(|stop| stop.dwell_start);
        let due = match edit_at {
            Some(at) => tick == at,
            None => since.is_some_and(|start| tick >= start + 60),
        };
        if removed.is_none() && due {
            let road = {
                let map = fixture.ctx.g.map();
                map.get(fixture.anchor.lane).unwrap().parent
            };
            fixture
                .ctx
                .g
                .apply_commands([&WorldCommand::MapRemoveRoad(road)]);
            removed = Some(tick);
        }
        tick_once(fixture, &mut h, run, tick);
    }
    (finish(&mut h), h, removed)
}

/// Edit during a stop: the road holding the stop (or its curb) is removed while the truck stands
/// in it. The stop is released, its claim freed, the truck routed on and gone; nothing stranded.
/// The edit is also made with a truck that only drives past, so the sim's own reaction to a road
/// removal (cars on it re-plan and may brush each other) is not charged to the stop.
fn edit_during_a_stop(mode: Mode) {
    let mut fixture = edit_bypass();
    let run = Run::with_truck(TOTAL, TRUCK_AT, mode);
    let (report, h, removed) = run_with_edit(&mut fixture, &run, None);
    let mut control = edit_bypass();
    let mut pass = Run::with_truck(TOTAL, TRUCK_AT, Mode::Lane);
    pass.pass_through = true;
    let (control_report, _, _) = run_with_edit(&mut control, &pass, removed);

    let stop = &h.book.stops[0];
    assert!(removed.is_some(), "{mode:?}: the truck never dwelt");
    assert_eq!(
        stop.released_because,
        Some(Release::AnchorRemoved),
        "{mode:?}"
    );
    assert!(
        stop.done.is_some(),
        "{mode:?}: the truck was never released from the stop"
    );
    assert!(
        fixture.ctx.g.world.vehicles.get(stop.truck).is_none(),
        "{mode:?}: a stranded truck is still in the world"
    );
    assert!(h.book.claims.is_empty(), "{mode:?}: claims left behind");
    assert!(
        stop.flank.is_empty() && stop.curb.is_none(),
        "{mode:?}: bays left held"
    );
    assert_eq!((report.stuck, report.panics), (0, 0), "{mode:?}");
    let allowed = BODY_OVERLAP_TOLERANCE.max(control_report.deepest_overlap);
    assert!(
        report.deepest_overlap <= allowed,
        "{mode:?}: overlap {:.2} at {:?} after the edit, {:.2} without the stop",
        report.deepest_overlap,
        report.overlap_at,
        control_report.deepest_overlap
    );
}

#[test]
fn a_a_road_edit_during_a_dwell_releases_the_truck_and_frees_the_claim() {
    edit_during_a_stop(Mode::Lane);
}

/// Reload during a stop: at each phase, save the world and the stop book, load both and carry on;
/// the run ends exactly as the uninterrupted one does.
fn reload_during_a_stop(mode: Mode, cut: fn(&Stop, u64) -> bool, label: &str) {
    let run = Run::with_truck(TOTAL, TRUCK_AT, mode);
    let make = || with_platoon(straight(1), PLATOON);
    let mut reference = make();
    let (ref_report, ref_h) = run_full(&mut reference, &run);

    let mut fixture = make();
    let mut h = Harness::new(&fixture);
    let mut cut_at = None;
    for tick in 0..run.sim_ticks {
        if cut_at.is_none() && h.book.stops.first().is_some_and(|stop| cut(stop, tick)) {
            reload(&mut fixture, &mut h);
            cut_at = Some(tick);
        }
        tick_once(&mut fixture, &mut h, &run, tick);
    }
    let report = finish(&mut h);
    assert!(cut_at.is_some(), "{label}: the cut was never reached");
    assert_eq!(
        fixture.ctx.g.hashes(),
        reference.ctx.g.hashes(),
        "{label}: world hashes differ"
    );
    assert_eq!(
        Bincode::encode(&h.book).unwrap(),
        Bincode::encode(&ref_h.book).unwrap(),
        "{label}: stop books differ"
    );
    assert_eq!(report.completed, ref_report.completed, "{label}");
    assert_eq!(report.dwell, ref_report.dwell, "{label}");
    assert!(
        report.truck_done.is_some() && h.book.claims.is_empty(),
        "{label}"
    );
}

#[test]
fn a_reload_mid_approach_mid_dwell_and_mid_departure_resumes_the_stop() {
    reload_during_a_stop(
        Mode::Lane,
        |stop, tick| stop.phase == Phase::Approach && tick >= TRUCK_AT + 200,
        "approach",
    );
    reload_during_a_stop(
        Mode::Lane,
        |stop, tick| {
            stop.dwell_start.is_some_and(|start| {
                matches!(stop.phase, Phase::Dwell { .. }) && tick >= start + 70
            })
        },
        "dwell",
    );
    reload_during_a_stop(
        Mode::Lane,
        |stop, tick| {
            stop.dwell_end
                .is_some_and(|end| stop.phase == Phase::Departing && tick >= end + 30)
        },
        "departure",
    );
}

// ------------------------------------------------------------------------------------------
// §4 criterion 6 and criteria 1–5, candidate B (curb stop through `reserve_truck_curb`)
// ------------------------------------------------------------------------------------------

fn parking_station(map: &Map, lane: LaneID, bay: ParkingSpotID) -> f32 {
    let points = &map.get(lane).unwrap().points;
    points.length_at_proj(points.project(map.parking.get(bay).unwrap().trans.pos))
}

fn reserve(ctx: &TestCtx, door: Vec3, units: usize) -> (Result<TruckCurb, TruckCurbError>, usize) {
    let mut budget = AccessBudget(units);
    let result = ctx.g.write::<ParkingManagement>().reserve_truck_curb(
        door,
        &ctx.g.map(),
        CURB_SEARCH_RADIUS,
        VehicleKind::Truck,
        &mut budget,
    );
    (result, units - budget.0)
}

fn curb_street() -> (TestCtx, Vec3) {
    let ctx = TestCtx::new();
    build(
        &ctx,
        &[vec3(70.0, 200.0, 0.0), vec3(370.0, 200.0, 0.0)],
        &LanePatternBuilder::new().build(),
    );
    let door = {
        let map = ctx.g.map();
        let lane = lane_between(&map, vec3(70.0, 200.0, 0.0), vec3(370.0, 200.0, 0.0));
        door_beside(&map, lane, lane_len(&map, lane) * 0.5, 9.0)
    };
    (ctx, door)
}

#[test]
fn b_a_curb_run_fits_the_truck_stays_clear_of_junctions_and_is_exclusive() {
    let (ctx, door) = curb_street();
    let (first, used) = reserve(&ctx, door, CURB_ATTEMPT_UNITS);
    let first = first.expect("an empty street has room for a truck");
    assert!(
        used > 0 && used <= CURB_ATTEMPT_UNITS,
        "metered: {used} units"
    );
    let map = ctx.g.map();
    let lane = first.lane();
    let bays: Vec<_> = first.bays().collect();
    // Fit: consecutive bays of one lane whose run is longer than the truck with its slack.
    let all = &map.parking.lane_spots[lane];
    let at = all.iter().position(|&bay| bay == bays[0]).unwrap();
    assert_eq!(
        &all[at..at + bays.len()],
        &bays[..],
        "the run is consecutive bays of one lane"
    );
    let step = parking_station(&map, lane, all[1]) - parking_station(&map, lane, all[0]);
    assert!(
        bays.len() as f32 * step >= VehicleKind::Truck.width() + 2.0 * TRUCK_CURB_MARGIN,
        "{} bays of {step:.2} m do not hold a {} m truck",
        bays.len(),
        VehicleKind::Truck.width()
    );
    assert!(bays.contains(&first.primary_bay()));
    // Legality: the run keeps its clearance from both ends of the lane (the junction mouth), and
    // the bays face the way the adjacent driving lane flows, so the stock spline pulls in forward.
    let length = lane_len(&map, lane);
    let (head, tail) = (
        parking_station(&map, lane, bays[0]) - step * 0.5,
        parking_station(&map, lane, *bays.last().unwrap()) + step * 0.5,
    );
    assert!(
        head >= TRUCK_CURB_CLEARANCE && tail <= length - TRUCK_CURB_CLEARANCE,
        "{head} .. {tail} of {length}"
    );
    let drive = map.parking_to_drive(first.primary_bay()).unwrap();
    let travel = map.get(drive).unwrap().points.first_dir().unwrap();
    let facing = map.parking.get(first.primary_bay()).unwrap().trans.dir;
    assert!(
        facing.dot(travel) > 0.9,
        "the bay faces against the traffic"
    );
    // Exclusivity: every bay is held; a second run is disjoint; ordinary parking cannot take them.
    let parking = ctx.g.read::<ParkingManagement>();
    assert!(bays.iter().all(|&bay| !parking.is_spot_free(bay)));
    drop((parking, map));
    let (second, _) = reserve(&ctx, door, CURB_ATTEMPT_UNITS);
    let second = second.expect("a long street has room for two trucks");
    let held: BTreeSet<_> = bays.iter().copied().collect();
    assert!(
        second.bays().all(|bay| !held.contains(&bay)),
        "the two runs share a bay"
    );
    let taken = ctx
        .g
        .write::<ParkingManagement>()
        .reserve_near(door, &ctx.g.map())
        .expect("a car still finds a bay");
    assert!(!held.contains(&taken.id()) && !second.bays().any(|bay| bay == taken.id()));
    // Releasing the run frees its bays for the next stop, and the choice is repeatable.
    let mut parking = ctx.g.write::<ParkingManagement>();
    parking.free(taken);
    parking.free_truck_curb(first);
    assert!(bays.iter().all(|&bay| parking.is_spot_free(bay)));
    drop(parking);
    let (again, _) = reserve(&ctx, door, CURB_ATTEMPT_UNITS);
    assert_eq!(again.unwrap().bays().collect::<Vec<_>>(), bays);
}

#[test]
fn b_no_curb_is_no_curb_access_after_bounded_metered_attempts_and_leaks_nothing() {
    let (ctx, door) = curb_street();
    // Hold every bay but a lone one in the middle of a lane: nothing fits, and the lone bay must
    // stay free.
    let (lone, rest): (Vec<_>, Vec<_>) = {
        let map = ctx.g.map();
        let nearest = map
            .nearest_lane(door, LaneKind::Driving, Some(40.0))
            .unwrap();
        let road = map.get(map.get(nearest).unwrap().parent).unwrap();
        let curb = road
            .lanes_iter()
            .find(|&(lane, kind)| {
                kind == LaneKind::Parking && map.parking.lane_spots[lane].len() > 2
            })
            .map(|(lane, _)| lane)
            .unwrap();
        let in_lane = &map.parking.lane_spots[curb];
        let lone = in_lane[in_lane.len() / 2];
        let rest = map
            .parking
            .all_spots()
            .map(|(id, _)| id)
            .filter(|&bay| bay != lone)
            .collect();
        (vec![lone], rest)
    };
    let mut held = Vec::new();
    {
        let mut parking = ctx.g.write::<ParkingManagement>();
        for &bay in &rest {
            held.push(parking.reserve_exact(bay).unwrap());
        }
    }
    let (result, used) = reserve(&ctx, door, CURB_ATTEMPT_UNITS);
    assert_eq!(result.err(), Some(TruckCurbError::NoCurbAccess));
    assert!(
        used > 0 && used <= CURB_ATTEMPT_UNITS,
        "the search is metered: {used} units"
    );
    assert!(
        ctx.g.read::<ParkingManagement>().is_spot_free(lone[0]),
        "a failed search reserved a bay"
    );

    // The stop driver gives up after the allowed attempts and says so; the truck is never staged.
    let mut book = StopBook::default();
    let mut ctx = ctx;
    let order = Dispatch {
        from: {
            let map = ctx.g.map();
            let lane = lane_between(&map, vec3(70.0, 200.0, 0.0), vec3(370.0, 200.0, 0.0));
            LaneAnchor { lane, offset: 6.0 }
        },
        anchor: LaneAnchor {
            lane: LaneID::default(),
            offset: 0.0,
        },
        door,
        exit: LaneAnchor {
            lane: LaneID::default(),
            offset: 0.0,
        },
        dwell: MAX_STOP_DWELL_TICKS,
        contention: Contention::Wait,
    };
    assert_eq!(
        book.dispatch(&mut ctx.g, Mode::Curb, &order).err(),
        Some(DispatchError::NoCurbAccess)
    );
    assert!(book.curb_attempts >= 1 && book.curb_attempts <= CURB_ATTEMPTS);
    assert!(book.curb_units_used <= CURB_ATTEMPTS * CURB_ATTEMPT_UNITS);
    assert!(
        book.stops.is_empty() && ctx.g.world.vehicles.is_empty(),
        "no truck for a skipped stop"
    );

    // Demand stays: when a neighbouring bay frees, the next pass finds the run.
    let mut parking = ctx.g.write::<ParkingManagement>();
    let index = rest.iter().position(|&bay| {
        let map = ctx.g.map();
        let lane = map.parking.get(lone[0]).unwrap().parent;
        let all = &map.parking.lane_spots[lane];
        let at = all.iter().position(|&b| b == lone[0]).unwrap();
        all[at + 1] == bay
    });
    parking.free(held.remove(index.unwrap()));
    drop(parking);
    assert!(reserve(&ctx, door, CURB_ATTEMPT_UNITS).0.is_ok());
}

#[test]
fn b_a_work_limit_ends_the_search_and_reserves_nothing() {
    let (ctx, door) = curb_street();
    for units in [0, 1, 3, 8] {
        let (result, used) = reserve(&ctx, door, units);
        assert_eq!(
            result.err(),
            Some(TruckCurbError::WorkLimit),
            "{units} units"
        );
        assert!(used <= units);
    }
    let parking = ctx.g.read::<ParkingManagement>();
    assert!(ctx
        .g
        .map()
        .parking
        .all_spots()
        .all(|(bay, _)| parking.is_spot_free(bay)));
    drop(parking);
    assert!(reserve(&ctx, door, CURB_ATTEMPT_UNITS).0.is_ok());
}

fn curb_fixtures() -> Vec<(&'static str, Box<dyn Fn() -> Fixture>)> {
    vec![
        ("straight", Box::new(|| with_platoon(straight(1), PLATOON))),
        ("one_way", Box::new(|| with_platoon(one_way(), PLATOON))),
        (
            "junction_mouth",
            Box::new(|| with_platoon(junction_mouth(JUNCTION_LINK, false, Rule::ADOPTED), PLATOON)),
        ),
        (
            "junction_mouth_signals",
            Box::new(|| with_platoon(junction_mouth(JUNCTION_LINK, true, Rule::ADOPTED), PLATOON)),
        ),
        (
            "roundabout_exit",
            Box::new(|| with_platoon(roundabout_exit(8.0, Rule::ADOPTED), PLATOON)),
        ),
    ]
}

/// §4 criteria 2–4 for the curb stop: the truck parks in its run through the stock spline, dwells
/// off the lane, unparks and leaves; the traffic behind it is not held; every bay is released.
#[test]
fn b_criteria_2_to_4_hold_on_every_fixture() {
    for (label, make) in curb_fixtures() {
        let (outcome, fixture) = measure(&*make, Mode::Curb);
        print_outcome(&format!("curb {label}"), &outcome, &fixture);
        assert_fixture_clean(label, &outcome, &fixture);
        // Bays: once the stop has finished every bay the run held is free again.
        let parking = fixture.ctx.g.read::<ParkingManagement>();
        let map = fixture.ctx.g.map();
        let still_held = map
            .parking
            .all_spots()
            .filter(|&(bay, _)| !parking.is_spot_free(bay))
            .count();
        assert_eq!(still_held, 0, "{label}: bays still held after the stop");
    }
}

#[test]
fn b_two_stops_at_one_door_take_disjoint_runs() {
    let mut fixture = straight(1);
    let run = Run {
        second_at: Some(TRUCK_AT + 120),
        ..Run::with_truck(TOTAL, TRUCK_AT, Mode::Curb)
    };
    let (report, h) = run_full(&mut fixture, &run);
    let [first, second] = &h.book.stops[..] else {
        panic!("{} stops", h.book.stops.len())
    };
    assert_eq!(
        (report.stuck, report.panics, report.claim_violations),
        (0, 0, 0)
    );
    assert!(
        report.deepest_overlap <= BODY_OVERLAP_TOLERANCE,
        "overlap {:.2} at {:?}",
        report.deepest_overlap,
        report.overlap_at
    );
    let a: BTreeSet<_> = first.span.iter().collect();
    assert!(
        second.span.iter().all(|bay| !a.contains(bay)),
        "the runs share a bay"
    );
    assert!(first.done.is_some() && second.done.is_some());
    let parking = fixture.ctx.g.read::<ParkingManagement>();
    assert!(
        first
            .span
            .iter()
            .chain(&second.span)
            .all(|&bay| parking.is_spot_free(bay)),
        "a bay is still held after both stops finished"
    );
}

#[test]
fn b_a_road_edit_during_a_curb_stop_releases_the_truck_and_its_bays() {
    edit_during_a_stop(Mode::Curb);
}

#[test]
fn b_a_reload_during_the_approach_the_pull_in_the_dwell_and_the_departure_resumes_the_stop() {
    reload_during_a_stop(
        Mode::Curb,
        |stop, tick| stop.phase == Phase::Approach && tick >= TRUCK_AT + 200,
        "approach",
    );
    reload_during_a_stop(
        Mode::Curb,
        |stop, tick| {
            stop.arrived
                .is_some_and(|at| stop.phase == Phase::Pulling && tick >= at + 40)
        },
        "pull-in",
    );
    reload_during_a_stop(
        Mode::Curb,
        |stop, tick| {
            stop.dwell_start.is_some_and(|start| {
                matches!(stop.phase, Phase::Dwell { .. }) && tick >= start + 70
            })
        },
        "dwell",
    );
    reload_during_a_stop(
        Mode::Curb,
        |stop, tick| {
            stop.dwell_end
                .is_some_and(|end| stop.phase == Phase::Departing && tick >= end + 30)
        },
        "departure",
    );
}
