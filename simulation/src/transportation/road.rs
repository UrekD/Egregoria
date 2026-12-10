use crate::map::{
    IntersectionID, LaneID, Map, RoundaboutGeometry, TrafficBehavior, Traversable,
    TraverseDirection, TraverseKind,
};
use crate::map_dynamic::{Itinerary, Transit, OBJECTIVE_OK_DIST};
use crate::services::claims::{ClaimRegistry, ServiceClaims};
use crate::services::fire::FireWorkTiming;
use crate::transportation::junction_admission::{self, segments_close, GAP, VEHICLE_BODY_RADIUS};
use crate::transportation::queue_diagnostics::{QueueDiagnostics, QueueHoldReason, QueueRevision};
use crate::transportation::{
    ColliderOwnerLookup, Speed, TransportGrid, TransportState, TransportationGroup, Transporter,
    TraversalOwner,
};
use crate::transportation::{Vehicle, VehicleKind, VehicleState, TIME_TO_PARK};
use crate::utils::par::{KernelCtx, KernelRun};
use crate::utils::resources::Resources;
use crate::world::{VehicleEnt, VehicleID, VehicleWork};
use crate::ParCommandBuffer;
use crate::World;
use common::FastMap;
use flat_spatial::grid::GridHandle;
use geom::{angle_lerpxy, Ray, Segment3, Transform, Vec2, Vec3};
use prototypes::{GameTime, DELTA, TICKS_PER_REALTIME_SECOND};
use slotmapd::Key;
use std::collections::BTreeMap;
use std::ops::ControlFlow;
use std::time::{Duration, Instant};

const STOPPED_SPEED: f32 = 0.2;
const STOPPED_BLOCK_DISTANCE: f32 = 1.5;

/// Describe the hold on one stopped vehicle, reusing a current traffic-repair
/// observation when available. The fallback reads only its immediate surroundings.
pub fn vehicle_hold_reason(
    sim: &crate::Simulation,
    map: &Map,
    id: VehicleID,
) -> Option<QueueHoldReason> {
    let vehicle = sim.get(id)?;
    if vehicle.speed.0.abs() > STOPPED_SPEED {
        return None;
    }
    let traversal = vehicle.it.get_travers().copied();
    if let Some(traversal) = traversal {
        let tick = crate::diagnostics::elapsed_tick(sim).0;
        if let Some(reason) = sim.read::<QueueDiagnostics>().recent_hold(
            id,
            traversal,
            QueueRevision::current(map),
            tick,
        ).filter(|reason| *reason != QueueHoldReason::Unknown) {
            return Some(reason);
        }
    }

    vehicle.it.get_point()?;
    if junction_admission::controls_road_decision(map, &vehicle.it, vehicle.trans.pos) {
        // Configured admission owns this decision. Nearby vehicles and the lane
        // sign cannot distinguish a conflict, dwell, or blocked receiving lane.
        return Some(QueueHoldReason::Unknown);
    }
    let grid = sim.read::<TransportGrid>();
    let collider = vehicle.collider?.0;
    let (_, own_state) = grid.get(collider)?;
    let neighbours = grid
        .query_around(
            vehicle.trans.pos.xy(),
            grid.road_query_radius(0.0, own_state),
        )
        .filter(|&(handle, _)| handle != collider)
        .filter_map(|(handle, pos)| Some(((handle, grid.get(handle)?.1), pos)));
    let (distance, _, reason) = calc_front_dist(
        &vehicle.vehicle,
        map,
        &vehicle.trans,
        own_state,
        grid.body(collider, own_state),
        &vehicle.it,
        RoundaboutArea::at(map, &vehicle.it, vehicle.trans.pos),
        neighbours,
        |(handle, state)| (Some(handle), state, grid.body(handle, state)),
        0.8,
        &[],
    );
    if distance < STOPPED_BLOCK_DISTANCE && reason != QueueHoldReason::Unknown {
        return Some(reason);
    }
    let TraverseKind::Lane(lane) = traversal?.kind else {
        return None;
    };
    let lane = map.get(lane)?;
    let distance = lane.control_point().distance(vehicle.trans.pos);
    match lane.control.get_behavior(sim.read::<GameTime>().seconds) {
        TrafficBehavior::RED | TrafficBehavior::ORANGE
            if distance <= OBJECTIVE_OK_DIST * 1.05 + 2.0
                + (vehicle.vehicle.kind.width() * 0.5 - OBJECTIVE_OK_DIST).max(0.0) =>
        {
            Some(QueueHoldReason::Signal)
        }
        TrafficBehavior::STOP if (1.0..=5.0).contains(&distance) => Some(QueueHoldReason::StopDwell),
        _ => None,
    }
}

/// The vehicle each stopped vehicle is waiting for at the cutoff. A vehicle waits
/// for its closest blocker within `STOPPED_BLOCK_DISTANCE`: the one the road
/// rules put in front of it, or the ring traffic that holds its entry.
pub(crate) fn stopped_vehicle_blockers(sim: &crate::Simulation) -> BTreeMap<VehicleID, VehicleID> {
    let world = sim.world();
    let map = sim.map();
    // The simulation grid was last synchronized before itinerary movement.
    let mut grid = sim.read::<TransportGrid>().clone();
    grid.synchronize_snapshot(world);
    let transit = sim.read::<Transit>();
    let cutoff = crate::diagnostics::elapsed_tick(sim);
    let admission = sim.read::<junction_admission::JunctionAdmission>();
    let merge_limits = roundabout_merge_limits(world, &map, &grid, &admission, cutoff.0);
    let mut blockers = BTreeMap::new();
    for (id, vehicle) in world.vehicles.iter() {
        if vehicle.speed.0.abs() >= STOPPED_SPEED
            || !matches!(
                vehicle.vehicle.state,
                VehicleState::Driving
                    | VehicleState::Panicking(_)
                    | VehicleState::ReturningToDepot { .. }
            )
            || vehicle.it.get_point().is_none()
            || transit
                .runs
                .get(&id)
                .and_then(|run| run.dwell_until)
                .is_some_and(|until| until > cutoff)
        {
            continue;
        }
        let Some(Transporter(collider)) = vehicle.collider else {
            continue;
        };
        let Some((position, state)) = grid.get(collider) else {
            continue;
        };
        let area = RoundaboutArea::at(&map, &vehicle.it, vehicle.trans.pos);
        let stop_dist = state.speed.powi(2) / (2.0 * vehicle.vehicle.kind.deceleration());
        let neighbours = grid
            .query_around(position, grid.road_query_radius(stop_dist, state))
            .filter(|&(handle, _)| handle != collider)
            .map(|(handle, pos)| ((handle, grid.get(handle).unwrap().1), pos));
        let (distance, _, reason) = calc_front_dist(
            &vehicle.vehicle,
            &map,
            &vehicle.trans,
            state,
            grid.body(collider, state),
            &vehicle.it,
            area,
            neighbours,
            |(handle, state)| (Some(handle), state, grid.body(handle, state)),
            (0.8 + stop_dist).min(STOPPED_BLOCK_DISTANCE),
            merge_limits.released(id),
        );
        let mut blocker = match reason {
            QueueHoldReason::Leader(handle) | QueueHoldReason::Conflict(Some(handle))
                if distance < STOPPED_BLOCK_DISTANCE =>
            {
                Some((distance, handle))
            }
            _ => None,
        };
        // The entry hold only applies to a vehicle that is already on its turn.
        if let Some((distance, handle)) = matches!(area, RoundaboutArea::Ring(_))
            .then(|| merge_limits.nearest(id))
            .flatten()
        {
            if distance < STOPPED_BLOCK_DISTANCE
                && blocker.is_none_or(|(front, _)| distance < front)
            {
                blocker = Some((distance, handle));
            }
        }
        let Some((_, handle)) = blocker else {
            continue;
        };
        if let ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(other)) =
            grid.collider_owner(world, handle)
        {
            blockers.insert(id, other);
        }
    }
    blockers
}

#[cfg(test)]
/// The vehicles rolling through their entry onto a ring right now: past the hold
/// line, with their tail not yet clear of the circulating lane, and the road each
/// came in on.
pub(crate) fn roundabout_entries(sim: &crate::Simulation) -> Vec<(VehicleID, crate::map::RoadID)> {
    let world = sim.world();
    let map = sim.map();
    let mut entries = Vec::new();
    for (id, vehicle) in world.vehicles.iter() {
        let Some(TraverseKind::Turn(turn)) = vehicle.it.get_travers().map(|step| step.kind) else {
            continue;
        };
        let half = vehicle.vehicle.kind.width() * 0.5;
        if vehicle.speed.0 < CLEAR_SPEED
            || !map.is_yield_roundabout(turn.parent)
            || RingEntry::approaching(
                &map,
                &vehicle.it,
                &vehicle.trans,
                half - VEHICLE_BODY_RADIUS,
                f32::INFINITY,
            )
            .is_some()
            || RingEntry::merging(&map, &vehicle.it, vehicle.trans.pos, half + MERGE_TAIL).is_none()
        {
            continue;
        }
        if let Some(lane) = map.get(turn.src) {
            entries.push((id, lane.parent));
        }
    }
    entries
}

/// Finds physical wait cycles among vehicles that are still stopped at the cutoff.
/// Each cycle is ordered by its blocker links and starts at its lowest vehicle ID.
pub fn movement_cycles_at_cutoff(sim: &crate::Simulation) -> Vec<Vec<VehicleID>> {
    let mut blockers = stopped_vehicle_blockers(sim);
    let mut cycles = Vec::new();
    while let Some((&start, _)) = blockers.first_key_value() {
        let mut path = Vec::new();
        let mut current = start;
        while let Some(blocker) = blockers.remove(&current) {
            path.push(current);
            current = blocker;
        }
        if let Some(entry) = path.iter().position(|&id| id == current) {
            let mut cycle = path.split_off(entry);
            let (first, _) = cycle.iter().enumerate().min_by_key(|(_, id)| *id).unwrap();
            cycle.rotate_left(first);
            cycles.push(cycle);
        }
    }
    cycles.sort_unstable();
    cycles
}

fn staging_clearance(
    it: &Itinerary,
    trans: &Transform,
    half: f32,
    ahead: &Itinerary,
    lead: &Transform,
    lead_to_port: f32,
    limit: f32,
) -> f32 {
    let mut lead_path = Vec::new();
    let mut from = lead.pos;
    let mut reach = lead_to_port + half;
    for &to in ahead.local_path().iter().rev().take(64) {
        let offset = to - from;
        lead_path.push(geom::Segment::new(
            from.xy(),
            (from + offset.cap_magnitude(reach)).xy(),
        ));
        reach -= offset.mag();
        if reach <= 0.0 {
            break;
        }
        from = to;
    }
    let mut distance: f32 = 0.0;
    let mut from = trans.pos;
    for &to in it.local_path().iter().rev().take(64) {
        let offset = to - from;
        let Some(direction) = offset.try_normalize() else {
            continue;
        };
        let nose = direction * (half - VEHICLE_BODY_RADIUS);
        let overlaps = |position: Vec3| {
            let front = (position + nose).xy();
            lead_path.iter().any(|line| {
                line.project(front)
                    .is_close(front, VEHICLE_BODY_RADIUS * 2.0 + GAP)
            })
        };
        if overlaps(to) {
            if overlaps(from) {
                return (distance - 0.1).max(0.0);
            }
            let mut open = 0.0;
            let mut closed = 1.0;
            for _ in 0..7 {
                let middle = (open + closed) * 0.5;
                if overlaps(from + offset * middle) {
                    closed = middle;
                } else {
                    open = middle;
                }
            }
            return (distance + offset.mag() * open - 0.1).max(0.0);
        }
        distance += offset.mag();
        if distance >= limit {
            break;
        }
        from = to;
    }
    distance
}

/// Where along `it` the nose first comes within `clearance` of the other
/// driver's remaining path: the nose's travel to that spot, and the other
/// driver's travel to the point of its path that is close.
fn path_crossing(
    it: &Itinerary,
    trans: &Transform,
    bumper: f32,
    other: &Itinerary,
    other_pos: Vec3,
    limit: f32,
    clearance: f32,
) -> Option<(f32, f32)> {
    const STEP: f32 = 0.5;
    const MAX_POINTS: usize = 64;
    let clearance2 = clearance * clearance;
    let other_travel = |nose: Vec2| {
        let mut travelled = 0.0;
        let mut from = other_pos;
        for &to in other.local_path().iter().rev().take(MAX_POINTS) {
            let closest = geom::Segment::new(from.xy(), to.xy()).project(nose);
            if closest.distance2(nose) <= clearance2 {
                return Some(travelled + from.xy().distance(closest));
            }
            travelled += from.distance(to);
            from = to;
        }
        None
    };
    let mut distance = 0.0;
    let mut from = trans.pos;
    for &to in it.local_path().iter().rev().take(MAX_POINTS) {
        let offset = to - from;
        let length = offset.mag();
        let Some(direction) = offset.try_normalize() else {
            continue;
        };
        let nose = direction * bumper;
        let steps = (length / STEP).ceil().max(1.0) as u32;
        let hit = |along: f32| other_travel((from + direction * along + nose).xy());
        let mut clear = 0.0;
        for step in 0..=steps {
            let along = (step as f32 * STEP).min(length);
            if distance + along > limit {
                return None;
            }
            let Some(theirs) = hit(along) else {
                clear = along;
                continue;
            };
            if step == 0 {
                return Some((distance, theirs));
            }
            // Bisect for the first position inside the clearance.
            let (mut open, mut closed, mut theirs) = (clear, along, theirs);
            for _ in 0..8 {
                let middle = (open + closed) * 0.5;
                match hit(middle) {
                    Some(travel) => (closed, theirs) = (middle, travel),
                    None => open = middle,
                }
            }
            return Some((distance + closed, theirs));
        }
        distance += length;
        from = to;
    }
    None
}

/// Which of the drivers converging on one port goes first: the ones waiting at their hold
/// line, then the others by how far their noses are from it, in steps of `MERGE_LEVEL`. Among
/// those level with each other the one that has waited longest goes first, and the older
/// vehicle when those tie. A driver is ranked by its nose, not by the centre of its body: a
/// bus that stands level with a car has not waited less for being longer, and a long vehicle
/// held behind the cars of the other lane would never be reached.
fn merge_order(entry: &RingEntry, id: VehicleID) -> (bool, u32, std::cmp::Reverse<u64>, VehicleID) {
    let waiting = entry.distance_to_hold <= MERGE_WAITING;
    (
        !waiting,
        if waiting {
            0
        } else {
            (entry.distance_to_hold / MERGE_LEVEL) as u32
        },
        std::cmp::Reverse(entry.waited),
        id,
    )
}

/// A driver's remaining route as a polyline that can be sampled by distance.
struct PathSampler {
    points: Vec<Vec2>,
    /// Distance along the route to each point.
    lengths: Vec<f32>,
    heading: Vec2,
    /// Distance along the route to the landmark it was asked to find.
    landmark: Option<f32>,
}

impl PathSampler {
    fn new(position: Vec3, heading: Vec2, path: &[Vec3], landmark: Option<Vec3>) -> Self {
        const MAX_POINTS: usize = 256;
        let mut sampler = Self {
            points: vec![position.xy()],
            lengths: vec![0.0],
            heading,
            landmark: None,
        };
        for &point in path.iter().rev().take(MAX_POINTS) {
            let length = sampler.points[sampler.points.len() - 1].distance(point.xy());
            if length > 1e-4 {
                sampler.points.push(point.xy());
                sampler
                    .lengths
                    .push(sampler.lengths[sampler.lengths.len() - 1] + length);
            }
            if landmark == Some(point) {
                sampler.landmark = sampler.lengths.last().copied();
            }
        }
        sampler
    }

    /// Where `point` lies along the route and how far it is off it, for the
    /// closest piece of the route.
    fn project(&self, point: Vec2) -> Option<(f32, f32)> {
        let mut closest = None::<(f32, f32)>;
        for index in 1..self.points.len() {
            let (from, to) = (self.points[index - 1], self.points[index]);
            let segment = geom::Segment::new(from, to);
            let nearest = segment.project(point);
            let across = nearest.distance(point);
            if closest.is_none_or(|(_, best)| across < best) {
                closest = Some((self.lengths[index - 1] + from.distance(nearest), across));
            }
        }
        closest
    }

    /// The position and direction `distance` along the route; a driver that
    /// runs out of route stands at its end.
    fn at(&self, distance: f32) -> (Vec2, Vec2) {
        let last = self.points.len() - 1;
        if last == 0 {
            return (self.points[0], self.heading);
        }
        let end = self.lengths[last];
        let distance = distance.clamp(0.0, end);
        let next = self
            .lengths
            .partition_point(|&length| length <= distance)
            .clamp(1, last);
        let (from, to) = (self.points[next - 1], self.points[next]);
        let along =
            (distance - self.lengths[next - 1]) / (self.lengths[next] - self.lengths[next - 1]);
        let direction = (to - from).try_normalize().unwrap_or(self.heading);
        (from + (to - from) * along, direction)
    }
}

/// One driver of a merge: where it goes, how fast it is going and the half
/// length of its body segment.
struct Mover<'a> {
    path: &'a PathSampler,
    speed: f32,
    /// How fast it speeds up, and the fastest it drives on the ring.
    accel: f32,
    top_speed: f32,
    body: f32,
    /// How far it can go before it is held up by the driver in front of it.
    room: f32,
}

impl Mover<'_> {
    /// How far the driver has gone after `time`, speeding up until it reaches
    /// its top speed.
    fn travelled(&self, time: f32) -> f32 {
        let speed = self.speed.max(0.0);
        let top_speed = self.top_speed.max(speed);
        let speeding = ((top_speed - speed) / self.accel).min(time);
        (speed * speeding + 0.5 * self.accel * speeding * speeding + top_speed * (time - speeding))
            .min(self.room)
    }

    /// The body segment after `time`, and the direction it points in.
    fn body_at(&self, time: f32) -> (geom::Segment, Vec2, Vec2) {
        let (position, direction) = self.path.at(self.travelled(time));
        let body = geom::Segment::new(
            position - direction * self.body,
            position + direction * self.body,
        );
        (body, position, direction)
    }
}

#[derive(Debug, PartialEq)]
enum Merge {
    /// The two drivers stay clear of each other.
    Clear,
    /// The ring driver would get in the entering driver's way after going this
    /// far, in front of it when `ahead` is set.
    Conflict { travel: f32, ahead: bool },
}

/// Rolls an entering driver in from where it is, and a ring driver on from where
/// it is, each speeding up as far as it can, and finds out whether they get in
/// each other's way before the entering body has settled in on the ring.
fn merge_outcome(entering: &Mover, port: f32, ring: &Mover) -> Merge {
    let horizon = port + entering.body + ring.body + MERGE_TAIL;
    let gap = |time: f32| {
        let (entering_body, position, direction) = entering.body_at(time);
        let (ring_body, ring_position, _) = ring.body_at(time);
        (
            entering_body.distance(&ring_body),
            (ring_position - position).dot(direction) > 0.0,
        )
    };
    let mut time = 0.0;
    while time <= MERGE_HORIZON && entering.travelled(time) <= horizon {
        let (clearance, ahead) = gap(time);
        if clearance < MERGE_CLEARANCE {
            // Bisect for the moment the two bodies first come that close.
            let (mut open, mut closed) = ((time - MERGE_STEP).max(0.0), time);
            if open < closed {
                for _ in 0..6 {
                    let middle = (open + closed) * 0.5;
                    if gap(middle).0 < MERGE_CLEARANCE {
                        closed = middle;
                    } else {
                        open = middle;
                    }
                }
            }
            return Merge::Conflict {
                travel: ring.travelled(closed),
                ahead,
            };
        }
        time += MERGE_STEP;
    }
    Merge::Clear
}

/// How far a ring driver can go before it is held up by the traffic on the ring
/// in front of it (other than the entering driver `entering`).
fn ring_room(
    world: &World,
    grid: &TransportGrid,
    route: &PathSampler,
    ring: VehicleID,
    entering: VehicleID,
    actor: &VehicleEnt,
    junction: IntersectionID,
) -> f32 {
    let body = actor.vehicle.kind.width() * 0.5 - VEHICLE_BODY_RADIUS;
    let mut room = f32::INFINITY;
    for (handle, _) in grid.query_around(actor.trans.pos.xy(), RING_LOOKAHEAD) {
        let ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(other)) =
            grid.collider_owner(world, handle)
        else {
            continue;
        };
        if other == ring || other == entering {
            continue;
        }
        let Some(leader) = world.vehicles.get(other) else {
            continue;
        };
        // Only drivers that are standing hold the ring driver up for sure.
        if leader.speed.0.abs() > RING_STANDING
            || !matches!(
                leader.it.get_travers().map(|step| step.kind),
                Some(TraverseKind::Turn(turn)) if turn.parent == junction
            )
        {
            continue;
        }
        // Where the leader's body lies along the route, if it lies on it at all.
        let Some((along, across)) = route.project(leader.trans.pos.xy()) else {
            continue;
        };
        if across <= 2.0 * VEHICLE_BODY_RADIUS && along > 0.0 {
            let leader_body = leader.vehicle.kind.width() * 0.5 - VEHICLE_BODY_RADIUS;
            room = room.min(along - leader_body - body - MERGE_CLEARANCE);
        }
    }
    room.max(0.0)
}

/// The speed a driver builds up to on the ring.
fn cruising_speed(vehicle: &Vehicle) -> f32 {
    vehicle.kind.speed_factor() * vehicle.max_speed_multiplier * RING_SPEED
}

/// What the ring drivers and the entering drivers have to hold back for.
#[derive(Default)]
struct RoundaboutHolds {
    /// Entering drivers, and how far they may still roll before the ring.
    entries: BTreeMap<VehicleID, (f32, GridHandle)>,
    /// Entering drivers past their hold line, and how far they may still roll
    /// before they are in the way of the ring.
    edges: BTreeMap<VehicleID, (f32, GridHandle)>,
    /// Ring drivers that give way to an entry let in ahead of them, and how far
    /// they may still go.
    ring: BTreeMap<VehicleID, (f32, GridHandle)>,
    /// For each driver pinched against others it has priority over, the bodies
    /// it may drive through to get free.
    released: BTreeMap<VehicleID, Vec<GridHandle>>,
}

impl RoundaboutHolds {
    /// The bodies `id` may drive through, because it is pinched against them.
    fn released(&self, id: VehicleID) -> &[GridHandle] {
        self.released.get(&id).map_or(&[], Vec::as_slice)
    }

    /// The closest limit on `id`, as the distance it may still go.
    fn nearest(&self, id: VehicleID) -> Option<(f32, GridHandle)> {
        [
            self.entries.get(&id),
            self.edges.get(&id),
            self.ring.get(&id),
        ]
        .into_iter()
        .flatten()
        .copied()
        .min_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// The speed an entering driver must not exceed to stop at its hold line.
    fn entry_cap(&self, id: VehicleID, deceleration: f32) -> Option<(f32, GridHandle)> {
        self.entries
            .get(&id)
            .map(|&hold| stopping_speed(deceleration, hold))
    }

    /// The speed a driver on the ring or past its hold line must not exceed to
    /// give way as asked.
    fn ring_cap(&self, id: VehicleID, deceleration: f32) -> Option<(f32, GridHandle)> {
        [
            self.edges
                .get(&id)
                .map(|&hold| stopping_speed(deceleration, hold)),
            self.ring
                .get(&id)
                .map(|&hold| stopping_speed(YIELD_CAP_BRAKING, hold)),
        ]
        .into_iter()
        .flatten()
        .min_by(|a, b| a.0.total_cmp(&b.0))
    }
}

/// The speed from which `braking` stops a driver in the distance that is left.
fn stopping_speed(braking: f32, (distance, handle): (f32, GridHandle)) -> (f32, GridHandle) {
    (
        (2.0 * braking * distance).sqrt().min(distance / DELTA),
        handle,
    )
}

fn roundabout_merge_limits(
    world: &World,
    map: &Map,
    grid: &TransportGrid,
    admission: &junction_admission::JunctionAdmission,
    tick: u64,
) -> RoundaboutHolds {
    let entering = map
        .configured_junctions()
        .filter_map(|junction| {
            if !map.is_yield_roundabout(junction) {
                return None;
            }
            let intersection = map.get(junction)?;
            Some((junction, intersection.pos.xy(), intersection.radius + 36.0))
        })
        .flat_map(|(junction, center, reach)| {
            grid.query_around(center, reach)
                .filter_map(move |(handle, _)| {
                    let ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(id)) =
                        grid.collider_owner(world, handle)
                    else {
                        return None;
                    };
                    let vehicle = world.vehicles.get(id)?;
                    let TraverseKind::Turn(turn) = vehicle.it.get_travers()?.kind else {
                        return None;
                    };
                    (turn.parent == junction).then_some((id, vehicle, turn, handle))
                })
        });
    let mut holds = RoundaboutHolds::default();
    // The routes of the drivers on the ring, sampled once however many entries meet them.
    let mut routes = BTreeMap::<VehicleID, PathSampler>::new();
    let on_turns = entering.collect::<Vec<_>>();
    // Two drivers that stand with their bodies in each other's way, each facing
    // the other, hold each other for ever. The one with the lower ID drives on
    // through the other, as nothing but that frees them.
    for &(id, vehicle, turn, _) in &on_turns {
        if vehicle.speed.0.abs() > PINCH_SPEED {
            continue;
        }
        let half = vehicle.vehicle.kind.width() * 0.5 - VEHICLE_BODY_RADIUS;
        let body = |position: Vec3, direction: Vec3, half: f32| {
            let reach = direction.xy() * half;
            geom::Segment::new(position.xy() - reach, position.xy() + reach)
        };
        let mine = body(vehicle.trans.pos, vehicle.trans.dir, half);
        for (handle, position) in grid.query_around(vehicle.trans.pos.xy(), PINCH_REACH) {
            let ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(other)) =
                grid.collider_owner(world, handle)
            else {
                continue;
            };
            let Some(actor) = world.vehicles.get(other) else {
                continue;
            };
            let on_ring = matches!(
                actor.it.get_travers().map(|step| step.kind),
                Some(TraverseKind::Turn(other_turn)) if other_turn.parent == turn.parent
            );
            if other <= id
                || !on_ring
                || actor.speed.0.abs() > PINCH_SPEED
                || (actor.trans.pos.z - vehicle.trans.pos.z).abs() > 0.65
            {
                continue;
            }
            let theirs = body(
                actor.trans.pos,
                actor.trans.dir,
                actor.vehicle.kind.width() * 0.5 - VEHICLE_BODY_RADIUS,
            );
            let apart = position - vehicle.trans.pos.xy();
            if mine.distance(&theirs) < 2.0 * VEHICLE_BODY_RADIUS + PINCH_MARGIN
                && apart.dot(vehicle.trans.dir.xy()) > 0.0
                && (-apart).dot(actor.trans.dir.xy()) > 0.0
            {
                holds.released.entry(id).or_default().push(handle);
            }
        }
    }
    for &(id, vehicle, turn, my_handle) in &on_turns {
        let half = vehicle.vehicle.kind.width() * 0.5;
        let braking = vehicle.speed.0.powi(2) / (2.0 * vehicle.vehicle.kind.deceleration());
        let staging_space = 2.0 * half + GAP;
        let approaching = RingEntry::approaching(
            map,
            &vehicle.it,
            &vehicle.trans,
            half - VEHICLE_BODY_RADIUS,
            braking + staging_space + 1.0 + CROSSING_LOOKAHEAD,
        )
        .map(|entry| RingEntry {
            waited: admission.vehicle_wait(id, tick),
            ..entry
        });
        // An entering driver whose nose is on the ring can no longer be held
        // back, but the ring traffic still gives way to it until it has merged.
        let Some((merge, entry)) = (match &approaching {
            Some(entry) => Some((entry.merge, Some(entry))),
            None => RingEntry::merging(map, &vehicle.it, vehicle.trans.pos, half + MERGE_TAIL)
                .map(|merge| (merge, None)),
        }) else {
            continue;
        };
        let at_merge =
            entry.is_some_and(|entry| entry.distance_to_hold <= braking + staging_space + 1.0);
        let port = merge.xy();
        let own = PathSampler::new(
            vehicle.trans.pos,
            vehicle.trans.dir.xy(),
            vehicle.it.local_path(),
            Some(merge),
        );
        // How far the driver still is from the port, or how far past it.
        let port_distance = own
            .landmark
            .unwrap_or_else(|| -merge.xy().distance(vehicle.trans.pos.xy()));
        let accel = vehicle.vehicle.kind.acceleration();
        let mut closest = None;
        let mut edge_hold = None;
        let edge = entry.is_none().then(|| {
            RingEntry::distance_to_edge(
                map,
                &vehicle.it,
                &vehicle.trans,
                half - VEHICLE_BODY_RADIUS,
            )
        });
        let mut yields = Vec::new();
        for (handle, _) in grid.query_around(port, 35.0) {
            let ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(other)) =
                grid.collider_owner(world, handle)
            else {
                continue;
            };
            if other == id || holds.released(id).contains(&handle) {
                continue;
            }
            let actor = &world.vehicles[other];
            let Some(other_step) = actor.it.get_travers() else {
                continue;
            };
            if !matches!(other_step.kind, TraverseKind::Turn(other_turn) if other_turn.parent == turn.parent)
            {
                continue;
            }
            let other_half = actor.vehicle.kind.width() * 0.5;
            if let Some(other_entry) = RingEntry::approaching(
                map,
                &actor.it,
                &actor.trans,
                other_half - VEHICLE_BODY_RADIUS,
                f32::INFINITY,
            )
            .map(|entry| RingEntry {
                waited: admission.vehicle_wait(other, tick),
                ..entry
            }) {
                let Some(entry) = entry else {
                    continue;
                };
                // Only one driver from the converging entry lanes can use the port.
                if !at_merge
                    || matches!(other_step.kind, TraverseKind::Turn(other_turn) if other_turn.src == turn.src)
                    || !other_entry.port.is_close(entry.port, 2.8)
                    || merge_order(&other_entry, other) >= merge_order(entry, id)
                {
                    continue;
                }
                let distance = entry.distance_to_hold.min(staging_clearance(
                    &vehicle.it,
                    &vehicle.trans,
                    half,
                    &actor.it,
                    &actor.trans,
                    other_entry.distance_to_port,
                    staging_space,
                ));
                if closest.is_none_or(|(previous, _)| distance < previous) {
                    closest = Some((distance, handle));
                }
                continue;
            }
            if let Some(entry) = entry {
                // Ring traffic has priority over our entry, also where its exit
                // runs head-on along the lane we would otherwise stop in.
                if let Some((mine, theirs)) = path_crossing(
                    &vehicle.it,
                    &vehicle.trans,
                    half - VEHICLE_BODY_RADIUS,
                    &actor.it,
                    actor.trans.pos,
                    entry.distance_to_hold,
                    2.0 * VEHICLE_BODY_RADIUS + GAP,
                ) {
                    // A nose already inside the clearance is committed to the crossing.
                    let hold = (mine - 0.15).max(0.0);
                    if mine > 0.0
                        && theirs <= actor.speed.0.max(CROSSING_MIN_SPEED) * CROSSING_HORIZON
                        && closest.is_none_or(|(previous, _)| hold < previous)
                    {
                        closest = Some((hold, handle));
                    }
                }
                if !at_merge {
                    continue;
                }
            }
            // Two drivers past their hold lines and not yet on the ring each take
            // the other for ring traffic. The one in front of the other goes
            // first, else the one nearer the ring.
            let mut other_first = false;
            if entry.is_none()
                && RingEntry::merging(map, &actor.it, actor.trans.pos, other_half + MERGE_TAIL)
                    .is_some()
            {
                let apart = actor.trans.pos.xy() - vehicle.trans.pos.xy();
                let i_follow = apart.dot(vehicle.trans.dir.xy()) > 0.0;
                let they_follow = (-apart).dot(actor.trans.dir.xy()) > 0.0;
                let nearness = |edge: Option<f32>, id| {
                    (ordered_float::OrderedFloat(edge.unwrap_or(0.0)), id)
                };
                let theirs = RingEntry::distance_to_edge(
                    map,
                    &actor.it,
                    &actor.trans,
                    other_half - VEHICLE_BODY_RADIUS,
                );
                let first = if i_follow == they_follow {
                    nearness(edge.flatten(), id) < nearness(theirs, other)
                } else {
                    they_follow
                };
                if first {
                    continue;
                }
                other_first = true;
            }
            let route = routes.entry(other).or_insert_with(|| {
                PathSampler::new(
                    actor.trans.pos,
                    actor.trans.dir.xy(),
                    actor.it.local_path(),
                    None,
                )
            });
            let outcome = merge_outcome(
                &Mover {
                    path: &own,
                    speed: vehicle.speed.0,
                    accel,
                    top_speed: cruising_speed(&vehicle.vehicle),
                    body: half - VEHICLE_BODY_RADIUS,
                    room: f32::INFINITY,
                },
                port_distance,
                &Mover {
                    path: route,
                    speed: actor.speed.0,
                    accel: actor.vehicle.kind.acceleration(),
                    top_speed: cruising_speed(&actor.vehicle),
                    body: other_half - VEHICLE_BODY_RADIUS,
                    room: ring_room(world, grid, route, other, id, actor, turn.parent),
                },
            );
            let Merge::Conflict { travel, ahead } = outcome else {
                continue;
            };
            // A standing ring driver already touching the entrant from behind is
            // held by the entrant as its leader. Holding the entrant for it as
            // well would lock the pair for ever.
            if !ahead && travel <= 0.0 && actor.speed.0.abs() <= RING_STANDING {
                continue;
            }
            let room = travel - YIELD_MARGIN;
            let can_stop = room >= actor.speed.0.max(0.0).powi(2) / (2.0 * YIELD_BRAKING);
            match entry {
                // An entering driver that can still wait does, for a ring driver
                // in its way or one that cannot be asked to hold back.
                Some(entry) if ahead || !can_stop || other_first => {
                    if closest.is_none_or(|(previous, _)| entry.distance_to_hold < previous) {
                        closest = Some((entry.distance_to_hold, handle));
                    }
                }
                // One that is past its hold line waits at the edge of the ring if
                // it can, rather than drive into the ring driver's way.
                None if (ahead || !can_stop || other_first) && edge.flatten().is_some() => {
                    let edge = edge.flatten().unwrap_or_default();
                    if edge_hold.is_none_or(|(previous, _)| edge < previous) {
                        edge_hold = Some((edge, handle));
                    }
                }
                _ if can_stop => yields.push((other, room)),
                _ => {}
            }
        }
        if let Some(limit) = edge_hold {
            holds.edges.insert(id, limit);
        }
        if let Some(limit) = closest {
            holds.entries.insert(id, limit);
        } else if edge_hold.is_none() {
            for (other, distance) in yields {
                let hold = holds.ring.entry(other).or_insert((distance, my_handle));
                if distance < hold.0 {
                    *hold = (distance, my_handle);
                }
            }
        }
    }
    holds
}

fn apply_ring_caps(
    merge_limits: &RoundaboutHolds,
    id: VehicleID,
    area: RoundaboutArea,
    vehicle: &Vehicle,
    speed: &mut Speed,
) -> Option<QueueHoldReason> {
    if !matches!(area, RoundaboutArea::Ring(_)) {
        return None;
    }
    let mut hold = None;
    let deceleration = vehicle.kind.deceleration();
    if let Some((cap, blocker)) = merge_limits.entry_cap(id, deceleration) {
        if speed.0 > cap {
            speed.0 = cap;
            hold = Some(QueueHoldReason::Conflict(Some(blocker)));
        }
    }
    // Ring traffic asked to give way, and a driver kept off the ring after
    // its hold line, stop as the hold line does.
    if let Some((cap, blocker)) = merge_limits.ring_cap(id, deceleration) {
        if speed.0 > cap {
            speed.0 = cap;
            hold = Some(QueueHoldReason::Conflict(Some(blocker)));
        }
    }
    hold
}

pub fn vehicle_decision_system(world: &mut World, resources: &mut Resources) {
    profiling::scope!("transportation::vehicle_decision_system");
    let map = &*resources.read::<Map>();
    let time = &*resources.read::<GameTime>();
    let grid = &*resources.read::<TransportGrid>();
    let registry = resources.read::<ClaimRegistry>();
    let claims = registry.read().unwrap();
    let tram = resources.read::<crate::map_dynamic::transit::TramTransit>();
    let tram_sweeps = tram.grants.sweeps(map);
    let driveways = resources.read::<super::DrivewayTraffic>();
    let crossing_tick = crate::map_dynamic::transit::elapsed_ticks(resources).0;
    let sweeps = claims.has_sweeps();
    let timing = sweeps && resources.read::<FireWorkTiming>().enabled;
    let mut elapsed = Duration::ZERO;
    let mut diagnostics = resources.write::<QueueDiagnostics>();
    let observing = diagnostics.observing();
    let tick = if observing {
        let tick = crate::map_dynamic::transit::elapsed_ticks(resources).0;
        diagnostics.begin_step(map, tick);
        tick
    } else {
        0
    };

    let admission = resources.read::<junction_admission::JunctionAdmission>();
    let merge_limits = roundabout_merge_limits(
        world,
        map,
        grid,
        &admission,
        crate::map_dynamic::transit::elapsed_ticks(resources).0,
    );
    drop(admission);
    let roundabouts = RoundaboutAreas::new(map);
    world
        .vehicles
        .edit_vehicle_colliders(|id, it, trans, speed, vehicle, collider| {
            if (sweeps || !tram_sweeps.is_empty())
                && !parking_step_clear(
                    &claims,
                    &tram_sweeps,
                    map,
                    id,
                    trans,
                    vehicle,
                    0.0,
                    timing.then_some(&mut elapsed),
                )
            {
                speed.0 = 0.0;
                return;
            }
            let traversal = observing.then(|| it.get_travers().copied()).flatten();
            let area = roundabouts.at(it, trans.pos);
            let watched = observing && diagnostics.watches(traversal);
            let tram_owns_approach = matches!(vehicle.kind, VehicleKind::Tram)
                && super::tram_grant::approaching_turn(it)
                    .is_some_and(|turn| tram.grants.admits_tram(Some(id), turn));
            let mut hold = if watched {
                vehicle_decision_traced::<true>(
                    map,
                    time,
                    grid,
                    id,
                    it,
                    trans,
                    speed,
                    vehicle,
                    &collider,
                    area,
                    merge_limits.released(id),
                    tram_owns_approach,
                )
            } else {
                vehicle_decision_traced::<false>(
                    map,
                    time,
                    grid,
                    id,
                    it,
                    trans,
                    speed,
                    vehicle,
                    &collider,
                    area,
                    merge_limits.released(id),
                    tram_owns_approach,
                );
                None
            };
            // INT-B (tram-tre): grant speed caps and Grant holds. The callback has no
            // VehicleEnt, so road_speed_cap takes the entity parts directly.
            if !tram_sweeps.is_empty() || matches!(vehicle.kind, VehicleKind::Tram) {
                let body = grid.body(collider.0, grid.get(collider.0).unwrap().1);
                if let Some(cap) = super::tram_grant::road_speed_cap(
                    map,
                    &tram.grants,
                    &tram_sweeps,
                    id,
                    vehicle.kind,
                    it,
                    trans,
                    speed.0,
                    body,
                ) {
                    if speed.0 > cap {
                        speed.0 = cap;
                        hold = Some(QueueHoldReason::Grant);
                    }
                }
            }
            if matches!(vehicle.kind, VehicleKind::Tram) {
                let body = grid.body(collider.0, grid.get(collider.0).unwrap().1);
                if let Some(cap) = driveways.tram_crossing_speed(
                    map,
                    it,
                    trans.pos,
                    body,
                    speed.0,
                    crossing_tick,
                    tram_sweeps.active_sweep(id),
                ) {
                    if speed.0 > cap {
                        speed.0 = cap;
                        hold = Some(QueueHoldReason::Grant);
                    }
                }
            }
            if let Some(reason) = apply_ring_caps(&merge_limits, id, area, vehicle, speed) {
                hold = Some(reason);
            }
            if let Some(reason) = hold.filter(|_| watched) {
                diagnostics.record_hold(id, traversal, tick, reason);
            }
        });
    if timing {
        resources.write::<FireWorkTiming>().movement += elapsed;
    }
}

/// Pooled vehicle decisions. Diagnostics and fire sweeps use the serial pass
/// to write shared state. Tram decisions also stay serial since an approach
/// may need grant-dependent braking even before it has a sweep.
pub(crate) fn vehicle_decision_kernel(
    world: &mut World,
    resources: &mut Resources,
    kernel: KernelCtx<'_>,
) -> KernelRun {
    let KernelCtx::Pool(_) = kernel else {
        vehicle_decision_system(world, resources);
        return KernelRun::serial(world.vehicles.active_len(VehicleWork::Collider));
    };
    let tram_work = resources.read::<TransportGrid>().trams != 0 || {
        let map = resources.read::<Map>();
        !resources
            .read::<crate::map_dynamic::transit::TramTransit>()
            .grants
            .sweeps(&map)
            .is_empty()
    };
    if resources
        .read::<ClaimRegistry>()
        .read()
        .unwrap()
        .has_sweeps()
        || resources.read::<QueueDiagnostics>().observing()
        || tram_work
    {
        vehicle_decision_system(world, resources);
        return KernelRun::serial(world.vehicles.active_len(VehicleWork::Collider));
    }
    profiling::scope!("transportation::vehicle_decision_system");
    let map = &*resources.read::<Map>();
    let time = &*resources.read::<GameTime>();
    let grid = &*resources.read::<TransportGrid>();
    let admission = resources.read::<junction_admission::JunctionAdmission>();
    let merge_limits = roundabout_merge_limits(
        world,
        map,
        grid,
        &admission,
        crate::map_dynamic::transit::elapsed_ticks(resources).0,
    );
    drop(admission);
    let roundabouts = RoundaboutAreas::new(map);
    world.vehicles.edit_vehicle_colliders_in_pool(
        kernel,
        |id, it, trans, speed, vehicle, collider| {
            let area = roundabouts.at(it, trans.pos);
            vehicle_decision_traced::<false>(
                map,
                time,
                grid,
                id,
                it,
                trans,
                speed,
                vehicle,
                &collider,
                area,
                merge_limits.released(id),
                false,
            );
            apply_ring_caps(&merge_limits, id, area, vehicle, speed);
        },
    )
}

pub fn vehicle_decision(
    map: &Map,
    time: &GameTime,
    cow: &TransportGrid,
    me: VehicleID,
    it: &mut Itinerary,
    trans: &mut Transform,
    kin: &mut Speed,
    vehicle: &mut Vehicle,
    collider: &Transporter,
) {
    let area = RoundaboutArea::at(map, it, trans.pos);
    vehicle_decision_traced::<false>(
        map,
        time,
        cow,
        me,
        it,
        trans,
        kin,
        vehicle,
        collider,
        area,
        &[],
        false,
    );
}

fn vehicle_decision_traced<const OBSERVE: bool>(
    map: &Map,
    time: &GameTime,
    grid: &TransportGrid,
    id: VehicleID,
    it: &Itinerary,
    trans: &mut Transform,
    speed: &mut Speed,
    vehicle: &mut Vehicle,
    collider: &Transporter,
    area: RoundaboutArea,
    released: &[GridHandle],
    tram_owns_approach: bool,
) -> Option<QueueHoldReason> {
    let (_, own_state) = grid.get(collider.0).expect("Handle not in transport grid");
    let ((desired_speed, desired_dir), reason) = if matches!(
        vehicle.state,
        VehicleState::Driving | VehicleState::Panicking(_) | VehicleState::ReturningToDepot { .. }
    ) {
        let danger_length =
            (own_state.speed.powi(2) / (2.0 * vehicle.kind.deceleration())).min(100.0);
        calc_decision_traced(
            id,
            vehicle,
            map,
            time,
            trans,
            own_state,
            grid.body(collider.0, own_state),
            it,
            area,
            grid.query_around(
                trans.pos.xy(),
                grid.road_query_radius(danger_length, own_state),
            ),
            |handle| {
                let state = grid.get(handle).expect("Handle not in transport grid").1;
                (
                    (OBSERVE || !released.is_empty()).then_some(handle),
                    state,
                    grid.body(handle, state),
                )
            },
            released,
            tram_owns_approach,
        )
    } else {
        ((0.0, Vec3::ZERO), None)
    };

    physics(
        trans,
        speed,
        vehicle,
        own_state,
        map,
        desired_speed,
        desired_dir,
    );
    reason
}

pub fn vehicle_state_update_system(world: &mut World, resources: &mut Resources) {
    profiling::scope!("transportation::vehicle_state_update_system");
    super::DrivewayTraffic::update(world, resources);
    let buffer = &*resources.read::<ParCommandBuffer<VehicleEnt>>();
    let map = &*resources.read::<Map>();
    let registry = resources.read::<ClaimRegistry>();
    let claims = registry.read().unwrap();
    let tram = resources.read::<crate::map_dynamic::transit::TramTransit>();
    let tram_sweeps = tram.grants.sweeps(map);
    let sweeps = claims.has_sweeps();
    let timing = sweeps && resources.read::<FireWorkTiming>().enabled;
    let mut elapsed = Duration::ZERO;
    let validation = &mut world.parking_validation;
    let revision = (map.identity(), map.parking.revision());
    let changed = validation.revision.replace(revision) != Some(revision);

    let recently_parked = &mut validation.recently_parked;
    if !changed {
        for ent in recently_parked.drain(..) {
            let Some(v) = world.vehicles.get_mut(ent) else {
                continue;
            };
            if matches!(v.vehicle.state, VehicleState::Parked(_)) {
                vehicle_state_update(
                    buffer,
                    map,
                    ent,
                    &mut v.vehicle,
                    &mut v.trans,
                    &mut v.speed,
                    &mut v.collider,
                );
            }
        }
    }
    recently_parked.clear();

    let mut step = |ent: VehicleID, v: &mut VehicleEnt| {
        if !changed && matches!(v.vehicle.state, VehicleState::Parked(_)) {
            return;
        }
        if let VehicleState::ReturningToDepot {
            spot,
            stopped_ticks,
        } = &mut v.vehicle.state
        {
            const MAX_STOPPED_TICKS: u16 = 1_000;
            *stopped_ticks = if v.speed.0.abs() < 0.2 {
                stopped_ticks.saturating_add(1)
            } else {
                0
            };
            if !spot.exists(&map.parking)
                || v.it.is_wait_for_reroute().is_some()
                || v.it.has_ended(0.0)
                || *stopped_ticks >= MAX_STOPPED_TICKS
            {
                buffer.exec_ent(ent, move |sim| {
                    crate::souls::lifecycle::finish_truck_return(sim, ent);
                });
            }
            return;
        }
        let was_parking = matches!(v.vehicle.state, VehicleState::RoadToPark(..));
        if was_parking
            && (sweeps || !tram_sweeps.is_empty())
            && !parking_step_clear(
                &claims,
                &tram_sweeps,
                map,
                ent,
                &v.trans,
                &v.vehicle,
                DELTA / TIME_TO_PARK,
                timing.then_some(&mut elapsed),
            )
        {
            return;
        }
        vehicle_state_update(
            buffer,
            map,
            ent,
            &mut v.vehicle,
            &mut v.trans,
            &mut v.speed,
            &mut v.collider,
        );
        if was_parking && matches!(v.vehicle.state, VehicleState::Parked(_)) {
            recently_parked.push(ent);
        }
    };
    if changed {
        world.vehicles.edit_each(|ent, v| step(ent, v));
    } else {
        world
            .vehicles
            .edit_active(VehicleWork::Parking, |ent, v| step(ent, v));
    }
    if timing {
        resources.write::<FireWorkTiming>().movement += elapsed;
    }
}

fn parking_step_clear(
    claims: &ServiceClaims,
    tram: &super::tram_grant::SweepIndex,
    map: &Map,
    id: VehicleID,
    trans: &Transform,
    vehicle: &Vehicle,
    advance: f32,
    elapsed: Option<&mut Duration>,
) -> bool {
    let VehicleState::RoadToPark(spline, progress, spot) = &vehicle.state else {
        return true;
    };
    let start = elapsed.as_ref().map(|_| Instant::now());
    let progress = *progress + advance;
    let next = if progress >= 1.0 {
        spot.get(&map.parking).map_or(spline.to, |spot| spot.trans.pos)
    } else {
        spline.get(progress)
    };
    let radius = vehicle.kind.width() * 0.5;
    let clear = !tram.along(trans.pos, next, radius).any(|(owner, state, sweep)| {
        *owner != id && sweep.blocks_step(*state, trans.pos, next, radius)
    }) && claims.sweep_allows(
        junction_admission::EntryOwner::Vehicle(id),
        trans.pos,
        next,
        radius,
    );
    if let Some((elapsed, start)) = elapsed.zip(start) {
        *elapsed += start.elapsed();
    }
    clear
}

#[derive(Default)]
pub(crate) struct ParkingValidation {
    revision: Option<(u64, u64)>,
    recently_parked: Vec<VehicleID>,
}

/// Decides whether a vehicle should change states, from parked to unparking to driving etc
pub fn vehicle_state_update(
    buf: &ParCommandBuffer<VehicleEnt>,
    map: &Map,
    ent: VehicleID,
    vehicle: &mut Vehicle,
    trans: &mut Transform,
    kin: &mut Speed,
    coll: &mut Option<Transporter>,
) {
    match vehicle.state {
        VehicleState::RoadToPark(_, ref mut t, _) => {
            // Vehicle is on rails when parking.
            *t += DELTA / TIME_TO_PARK;

            if *t >= 1.0 {
                let v = coll.take();
                if let Some(x) = v {
                    buf.exec_ent(ent, x.destroy());
                }
                kin.0 = 0.0;
                let spot = match std::mem::replace(&mut vehicle.state, VehicleState::Driving) {
                    VehicleState::RoadToPark(_, _, spot) => spot,
                    _ => unreachable!(),
                };
                vehicle.state = VehicleState::Parked(spot);
            }
        }
        VehicleState::Parked(ref spot) => {
            if let Some(p) = spot.get(&map.parking) {
                if p.trans != *trans {
                    *trans = p.trans;
                }
            } else {
                buf.exec_ent(ent, move |sim| crate::transportation::reanchor_parked(sim, ent));
            }
        }
        _ => {}
    }
}

/// Handles actually moving the vehicles around, including acceleration and other physics stuff.
fn physics(
    trans: &mut Transform,
    kin: &mut Speed,
    vehicle: &mut Vehicle,
    obj: &TransportState,
    map: &Map,
    desired_speed: f32,
    desired_dir: Vec3,
) {
    match vehicle.state {
        VehicleState::Parked(ref id) => {
            let spot = unwrap_ret!(id.get(&map.parking));
            *trans = spot.trans;
            return;
        }
        VehicleState::RoadToPark(spline, t, _) => {
            trans.pos = spline.get(t);
            trans.dir = spline.derivative(t).normalize();
            return;
        }
        _ => {}
    }

    let speed = obj.speed;
    let kind = vehicle.kind;

    let speed = speed
        + (desired_speed - speed).clamp(-DELTA * kind.deceleration(), DELTA * kind.acceleration());

    let max_ang_vel = (speed.abs() / kind.min_turning_radius()).clamp(0.0, 3.0);

    let approx_angle = trans.dir.distance(desired_dir);

    vehicle.ang_velocity += DELTA * kind.ang_acc();
    vehicle.ang_velocity = vehicle
        .ang_velocity
        .min(4.0 * approx_angle)
        .min(max_ang_vel);

    trans.dir = angle_lerpxy(trans.dir, desired_dir, vehicle.ang_velocity * DELTA);

    kin.0 = speed;
}

/// Decide the appropriate velocity and direction to aim for.
pub fn calc_decision<'a>(
    me: VehicleID,
    vehicle: &mut Vehicle,
    map: &Map,
    time: &GameTime,
    trans: &Transform,
    self_obj: &TransportState,
    it: &Itinerary,
    neighs: impl Iterator<Item = (Vec2, &'a TransportState)>,
) -> (f32, Vec3) {
    calc_decision_traced(
        me,
        vehicle,
        map,
        time,
        trans,
        self_obj,
        super::footprint_on_route(map, it, trans.pos, self_obj, None),
        it,
        RoundaboutArea::at(map, it, trans.pos),
        neighs.map(|(pos, state)| (state, pos)),
        |state| (None, state, super::footprint(state)),
        &[],
        false,
    )
    .0
}

fn calc_decision_traced<'a, N>(
    me: VehicleID,
    vehicle: &mut Vehicle,
    map: &Map,
    time: &GameTime,
    trans: &Transform,
    self_obj: &TransportState,
    own_body: super::Footprint,
    it: &Itinerary,
    area: RoundaboutArea,
    neighs: impl Iterator<Item = (N, Vec2)>,
    resolve: impl FnMut(N) -> (Option<GridHandle>, &'a TransportState, super::Footprint),
    released: &[GridHandle],
    tram_owns_approach: bool,
) -> ((f32, Vec3), Option<QueueHoldReason>) {
    let default_return = ((0.0, trans.dir), Some(QueueHoldReason::Unknown));
    if vehicle.wait_time > 0.0 {
        vehicle.wait_time -= DELTA;
        return default_return;
    }
    let Some(objective) = it.get_point() else {
        let reason = if it.is_wait_for_reroute().is_some() {
            QueueHoldReason::NoRoute
        } else {
            QueueHoldReason::Unknown
        };
        return ((0.0, trans.dir), Some(reason));
    };

    let speed = self_obj.speed;
    let time_to_stop = speed / vehicle.kind.deceleration();
    let stop_dist = time_to_stop * speed * 0.5;

    let controlled = junction_admission::controls_road_decision(map, it, trans.pos);
    if (controlled || matches!(vehicle.kind, VehicleKind::Tram))
        && matches!(vehicle.state, VehicleState::Panicking(_))
    {
        vehicle.state = VehicleState::Driving;
        vehicle.flag = 0;
    }
    let roundabout = area.contains(trans.pos);
    let stopped_gap = if roundabout {
        GAP
    } else {
        STOPPED_BLOCK_DISTANCE
    };
    let stopping_threshold = 0.8 + stop_dist;
    let (front_dist, flag, blocker) = calc_front_dist(
        vehicle,
        map,
        trans,
        self_obj,
        own_body,
        it,
        area,
        neighs,
        resolve,
        stopping_threshold.min(stopped_gap),
        released,
    );

    let position = trans.pos;
    let dir_to_pos = unwrap_or!(
        (objective - position).try_normalize(),
        return default_return
    );

    if let VehicleState::Panicking(since) = vehicle.state {
        // Gridlock recovery is agent physics: 20 real seconds.
        if since.elapsed(time).0 .0 > 20 * TICKS_PER_REALTIME_SECOND {
            vehicle.state = VehicleState::Driving;
        }
    } else if speed.abs() < STOPPED_SPEED && front_dist < stopped_gap {
        let me_u64: u64 = me.data().as_ffi();
        if !controlled
            && !matches!(vehicle.kind, VehicleKind::Tram)
            && me_u64 == flag
            && matches!(vehicle.state, VehicleState::Driving)
        {
            vehicle.state = VehicleState::Panicking(time.instant());
            log::info!("gridlock!")
        }
        vehicle.flag = if vehicle.flag | flag == 0 {
            me_u64
        } else {
            flag
        };
        if !roundabout {
            vehicle.wait_time = (position.x * 1000.0).fract().abs() * 0.5;
        }
        return ((0.0, trans.dir), Some(blocker));
    } else {
        // Stop at 80 cm of object in front
        if front_dist < stopping_threshold {
            return ((0.0, dir_to_pos), Some(blocker));
        }
    }

    vehicle.flag = 0;

    if let Some(term_pos) = it.get_terminal() {
        if term_pos.is_close(position, stop_dist) {
            return ((0.0, dir_to_pos), None);
        }
    }

    let mut speed = 9.0;

    if let Some(Traversable {
        kind: TraverseKind::Lane(l_id),
        ..
    }) = it.get_travers()
    {
        if let Some(l) = map.lanes().get(*l_id) {
            speed = l.speed_limit;
            if !controlled && !tram_owns_approach {
                #[cfg(feature = "junction-work")]
                if super::junction_work::watches(Some(l.dst)) {
                    super::junction_work::record(|work| work.entry_decisions += 1);
                }
                let light = l.control_point();

                match l.control.get_behavior(time.seconds) {
                    TrafficBehavior::RED | TrafficBehavior::ORANGE => {
                        if light.is_close(
                            position,
                            OBJECTIVE_OK_DIST * 1.05
                                + 2.0
                                + stop_dist
                                + (if matches!(vehicle.kind, VehicleKind::Tram) {
                                    self_obj.radius
                                } else {
                                    vehicle.kind.width() * 0.5
                                } - OBJECTIVE_OK_DIST)
                                    .max(0.0),
                        ) {
                            return ((0.0, dir_to_pos), Some(QueueHoldReason::Signal));
                        }
                    }
                    TrafficBehavior::STOP => {
                        if light.is_close_signed(position, stop_dist)
                            && !light.is_close(position, 1.0)
                        {
                            return ((0.0, dir_to_pos), Some(QueueHoldReason::StopDwell));
                        }
                    }
                    TrafficBehavior::GREEN => {
                        if light.is_close(position, stop_dist * 0.4) {
                            return ((0.0, dir_to_pos), Some(QueueHoldReason::Unknown));
                        }
                    }
                }
            }
        }
    }

    // Not facing the objective
    if dir_to_pos.dot(trans.dir) < 0.8 {
        return ((6.0, dir_to_pos), None);
    }

    (
        (
            vehicle.kind.speed_factor() * vehicle.max_speed_multiplier * speed,
            dir_to_pos,
        ),
        None,
    )
}

const ROUNDABOUT_ARM_REACH: f32 = 24.0;
/// How far two vehicle bodies may sink into each other where they pass.
pub(crate) const BODY_OVERLAP_TOLERANCE: f32 = 0.25;
// Heading dot product below which two vehicles drive in opposite directions.
const OPPOSED_HEADING: f32 = -0.5;
// How far before the ring an entering driver already yields to ring traffic.
const CROSSING_LOOKAHEAD: f32 = 24.0;
// An entering driver yields to ring traffic that reaches its path within this time.
const CROSSING_HORIZON: f32 = 3.0;
const CROSSING_MIN_SPEED: f32 = 2.0;
// How far from the circulating lane's centre an entering nose stays out of
// the way of the traffic on it.
const RING_EDGE: f32 = 2.0 * VEHICLE_BODY_RADIUS + GAP;

/// The distance from the centre of a ring of `radius` at which an entering
/// driver's nose waits: clear of the circulating lane's path, and of the ends of
/// the longest bodies, which swing out of it round the curve.
fn ring_edge(radius: f32) -> f32 {
    let half = VehicleKind::Bus.width() * 0.5 - VEHICLE_BODY_RADIUS;
    radius + RING_EDGE + half * half / (2.0 * radius)
}
// How far beyond the circulating lane's centre an entering driver's nose stops.
const RING_HOLD_LINE: f32 = 4.6;
// A driver this close to its hold line is waiting at it.
const MERGE_WAITING: f32 = 0.5;
// Noses this close to each other's distance from the hold line are level: the driver that has
// waited longer goes first.
const MERGE_LEVEL: f32 = 0.75;
// A ring driver this slow is standing.
const RING_STANDING: f32 = 1.0;
// How far ahead of a ring driver the traffic that can hold it up is looked for.
const RING_LOOKAHEAD: f32 = 20.0;
// How far ahead, in seconds, an entering driver looks for ring traffic.
const MERGE_HORIZON: f32 = 6.0;
const MERGE_STEP: f32 = 0.1;
// Speed a driver aims for on the ring, before its kind and temper.
const RING_SPEED: f32 = 9.0;
// How close two bodies may come while one merges in front of the other.
const MERGE_CLEARANCE: f32 = 2.0 * VEHICLE_BODY_RADIUS + GAP * 0.5;
// How far past its port an entering body is looked after.
const MERGE_TAIL: f32 = 3.0;
// The braking an entering driver counts on from the ring traffic it merges in
// front of, and what that traffic is asked to hold to.
const YIELD_BRAKING: f32 = 5.0;
const YIELD_MARGIN: f32 = 1.0;
const YIELD_CAP_BRAKING: f32 = 4.0;
// How much further than the bodies' reach a driver keeps from a vehicle that stands.
const STOPPED_CLEARANCE: f32 = 0.2;
// How far round a stopped driver the bodies pinched against it are looked for.
const PINCH_REACH: f32 = 12.0;
// Bodies this close beyond touching, facing each other, are pinched: their
// swept paths block each other too.
const PINCH_MARGIN: f32 = 1.0;
// Two bodies are only locked against each other while both stand, rather than
// creep, so only then may the one with the lower ID drive on through the other.
const PINCH_SPEED: f32 = STOPPED_SPEED;
// Fastest a vehicle may pull free of a body that already touches its own.
const CLEAR_SPEED: f32 = 1.6;
// Only a vehicle this close to the line of the heading is followed in its lane,
// rather than passed alongside, so only it is given room for the swing of the
// bodies round the ring.
const SWING_LANE: f32 = 1.5;
// A vehicle on an arm only counts as in the way of the path ahead when it lies
// within this cosine of the heading, rather than alongside.
const ARM_PATH_COS: f32 = 0.5;
// How far ahead of itself it checks that it is not closing in.
const CLEAR_LOOKAHEAD: f32 = 0.08;

#[derive(Clone, Copy)]
enum RoundaboutArea {
    Ordinary,
    Ring(RoundaboutGeometry),
    Arm {
        start: Vec3,
        end: Vec3,
        near_start: bool,
        near_end: bool,
    },
}

#[derive(Default)]
struct RoundaboutAreas {
    arms: FastMap<LaneID, RoundaboutArea>,
    rings: FastMap<IntersectionID, RoundaboutGeometry>,
}

impl RoundaboutAreas {
    fn new(map: &Map) -> Self {
        let mut areas = Self::default();
        for junction in map
            .configured_junctions()
            .filter(|&junction| map.is_yield_roundabout(junction))
        {
            let Some(intersection) = map.get(junction) else {
                continue;
            };
            let Some(ring) = intersection.roundabout_geometry() else {
                continue;
            };
            areas.rings.insert(junction, ring);
            for &road in &intersection.roads {
                let Some(road) = map.get(road) else { continue };
                for (id, _) in road.lanes_iter() {
                    let Some(lane) = map.get(id) else { continue };
                    areas.arms.insert(
                        id,
                        RoundaboutArea::Arm {
                            start: lane.points.first(),
                            end: lane.points.last(),
                            near_start: map.is_yield_roundabout(lane.src),
                            near_end: map.is_yield_roundabout(lane.dst),
                        },
                    );
                }
            }
        }
        areas
    }

    #[inline]
    fn at(&self, itinerary: &Itinerary, position: Vec3) -> RoundaboutArea {
        match itinerary.get_travers().map(|step| step.kind) {
            Some(TraverseKind::Turn(turn)) => self
                .rings
                .get(&turn.parent)
                .copied()
                .map_or(RoundaboutArea::Ordinary, RoundaboutArea::Ring),
            Some(TraverseKind::Lane(lane)) => self
                .arms
                .get(&lane)
                .copied()
                .map_or(RoundaboutArea::Ordinary, |area| area.near(position)),
            None => RoundaboutArea::Ordinary,
        }
    }
}

impl RoundaboutArea {
    fn at(map: &Map, itinerary: &Itinerary, position: Vec3) -> Self {
        let Some(step) = itinerary.get_travers() else {
            return Self::Ordinary;
        };
        if !map.needs_junction_entry_checks() {
            return Self::Ordinary;
        }
        match step.kind {
            TraverseKind::Turn(turn) if map.is_yield_roundabout(turn.parent) => map
                .get(turn.parent)
                .and_then(|junction| junction.roundabout_geometry())
                .map_or(Self::Ordinary, Self::Ring),
            TraverseKind::Lane(id) => {
                let Some(lane) = map.get(id) else {
                    return Self::Ordinary;
                };
                let start = lane.points.first();
                let end = lane.points.last();
                let near_start = start.is_close(position, ROUNDABOUT_ARM_REACH)
                    && map.is_yield_roundabout(lane.src);
                let near_end = end.is_close(position, ROUNDABOUT_ARM_REACH)
                    && map.is_yield_roundabout(lane.dst);
                if near_start || near_end {
                    Self::Arm {
                        start,
                        end,
                        near_start,
                        near_end,
                    }
                } else {
                    Self::Ordinary
                }
            }
            _ => Self::Ordinary,
        }
    }

    fn near(self, position: Vec3) -> Self {
        let Self::Arm {
            start,
            end,
            near_start,
            near_end,
        } = self
        else {
            return self;
        };
        let near_start = near_start && start.is_close(position, ROUNDABOUT_ARM_REACH);
        let near_end = near_end && end.is_close(position, ROUNDABOUT_ARM_REACH);
        if near_start || near_end {
            Self::Arm {
                start,
                end,
                near_start,
                near_end,
            }
        } else {
            Self::Ordinary
        }
    }

    // The encounter can be at the far end of a short outbound lane.
    fn contains(self, position: Vec3) -> bool {
        match self {
            Self::Ordinary => false,
            Self::Ring(_) => true,
            Self::Arm {
                start,
                end,
                near_start,
                near_end,
            } => {
                let from_start = position.distance2(start);
                let from_end = position.distance2(end);
                if from_start < from_end {
                    near_start && from_start < ROUNDABOUT_ARM_REACH.powi(2)
                } else {
                    near_end && from_end < ROUNDABOUT_ARM_REACH.powi(2)
                }
            }
        }
    }
}

struct RingEntry {
    center: Vec3,
    port: Vec2,
    /// Where the entry joins the circulating lane.
    merge: Vec3,
    distance_to_hold: f32,
    distance_to_port: f32,
    /// Ticks the driver has been eligible to enter, by the wait clock the saved
    /// junction admission carries; zero when it keeps none.
    waited: u64,
}

impl RingEntry {
    /// The point where this driver joins the circulating lane, for a driver that
    /// is on its way in, or that has just merged and still has its tail across
    /// the ring lane (within `tail` of the point).
    fn merging(map: &Map, it: &Itinerary, position: Vec3, tail: f32) -> Option<Vec3> {
        let TraverseKind::Turn(id) = it.get_travers()?.kind else {
            return None;
        };
        let intersection = map.get(id.parent)?;
        let ring = intersection.roundabout_geometry()?;
        let turn = intersection.raw_turn(id)?;
        let merge = turn.points.as_slice()[junction_admission::roundabout_merge_index(turn, ring)];
        // The arc join disappears from the itinerary once the driver has merged.
        (it.local_path().contains(&merge) || merge.xy().is_close(position.xy(), tail))
            .then_some(merge)
    }

    fn approaching(
        map: &Map,
        it: &Itinerary,
        trans: &Transform,
        bumper: f32,
        reach: f32,
    ) -> Option<Self> {
        let TraverseKind::Turn(id) = it.get_travers()?.kind else {
            return None;
        };
        let intersection = map.get(id.parent)?;
        let ring = intersection.roundabout_geometry()?;
        let keep_clear = ring.radius + RING_HOLD_LINE;
        let nose = trans.pos + trans.dir * bumper;
        if nose.xy().distance(ring.center.xy()) < keep_clear - 0.03 {
            return None;
        }
        let turn = intersection.raw_turn(id)?;
        let merge = turn.points.as_slice()[junction_admission::roundabout_merge_index(turn, ring)];
        let path = it.local_path();
        // The arc join disappears from the itinerary once the driver has merged.
        if !path.contains(&merge) {
            return None;
        }
        let distance_to_hold = nose_distance_to_radius(
            ring.center,
            path,
            trans.pos,
            bumper,
            keep_clear,
            reach,
            Some(merge),
        )?;
        Some(Self {
            center: ring.center,
            port: merge.xy() - ring.center.xy(),
            merge,
            distance_to_hold,
            distance_to_port: merge.xy().distance(trans.pos.xy()),
            waited: 0,
        })
    }

    /// How far a driver whose nose is inside the hold line but not yet on the
    /// circulating lane still has to go before its nose reaches the lane's edge.
    fn distance_to_edge(map: &Map, it: &Itinerary, trans: &Transform, bumper: f32) -> Option<f32> {
        let TraverseKind::Turn(id) = it.get_travers()?.kind else {
            return None;
        };
        let ring = map.get(id.parent)?.roundabout_geometry()?;
        let edge = ring_edge(ring.radius);
        let nose = trans.pos + trans.dir * bumper;
        if nose.xy().distance(ring.center.xy()) < edge {
            return None;
        }
        nose_distance_to_radius(
            ring.center,
            it.local_path(),
            trans.pos,
            bumper,
            edge,
            f32::INFINITY,
            None,
        )
    }
}

/// How far along `path` the oriented nose first reaches the circle of `radius`
/// round `center`, if that is within `reach`; zero when it is inside already.
fn nose_distance_to_radius(
    center: Vec3,
    path: &[Vec3],
    position: Vec3,
    bumper: f32,
    radius: f32,
    reach: f32,
    stop: Option<Vec3>,
) -> Option<f32> {
    let mut distance = 0.0;
    let mut from = position;
    for &to in path.iter().rev() {
        let delta = to - from;
        let length = delta.mag();
        let Some(direction) = delta.try_normalize() else {
            continue;
        };
        let body = from + direction * bumper;
        let radial = body.xy() - center.xy();
        let tangent = direction.xy();
        // Find where the oriented nose first reaches the circulating
        // lane's clearance envelope along this straight piece.
        let along = radial.dot(tangent);
        let cross = along * along - tangent.mag2() * (radial.mag2() - radius * radius);
        if cross >= 0.0 {
            let entry = (-along - cross.sqrt()) / tangent.mag2();
            if entry <= length && (entry >= 0.0 || radial.mag() <= radius) {
                let found = (distance + entry.max(0.0) - 0.08).max(0.0);
                return (found <= reach).then_some(found);
            }
        }
        distance += length;
        if distance > reach || stop == Some(to) {
            break;
        }
        from = to;
    }
    None
}

/// How much of its own stopping distance a vehicle ahead gives the driver
/// behind it. Held back at the end of its turn, it can stop dead there, so a
/// leader only covers the distance it still has to go.
fn leader_credit(
    it: &Itinerary,
    vehicle: &Vehicle,
    position: Vec2,
    leader: &TransportState,
    cos_direction_angle: f32,
    ring: Option<RoundaboutGeometry>,
) -> f32 {
    let mut rolling =
        leader.speed.powi(2) * cos_direction_angle.max(0.0) / (2.0 * vehicle.kind.deceleration());
    // A leader that has not reached the circulating lane can be held back at its
    // edge at any moment, however fast it rolls: it only covers the way to it.
    if let Some(ring) = ring {
        let body = leader.radius - VEHICLE_BODY_RADIUS;
        let to_ring = position.distance(ring.center.xy());
        // Before its hold line the leader stops there, past it at the lane's edge.
        let line = ring.radius + RING_HOLD_LINE;
        let stop = if to_ring > line + body {
            line
        } else {
            ring_edge(ring.radius)
        };
        if to_ring > stop {
            rolling = rolling.min((to_ring - stop - body).max(0.0));
        }
    }
    let Some(end) = it.local_path().first() else {
        return rolling;
    };
    let to_end = end.xy() - position;
    if to_end.dot(leader.dir) > 0.0 {
        rolling.min((to_end.mag() - leader.radius).max(0.0))
    } else {
        rolling
    }
}

/// Bodies already closer than the clearance hold each other for ever when every
/// contact counts as a block. A vehicle creeping at walking pace may pull free of
/// the body it already touches, provided its next step does not push its own
/// body any closer to it. The other vehicle's predicted sweep never releases:
/// only bodies in contact now do.
fn can_clear_contact(
    it: &Itinerary,
    trans: &Transform,
    bumper: f32,
    speed: f32,
    other: Segment3,
    other_step: Vec2,
) -> bool {
    if speed > CLEAR_SPEED || (other.src.z - trans.pos.z).abs() > 0.65 {
        return false;
    }
    let body = trans.dir * bumper;
    let current = Segment3::new(trans.pos - body, trans.pos + body).flatten();
    let other = other.flatten();
    let gap = current.distance(&other);
    if gap > 2.0 * VEHICLE_BODY_RADIUS {
        return false;
    }
    let Some(step) = it
        .get_point()
        .and_then(|point| (point - trans.pos).try_normalize())
    else {
        return false;
    };
    // The step it is about to take, however slowly it creeps.
    let step = step.xy() * (speed * DELTA).max(CLEAR_LOOKAHEAD);
    let next = geom::Segment {
        src: current.src + step,
        dst: current.dst + step,
    };
    // Two bodies creeping towards each other must not both count as pulling free.
    let other_next = geom::Segment {
        src: other.src + other_step,
        dst: other.dst + other_step,
    };
    next.distance(&other_next) + 0.0001 >= gap
}

fn braking_path_conflicts(
    map: &Map,
    it: &Itinerary,
    trans: &Transform,
    bumper: f32,
    braking_distance: f32,
    obstacle: Segment3,
    clearance: f32,
) -> bool {
    const DECK_TOLERANCE: f32 = 0.65;
    const MAX_LOOKAHEAD_POINTS: usize = 256;
    let mut reach = braking_distance + bumper + GAP;
    let obstacle_xy = obstacle.flatten();
    let origin = trans.pos.xy();
    if !obstacle_xy
        .project(origin)
        .is_close(origin, reach.max(bumper) + clearance + 0.01)
    {
        return false;
    }
    let overlaps = |from: Vec3, to: Vec3| {
        let height = obstacle.src.z;
        from.z.min(to.z) <= height + DECK_TOLERANCE
            && from.z.max(to.z) >= height - DECK_TOLERANCE
            && segments_close(
                Segment3::new(from.xy().z0(), to.xy().z0()),
                Segment3::new(obstacle.src.xy().z0(), obstacle.dst.xy().z0()),
                clearance.powi(2),
            )
    };
    if overlaps(trans.pos, trans.pos + trans.dir * bumper) {
        return true;
    }

    let next = it
        .get_route()
        .and_then(|route| route.reversed_route.last())
        .and_then(|leg| Some((leg.dir, leg.raw_points(map)?.as_slice())));
    let next = next.into_iter().flat_map(|(direction, points)| {
        (0..points.len()).map(move |i| match direction {
            TraverseDirection::Forward => points[i],
            TraverseDirection::Backward => points[points.len() - 1 - i],
        })
    });
    let mut from = trans.pos;
    for (i, to) in it
        .local_path()
        .iter()
        .rev()
        .copied()
        .chain(next)
        .enumerate()
    {
        if i == MAX_LOOKAHEAD_POINTS {
            return true;
        }
        let offset = to - from;
        if overlaps(from, from + offset.cap_magnitude(reach)) {
            return true;
        }
        reach -= offset.mag();
        if reach <= 0.0 {
            break;
        }
        from = to;
    }
    false
}

/// Calculates the distance to the closest problematic object in front of the car.
/// It can be another car or a pedestrian, or it can be a potential collision point from a
/// car coming perpendicularly.
#[inline]
fn calc_front_dist<'a, N>(
    vehicle: &Vehicle,
    map: &Map,
    trans: &Transform,
    self_obj: &TransportState,
    own_body: super::Footprint,
    it: &Itinerary,
    area: RoundaboutArea,
    neighs: impl Iterator<Item = (N, Vec2)>,
    mut resolve: impl FnMut(N) -> (Option<GridHandle>, &'a TransportState, super::Footprint),
    cutoff: f32,
    released: &[GridHandle],
) -> (f32, u64, QueueHoldReason) {
    #[cfg(feature = "junction-work")]
    let neighs = {
        let junction = it.get_travers().and_then(|step| step.destination_intersection(map.lanes()));
        let measure = super::junction_work::watches(junction);
        neighs.inspect(move |_| {
            if measure {
                super::junction_work::record(|work| work.neighbour_candidates += 1);
            }
        })
    };
    if matches!(area, RoundaboutArea::Ordinary) {
        calc_front_dist_ordinary(
            vehicle, trans, self_obj, own_body, it, neighs, resolve, cutoff,
        )
    } else {
        calc_front_dist_at_roundabout(
            vehicle,
            map,
            trans,
            self_obj,
            it,
            area,
            neighs.map(|(neighbour, pos)| {
                let (handle, state, _) = resolve(neighbour);
                (handle, pos, state)
            }),
            cutoff,
            released,
        )
    }
}

#[inline]
fn calc_front_dist_ordinary<'a, N>(
    vehicle: &Vehicle,
    trans: &Transform,
    self_obj: &TransportState,
    own_body: super::Footprint,
    it: &Itinerary,
    neighs: impl Iterator<Item = (N, Vec2)>,
    mut resolve: impl FnMut(N) -> (Option<GridHandle>, &'a TransportState, super::Footprint),
    cutoff: f32,
) -> (f32, u64, QueueHoldReason) {
    let pos = trans.pos.xy();
    let dir = trans.dir.xy();
    let ray = Ray::new(pos - dir * vehicle.kind.width() * 0.5, dir);
    let speed = self_obj.speed;
    let on_lane = it.get_travers().is_some_and(|step| step.kind.is_lane());
    let cone_angle = 0.85 - 0.015 * speed.min(10.0);
    let lateral_limit = 3.0 + speed * 0.3;
    let radius = self_obj.radius;

    let mut closest = 50.0;
    let mut flag = 0;
    let mut blocker = QueueHoldReason::Unknown;
    for (neighbour, other_pos) in neighs {
        let towards = other_pos - pos;
        if towards.is_close(Vec2::ZERO, 1.0) && towards.x > 0.0 {
            continue;
        }
        let (towards_dir, distance) = unwrap_or!(towards.dir_dist(), continue);
        let angle = towards_dir.dot(dir);
        if angle < 0.0 {
            continue;
        }
        let (handle, other, theirs) = resolve(neighbour);
        if (other.height - trans.pos.z).abs() > 5.0 {
            continue;
        }
        let is_vehicle = other.group == TransportationGroup::Vehicles;
        if radius > super::tram_footprint::BUS_RADIUS
            || other.radius > super::tram_footprint::BUS_RADIUS
        {
            let mine = own_body;
            let travel = towards.dot(dir);
            let lateral_axis = dir.perpendicular();
            let beside = towards.dot(lateral_axis);
            let side = lateral_axis * beside.signum();
            let overlap = super::footprints_overlap((pos, mine), (other_pos, theirs));
            if overlap
                || (angle > cone_angle && beside.abs() < mine.extent(side) + theirs.extent(-side))
            {
                let clearance = if overlap {
                    0.0
                } else {
                    travel - mine.extent(dir) - theirs.extent(-dir)
                };
                if clearance < closest {
                    closest = clearance;
                    flag = other.flag;
                    blocker = front_hold_reason(handle, other.group);
                }
            }
            continue;
        }
        if angle > cone_angle
            && (!is_vehicle || other.dir.dot(dir) > 0.0)
            && (!on_lane || towards.perp_dot(dir).abs() < lateral_limit)
        {
            let clearance = distance - radius - other.radius - if is_vehicle { 0.0 } else { 1.0 };
            if clearance < closest {
                closest = clearance;
                flag = other.flag;
                blocker = front_hold_reason(handle, other.group);
            }
            if closest < cutoff {
                break;
            }
        } else if is_vehicle && rays_conflict(ray, other_pos, other, speed, radius) {
            let clearance = distance - radius - other.radius - 5.0;
            if clearance < closest {
                closest = clearance;
                flag = other.flag;
                blocker = QueueHoldReason::Conflict(handle);
            }
        }
    }
    (closest, flag, blocker)
}

#[inline]
fn front_hold_reason(handle: Option<GridHandle>, group: TransportationGroup) -> QueueHoldReason {
    match (handle, group) {
        (Some(handle), TransportationGroup::Vehicles) => QueueHoldReason::Leader(handle),
        (Some(handle), TransportationGroup::Pedestrians) => QueueHoldReason::Pedestrian(handle),
        _ => QueueHoldReason::Unknown,
    }
}

#[inline]
fn rays_conflict(
    ray: Ray,
    other_pos: Vec2,
    other: &TransportState,
    speed: f32,
    radius: f32,
) -> bool {
    if other.speed <= 0.01 {
        return false;
    }
    let other_ray = Ray::new(other_pos - other.radius * other.dir, other.dir);
    let Some((distance, other_distance)) = ray.both_dist_to_inter(&other_ray) else {
        return false;
    };
    if distance.max(other_distance) > 1000.0 {
        return false;
    }
    !(distance - speed.min(2.5) - radius < other_distance - other.speed.min(2.5) - other.radius)
}

fn calc_front_dist_at_roundabout<'a>(
    vehicle: &Vehicle,
    map: &Map,
    trans: &Transform,
    self_obj: &TransportState,
    it: &Itinerary,
    area: RoundaboutArea,
    mut neighs: impl Iterator<Item = (Option<GridHandle>, Vec2, &'a TransportState)>,
    cutoff: f32,
    released: &[GridHandle],
) -> (f32, u64, QueueHoldReason) {
    let position = trans.pos;
    let direction = trans.dir;
    let pos2 = position.xy();
    let dir2 = trans.dir.xy();

    let mut min_front_dist: f32 = 50.0;

    let my_ray = Ray {
        from: position.xy() - direction.xy() * vehicle.kind.width() * 0.5,
        dir: direction.xy(),
    };

    let my_radius = self_obj.radius;
    let speed = self_obj.speed;

    let on_lane = it.get_travers().map_or(false, |t| t.kind.is_lane());
    let mut flag = 0;
    let mut blocker = QueueHoldReason::Unknown;
    let ring = match area {
        RoundaboutArea::Ring(ring) => Some(ring),
        _ => None,
    };
    let circulating = ring.is_some();
    let on_arm = matches!(area, RoundaboutArea::Arm { .. });
    let braking_distance = speed.powi(2) / (2.0 * vehicle.kind.deceleration());
    let bumper = my_radius - VEHICLE_BODY_RADIUS;
    // Collision avoidance
    let early = neighs.try_for_each(|(handle, his_pos, nei_physics_obj)| {
        if (nei_physics_obj.height - position.z).abs() > 5.0
            || handle.is_some_and(|handle| released.contains(&handle))
        {
            return ControlFlow::Continue(());
        }
        let towards_vec: Vec2 = his_pos - pos2;
        // Ignore myself and very close cars
        if towards_vec.is_close(Vec2::ZERO, 1.0) && towards_vec.x > 0.0 {
            return ControlFlow::Continue(());
        }

        let (towards_dir, dist) =
            unwrap_or!(towards_vec.dir_dist(), return ControlFlow::Continue(()));

        // cos of angle from self to obj
        let cos_angle = towards_dir.dot(dir2);

        // Ignore things behind
        if cos_angle < 0.0 {
            return ControlFlow::Continue(());
        }

        let dist_to_side = towards_vec.perp_dot(dir2).abs();

        let is_vehicle = matches!(nei_physics_obj.group, TransportationGroup::Vehicles);

        let cos_direction_angle = nei_physics_obj.dir.dot(dir2);

        let pedestrian = his_pos.z(nei_physics_obj.height);
        let local_arm = on_arm && area.contains(pedestrian);
        let lateral_limit = if local_arm && is_vehicle {
            2.0 * VEHICLE_BODY_RADIUS + GAP
        } else {
            3.0 + speed * 0.3
        };
        let in_front_cone = cos_angle > 0.85 - 0.015 * speed.min(10.0)
            && (!is_vehicle || cos_direction_angle > 0.0)
            && (!on_lane || dist_to_side < lateral_limit);
        // Whether our way, braking included, runs through the body of this vehicle.
        let path_hold = || {
            // An entry's tangent can point across the ring even while the
            // driver is yielding at the mouth. Follow its physical body
            // along our route instead of intersecting the two heading rays.
            let body = (nei_physics_obj.dir * (nei_physics_obj.radius - VEHICLE_BODY_RADIUS)).z0();
            let opposed = cos_direction_angle < OPPOSED_HEADING;
            // An oncoming vehicle keeps rolling until it stops.
            let rolling = if opposed {
                nei_physics_obj.speed.powi(2) / (2.0 * vehicle.kind.deceleration())
            } else {
                0.0
            };
            let current = Segment3::new(pedestrian - body, pedestrian + body);
            let footprint = Segment3::new(
                current.src,
                current.dst + (nei_physics_obj.dir * rolling).z0(),
            );
            // On the ring the nose of a long vehicle swings out of its path, and
            // so does the tail of the one it follows, by the sagitta of the arc.
            let swing = ring
                .filter(|_| dist_to_side < SWING_LANE)
                .map_or(0.0, |ring| {
                    (bumper * bumper + body.mag2()) / (2.0 * ring.radius)
                });
            braking_path_conflicts(
                map,
                it,
                trans,
                bumper,
                (braking_distance
                    - leader_credit(
                        it,
                        vehicle,
                        his_pos,
                        nei_physics_obj,
                        cos_direction_angle,
                        ring,
                    ))
                .max(0.0),
                footprint,
                // Oncoming vehicles pass in the neighbouring lane and may graze
                // the swept clearance, never by more than the overlap tolerance.
                2.0 * VEHICLE_BODY_RADIUS - if opposed { BODY_OVERLAP_TOLERANCE } else { 0.0 }
                    + if nei_physics_obj.speed < STOPPED_SPEED {
                        STOPPED_CLEARANCE
                    } else {
                        0.0
                    }
                    + swing,
            ) && !can_clear_contact(
                it,
                trans,
                bumper,
                speed,
                current,
                nei_physics_obj.dir * nei_physics_obj.speed.max(0.0) * DELTA,
            )
        };
        let front_distance = if nei_physics_obj.group == TransportationGroup::Pedestrians
            && (circulating || local_arm)
        {
            let time = speed / vehicle.kind.deceleration() + 0.25;
            let swept = Segment3::new(
                pedestrian,
                pedestrian + (nei_physics_obj.dir * nei_physics_obj.speed * time).z0(),
            );
            braking_path_conflicts(
                map,
                it,
                trans,
                bumper,
                braking_distance,
                swept,
                VEHICLE_BODY_RADIUS + nei_physics_obj.radius + GAP * (speed / 3.0).clamp(0.25, 1.0),
            )
            .then_some(0.0)
        } else if circulating && is_vehicle {
            path_hold().then_some(0.0)
        } else if on_arm && is_vehicle && cos_angle > ARM_PATH_COS && path_hold() {
            // The way on across the ring mouth can run through a body that the
            // cone ahead does not reach, as paths that part ways do.
            Some(0.0)
        } else if in_front_cone {
            let moving_leader = if local_arm && is_vehicle {
                let rolling = nei_physics_obj.speed.powi(2) * cos_direction_angle.max(0.0)
                    / (2.0 * vehicle.kind.deceleration());
                // A leader rolling up to the ring can be held at the mouth at any
                // moment, so it only covers the distance it still has to go.
                match area {
                    RoundaboutArea::Arm {
                        end,
                        near_end: true,
                        ..
                    } => rolling.min(
                        ((end.xy() - his_pos).dot(nei_physics_obj.dir) - nei_physics_obj.radius)
                            .max(0.0),
                    ),
                    _ => rolling,
                }
            } else {
                0.0
            };
            Some(
                dist - my_radius - nei_physics_obj.radius + moving_leader
                    - if is_vehicle { 0.0 } else { 1.0 },
            )
        } else {
            None
        };
        if let Some(distance) = front_distance {
            if distance < min_front_dist {
                min_front_dist = distance;
                flag = nei_physics_obj.flag;
                blocker = front_hold_reason(handle, nei_physics_obj.group);
            }
            if min_front_dist < cutoff {
                return ControlFlow::Break((min_front_dist, flag, blocker));
            }
            return ControlFlow::Continue(());
        }
        if !is_vehicle
            || circulating
            || local_arm
            || !rays_conflict(my_ray, his_pos, nei_physics_obj, speed, my_radius)
        {
            return ControlFlow::Continue(());
        }

        let final_dist = dist - my_radius - nei_physics_obj.radius - 5.0;
        if final_dist < min_front_dist {
            min_front_dist = final_dist;
            flag = nei_physics_obj.flag;
            blocker = QueueHoldReason::Conflict(handle);
        }
        ControlFlow::Continue(())
    });
    match early {
        ControlFlow::Break(result) => result,
        ControlFlow::Continue(()) => (min_front_dist, flag, blocker),
    }
}

#[cfg(test)]
#[test]
fn p7_cutoff_detects_a_cycle_of_stationary_vehicle_blockers() {
    use crate::tests::TestCtx;
    use crate::transportation::{spawn_driving_vehicle, transport_grid_synchronize, VehicleKind};

    let mut ctx = TestCtx::new();
    let sim = &mut ctx.g;
    let mut ids = Vec::new();
    for n in 0..8 {
        let angle = std::f32::consts::TAU * n as f32 / 8.0;
        let (y, x) = angle.sin_cos();
        let pos = Vec3::new(200.0 + 7.0 * x, 200.0 + 7.0 * y, 0.0);
        let dir = Vec3::new(-y, x, 0.0);
        let trans = Transform::new_dir(pos, dir);
        let id = spawn_driving_vehicle(sim, VehicleKind::Car, trans).unwrap();
        let vehicle = &mut sim.world_mut_unchecked().vehicles[id];
        vehicle.vehicle.wait_time = 0.4;
        vehicle.it = Itinerary::simple(vec![pos + dir * 30.0]);
        ids.push(id);
    }
    let (world, resources) = sim.world_res();
    transport_grid_synchronize(world, resources);
    assert_eq!(movement_cycles_at_cutoff(sim), [ids.clone()]);

    sim.world_mut_unchecked().vehicles[ids[0]].speed.0 = 2.0;
    assert!(movement_cycles_at_cutoff(sim).is_empty());
}

// A vehicle pulls free of a body only when the two are touching now, it is
// creeping and its next step does not close in: a body that is merely about to
// be reached by the other's swept path keeps it braking.
#[cfg(test)]
#[test]
fn contact_is_released_only_between_touching_bodies_at_creeping_speed() {
    use geom::vec3;

    let bumper = 1.25;
    let trans = Transform::new_dir(vec3(0.0, 0.0, 0.0), vec3(1.0, 0.0, 0.0));
    let it = Itinerary::simple(vec![vec3(10.0, 0.0, 0.0)]);
    // A body lying across the way, `along` metres ahead (behind when negative).
    let across = |along: f32| Segment3::new(vec3(along, -bumper, 0.0), vec3(along, bumper, 0.0));
    // Touching ahead: the next step would only sink deeper.
    assert!(!can_clear_contact(&it, &trans, bumper, 0.5, across(2.5), Vec2::ZERO));
    // Touching behind: stepping on pulls free.
    assert!(can_clear_contact(&it, &trans, bumper, 0.5, across(-2.5), Vec2::ZERO));
    // The same at more than a creep: not released.
    assert!(!can_clear_contact(
        &it,
        &trans,
        bumper,
        CLEAR_SPEED + 0.3,
        across(-2.5),
        Vec2::ZERO
    ));
    // Apart: a body that is not touching is never released, whichever way it lies.
    assert!(!can_clear_contact(&it, &trans, bumper, 0.5, across(-4.5), Vec2::ZERO));
    assert!(!can_clear_contact(&it, &trans, bumper, 0.5, across(4.5), Vec2::ZERO));
    // Two bodies creeping towards each other are not both pulling free: the one
    // behind, closing in on the one that stepped away, is not released.
    let closing = geom::vec2(0.3, 0.0);
    assert!(!can_clear_contact(&it, &trans, bumper, 0.5, across(-2.5), closing));
    // One moving away from the touching body is.
    let leaving = geom::vec2(-0.3, 0.0);
    assert!(can_clear_contact(&it, &trans, bumper, 0.5, across(-2.5), leaving));
}

#[cfg(test)]
#[test]
fn ring_edge_leaves_room_for_the_longest_bodies_to_swing() {
    let half = VehicleKind::Bus.width() * 0.5 - VEHICLE_BODY_RADIUS;
    for radius in [16.0f32, 20.0, 30.0, 49.0] {
        // A bus following the ring's centre line has the ends of its body out of
        // it by the sagitta: the nose of an entrant waiting at the edge clears that.
        let swing = (radius * radius + half * half).sqrt() - radius;
        let clear = ring_edge(radius) - radius - swing;
        assert!(
            clear >= 2.0 * VEHICLE_BODY_RADIUS + GAP - 0.01,
            "{clear} m of room beside a bus on a ring of {radius} m"
        );
    }
    // Tighter rings need more.
    assert!(ring_edge(16.0) - 16.0 > ring_edge(49.0) - 49.0);
}

#[cfg(test)]
#[test]
fn p7_unruled_panic_keeps_stock_gridlock_recovery() {
    use crate::transportation::{TransportationGroup, VehicleKind};
    use geom::{vec2, vec3, Color};

    let time = GameTime::new(prototypes::Tick(1));
    let map = Map::empty();
    let approach = Transform::new(vec3(0.0, 0.0, 0.0));
    let itinerary = Itinerary::simple(vec![vec3(30.0, 0.0, 0.0)]);
    for (speed, crossing_pos) in [(8.0, vec2(12.0, -3.0)), (9.0, vec2(10.0, -5.0))] {
        let car = TransportState {
            speed,
            radius: VehicleKind::Car.width() * 0.5,
            group: TransportationGroup::Vehicles,
            ..TransportState::default()
        };
        let crossing = TransportState {
            dir: Vec2::Y,
            speed: 1.0,
            ..car
        };
        let above = TransportState {
            height: 10.0,
            ..crossing
        };
        let drive = |state, neighbors: &[(Vec2, &TransportState)]| {
            let mut vehicle = Vehicle {
                ang_velocity: 0.0,
                wait_time: 0.0,
                max_speed_multiplier: 1.0,
                state,
                kind: VehicleKind::Car,
                tint: Color::WHITE,
                flag: 0,
            };
            calc_decision(
                VehicleID::default(),
                &mut vehicle,
                &map,
                &time,
                &approach,
                &car,
                &itinerary,
                neighbors.iter().copied(),
            )
            .0
        };
        let panic = || VehicleState::Panicking(time.instant());
        let leader = (vec2(1.5, 0.0), &car);
        assert_eq!(
            drive(VehicleState::Driving, &[(crossing_pos, &crossing)]),
            0.0
        );
        assert_eq!(drive(panic(), &[leader, (crossing_pos, &crossing)]), 9.0);
        assert!(drive(panic(), &[leader, (crossing_pos, &above)]) > 0.0);
    }
}

#[cfg(test)]
mod vehicle_destination_tests {
    use super::*;
    use crate::map::{ApproachRole, JunctionRules, TrafficControl, TurnKind};
    use crate::tests::TestCtx;
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use geom::vec3;

    #[test]
    fn vehicle_destination_configured_stop_uses_generic_hold_without_trace() {
        let mut ctx = TestCtx::new();
        let center = vec3(270.0, 180.0, 0.0);
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), center, vec3(470.0, 180.0, 0.0)]);
        ctx.build_roads(&[center, vec3(270.0, 390.0, 0.0)]);
        let (turn, road, entry, start, itinerary) = {
            let map = ctx.g.map();
            let intersection = map
                .intersections()
                .values()
                .find(|intersection| intersection.pos.xy() == center.xy())
                .unwrap();
            let turn = intersection
                .turns()
                .find(|turn| turn.kind == TurnKind::Driving)
                .unwrap()
                .id;
            let lane = map.get(turn.src).unwrap();
            let entry = lane.control_point();
            let start = lane.points.point_along(lane.points.length() - 3.0);
            let itinerary = Itinerary::route_between_lanes(
                ctx.g.read::<GameTime>().tick,
                &map,
                (turn.src, lane.points.length() - 3.0),
                (turn.dst, 30.0),
            )
            .unwrap();
            (turn, lane.parent, entry, start, itinerary)
        };
        ctx.g.map_mut().lanes[turn.src].control = TrafficControl::StopSign;
        let vehicle = spawn_driving_vehicle(
            &mut ctx.g,
            VehicleKind::Car,
            Transform::new_dir(start, (entry - start).normalize()),
        )
        .unwrap();
        ctx.g.world.vehicles[vehicle].it = itinerary;

        assert_eq!(
            vehicle_hold_reason(&ctx.g, &ctx.g.map(), vehicle),
            Some(QueueHoldReason::StopDwell)
        );
        let rules = JunctionRules::new(vec![(road, ApproachRole::Stop)], Vec::new()).unwrap();
        ctx.g.map_mut().install_junction_rules(turn.parent, rules);
        let map = ctx.g.map();
        let itinerary = &ctx.g.get(vehicle).unwrap().it;
        assert!(junction_admission::controls_road_decision(
            &map, itinerary, start
        ));
        assert_eq!(
            vehicle_hold_reason(&ctx.g, &map, vehicle),
            Some(QueueHoldReason::Unknown)
        );
    }
}

#[cfg(test)]
fn waiting_entry(distance_to_hold: f32, distance_to_port: f32, waited: u64) -> RingEntry {
    RingEntry {
        center: Vec3::ZERO,
        port: Vec2::ZERO,
        merge: Vec3::ZERO,
        distance_to_hold,
        distance_to_port,
        waited,
    }
}

// Drivers at their hold lines on converging entry lanes go in the order they began to wait,
// not in the order of their ids; equal waits fall back to the id.
#[cfg(test)]
#[test]
fn stopped_entrants_merge_in_the_order_they_began_to_wait() {
    let id = |n: u64| VehicleID::from(slotmapd::KeyData::from_ffi((1 << 32) | n));
    let (low, high) = (id(1), id(2));
    let long = waiting_entry(0.0, 4.0, 900);
    let short = waiting_entry(0.0, 4.0, 30);
    assert!(
        merge_order(&long, high) < merge_order(&short, low),
        "the driver that waited longer goes second because its id is higher"
    );
    assert!(merge_order(&short, low) > merge_order(&long, high));
    let same = waiting_entry(0.0, 4.0, 30);
    assert!(merge_order(&short, low) < merge_order(&same, high));
    // A driver still on its way in goes after every one that is waiting, however long.
    let moving = waiting_entry(5.0, 9.0, 0);
    assert!(merge_order(&short, high) < merge_order(&moving, low));
}

// Drivers are ranked by their noses: a bus level with a car at the hold line, whose body is
// centred further from the port, has the same rank, and the one that waited longer goes first.
#[cfg(test)]
#[test]
fn a_long_vehicle_level_with_a_car_is_not_ranked_behind_it() {
    let id = |n: u64| VehicleID::from(slotmapd::KeyData::from_ffi((1 << 32) | n));
    let (car, bus) = (id(1), id(2));
    // Both noses are 2 m from the line; the bus is centred 2.25 m further from the port.
    let car_entry = waiting_entry(2.0, 4.0, 10);
    let bus_entry = waiting_entry(2.0, 6.25, 500);
    assert!(merge_order(&bus_entry, bus) < merge_order(&car_entry, car));
    // The car that has waited as long goes first on its id, the length of the bus no matter.
    let equal = waiting_entry(2.0, 6.25, 10);
    assert!(merge_order(&car_entry, car) < merge_order(&equal, bus));
    // A nose that is a step nearer the line goes first, whoever has waited longer.
    let nearer = waiting_entry(1.0, 3.0, 0);
    assert!(merge_order(&nearer, bus) < merge_order(&bus_entry, car));
}
