use crate::map::{
    ApproachRole, IntersectionID, LaneID, LightPolicy, Map, Traversable, TraverseDirection,
    TraverseKind, TurnID, TurnKind,
};
use crate::map_dynamic::Itinerary;
use crate::transportation::{
    ColliderOwnerLookup, DrivewayTraffic, Location, TransportGrid, TransportationGroup,
    Transporter, TraversalOwner,
};
use crate::world_command::bounded_command_vec;
use crate::{HumanID, VehicleID, World};
use flat_spatial::grid::GridHandle;
use geom::{Intersect, PolyLine3, Segment3, Shape, Transform, Vec2, Vec3, AABB};
use prototypes::{game_secs_to_ticks, DELTA};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::task::Poll;

const MAX_LOCAL_OWNERS: usize = 256;
// Include sidewalk traffic in the discovery budget, separate from the
// entries and occupied movements that can participate in arbitration.
const MAX_ROUNDABOUT_CANDIDATES: usize = 512;
const MAX_REQUESTS: usize = crate::map::MAX_CONFIGURED_JUNCTIONS * MAX_LOCAL_OWNERS;
const LOCAL_MARGIN: f32 = 36.0;
const MAX_PATH_POINTS: usize = 256;
const MAX_TURN_SEGMENT_PAIRS: usize = 16_384;
const STOP_DWELL: u64 = game_secs_to_ticks(1);
const AGE_PRIORITY: u64 = game_secs_to_ticks(60);
pub(crate) const GAP: f32 = 0.8;
pub(crate) const VEHICLE_BODY_RADIUS: f32 = 1.0;
pub(crate) fn roundabout_exit_storage() -> f32 {
    super::VehicleKind::Bus.width() + GAP
}
const HOLD_TOLERANCE: f32 = 0.04;
const PEDESTRIAN_GAP_APPROACH: f32 = 3.0;
const PEDESTRIAN_GAP_AGE: u64 = game_secs_to_ticks(12);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub(crate) enum EntryOwner {
    Human(HumanID),
    Vehicle(VehicleID),
}

#[derive(Clone, Copy)]
pub(crate) struct MovingOwner {
    pub owner: EntryOwner,
    pub half_extent: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
struct Crossing {
    turn: TurnID,
    backwards: bool,
}

impl Crossing {
    fn from_traversal(traversal: Traversable) -> Option<Self> {
        let TraverseKind::Turn(turn) = traversal.kind else {
            return None;
        };
        Some(Self {
            turn,
            backwards: traversal.dir == TraverseDirection::Backward,
        })
    }

    fn from_lane(self) -> LaneID {
        if self.backwards {
            self.turn.dst
        } else {
            self.turn.src
        }
    }

    fn to_lane(self) -> LaneID {
        if self.backwards {
            self.turn.src
        } else {
            self.turn.dst
        }
    }
}

#[derive(Clone, Copy, Serialize, Deserialize)]
struct WaitClock {
    crossing: Crossing,
    seen: u64,
    eligible_since: u64,
    stopped_since: Option<u64>,
}

#[derive(Default, Serialize, Deserialize)]
#[serde(try_from = "SavedAdmission", into = "SavedAdmission")]
#[derive(Clone)]
pub(crate) struct JunctionAdmission {
    waiting: BTreeMap<EntryOwner, WaitClock>,
    waiting_owners: BTreeMap<IntersectionID, BTreeSet<EntryOwner>>,
    crossings: BTreeMap<EntryOwner, Crossing>,
    crossing_owners: BTreeMap<IntersectionID, BTreeSet<EntryOwner>>,
    mini: MiniAdmission,
}

#[derive(Serialize, Deserialize)]
struct SavedAdmission {
    #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_REQUESTS>")]
    waiting: Vec<(EntryOwner, WaitClock)>,
    #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_REQUESTS>")]
    crossings: Vec<(EntryOwner, Crossing)>,
}

impl From<JunctionAdmission> for SavedAdmission {
    fn from(state: JunctionAdmission) -> Self {
        Self {
            waiting: state.waiting.into_iter().collect(),
            crossings: state.crossings.into_iter().collect(),
        }
    }
}

impl TryFrom<SavedAdmission> for JunctionAdmission {
    type Error = &'static str;

    fn try_from(state: SavedAdmission) -> Result<Self, Self::Error> {
        if !state.waiting.windows(2).all(|pair| pair[0].0 < pair[1].0)
            || !state.crossings.windows(2).all(|pair| pair[0].0 < pair[1].0)
            || state.waiting.iter().any(|(_, clock)| {
                clock.eligible_since > clock.seen
                    || clock
                        .stopped_since
                        .is_some_and(|stopped| stopped > clock.seen)
            })
        {
            return Err("invalid junction admission state");
        }
        let mut admission = Self::default();
        admission.replace_waiting(state.waiting.into_iter().collect());
        for (owner, crossing) in state.crossings {
            admission.insert_crossing(owner, crossing);
        }
        Ok(admission)
    }
}

#[cfg(test)]
thread_local! {
    static WAIT_RESET_VISITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

impl JunctionAdmission {
    pub(crate) fn clear(&mut self) {
        self.waiting.clear();
        self.waiting_owners.clear();
        self.crossings.clear();
        self.crossing_owners.clear();
        self.mini = MiniAdmission::default();
    }

    fn insert_crossing(&mut self, owner: EntryOwner, crossing: Crossing) {
        let joint = crossing.turn.parent;
        if let Some(old) = self.crossings.insert(owner, crossing) {
            let previous = old.turn.parent;
            if previous == joint {
                return;
            }
            let owners = self
                .crossing_owners
                .get_mut(&previous)
                .expect("crossing is indexed");
            owners.remove(&owner);
            if owners.is_empty() {
                self.crossing_owners.remove(&previous);
            }
        }
        self.crossing_owners.entry(joint).or_default().insert(owner);
    }

    fn replace_crossings(&mut self, crossings: BTreeMap<EntryOwner, Crossing>) {
        self.crossing_owners.clear();
        for (&owner, crossing) in &crossings {
            self.crossing_owners
                .entry(crossing.turn.parent)
                .or_default()
                .insert(owner);
        }
        self.crossings = crossings;
    }

    /// How many ticks `vehicle` has been eligible to enter its junction at `tick`, by the
    /// wait clock the world saves; zero for a vehicle that has none.
    pub(crate) fn vehicle_wait(&self, vehicle: VehicleID, tick: u64) -> u64 {
        let owner = EntryOwner::Vehicle(vehicle);
        self.mini
            .waiting
            .get(&owner)
            .or_else(|| self.waiting.get(&owner))
            .map_or(0, |clock| tick.saturating_sub(clock.eligible_since))
    }

    /// Makes the crossing of `vehicle`, and the clock that stands on it, one a loaded snapshot
    /// must refuse: the turn taken backwards, which the ring does not allow.
    #[cfg(test)]
    pub(crate) fn corrupt_crossing(&mut self, vehicle: VehicleID) {
        let owner = EntryOwner::Vehicle(vehicle);
        if let Some(crossing) = self.crossings.get_mut(&owner) {
            crossing.backwards = true;
        }
        if let Some(clock) = self.waiting.get_mut(&owner) {
            clock.crossing.backwards = true;
        }
    }

    pub(crate) fn crossing_turn(&self, turn: TurnID) -> bool {
        self.mini.claims_at(turn.parent).any(|claim| claim.crossing.turn == turn)
            || self.crossing_owners
            .get(&turn.parent)
            .is_some_and(|owners| {
                owners
                    .iter()
                    .any(|owner| self.crossings[owner].turn == turn)
            })
    }

    fn replace_waiting(&mut self, waiting: BTreeMap<EntryOwner, WaitClock>) {
        self.waiting_owners.clear();
        for (&owner, clock) in &waiting {
            self.waiting_owners
                .entry(clock.crossing.turn.parent)
                .or_default()
                .insert(owner);
        }
        self.waiting = waiting;
    }

    fn remove_waiting(&mut self, owner: EntryOwner) {
        if let Some(clock) = self.waiting.remove(&owner) {
            let junction = clock.crossing.turn.parent;
            let owners = self
                .waiting_owners
                .get_mut(&junction)
                .expect("clock is indexed");
            owners.remove(&owner);
            if owners.is_empty() {
                self.waiting_owners.remove(&junction);
            }
        }
    }

    pub(crate) fn reset_junction(&mut self, junction: IntersectionID) {
        if let Some(owners) = self.waiting_owners.remove(&junction) {
            #[cfg(test)]
            WAIT_RESET_VISITS.set(WAIT_RESET_VISITS.get() + owners.len());
            for owner in owners {
                self.waiting.remove(&owner);
            }
        }
    }

    pub(crate) fn crossing_junction(&self, junction: IntersectionID) -> bool {
        self.junction_crossing_count(junction) != 0
    }

    pub(crate) fn junction_crossing_count(&self, junction: IntersectionID) -> usize {
        self.crossing_owners.get(&junction).map_or(0, BTreeSet::len)
            + self
                .mini
                .by_junction
                .get(&junction)
                .map_or(0, BTreeSet::len)
    }

    pub(crate) fn crossing_count(&self) -> usize {
        self.crossings.len() + self.mini.claims.len()
    }

    pub(crate) fn restore_migrated_crossing(
        &mut self,
        map: &Map,
        owner: EntryOwner,
        traversal: Option<&Traversable>,
    ) {
        // An actor on the outgoing lane can still occupy its saved crossing.
        // Snapshot validation checks that claim against the relocated actor.
        if self.crossings.len() >= MAX_REQUESTS && !self.crossings.contains_key(&owner) {
            return;
        }
        if let Some(crossing) = traversal.copied().and_then(Crossing::from_traversal) {
            if configured(map, crossing.turn.parent).is_some() && map.allows_turn(crossing.turn) {
                self.insert_crossing(owner, crossing);
            }
        }
    }

    pub(crate) fn validate_loaded(
        &mut self,
        map: &Map,
        world: &World,
        grid: &TransportGrid,
        tick: u64,
    ) -> Result<(), &'static str> {
        if self.waiting.values().any(|clock| clock.seen > tick) {
            return Err("junction admission clock is ahead of the simulation");
        }
        // The crossings are validated first: a clock carried on a turn stands on its crossing.
        let valid_crossing = |crossing| crossing_valid(map, crossing);
        self.crossings.retain(|&owner, crossing| {
            valid_crossing(*crossing)
                && actor_on_grid(world, grid, owner)
                    .is_some_and(|actor| still_occupies(map, *crossing, &actor))
        });
        self.crossing_owners.retain(|_, owners| {
            owners.retain(|owner| self.crossings.contains_key(owner));
            !owners.is_empty()
        });
        let mut waiting = std::mem::take(&mut self.waiting);
        waiting.retain(|&owner, clock| {
            if tick.saturating_sub(clock.seen) > 1 {
                return false;
            }
            let Some(boundary) = clock_approach(map, world, grid, &self.crossings, owner, clock)
            else {
                return self.crossings.get(&owner) == Some(&clock.crossing)
                    && merge_pending(map, world, owner, clock.crossing);
            };
            if boundary.distance > HOLD_TOLERANCE || boundary.speed.abs() > 0.2 {
                clock.stopped_since = None;
            }
            true
        });
        self.replace_waiting(waiting);
        Ok(())
    }
}

fn crossing_valid(map: &Map, crossing: Crossing) -> bool {
    (!crossing.backwards || crossing.turn.bidirectional)
        && map.allows_turn(crossing.turn)
        && configured(map, crossing.turn.parent).is_some()
        && !map.has_mini(crossing.turn.parent)
}

fn actor_on_grid<'a>(
    world: &'a World,
    grid: &TransportGrid,
    owner: EntryOwner,
) -> Option<Actor<'a>> {
    let actor = Actor::get(world, owner)?;
    let expected = match owner {
        EntryOwner::Human(_) => TransportationGroup::Pedestrians,
        EntryOwner::Vehicle(_) => TransportationGroup::Vehicles,
    };
    (grid.get(actor.collider.0)?.1.group == expected).then_some(actor)
}

/// The vehicle `owner` is on its way into the ring that `crossing` names, along the turn it
/// names, and has not yet reached the point where the turn joins the circulating lane.
fn merge_pending(map: &Map, world: &World, owner: EntryOwner, crossing: Crossing) -> bool {
    let EntryOwner::Vehicle(id) = owner else {
        return false;
    };
    let Some(vehicle) = world.vehicles.get(id) else {
        return false;
    };
    let Some(route) = vehicle.it.get_route() else {
        return false;
    };
    let on_turn = TraverseKind::Turn(crossing.turn);
    // The grant is consumed with the nose at the hold point, before the route moves on to the turn.
    if route
        .reversed_route
        .last()
        .is_some_and(|next| next.kind == on_turn)
    {
        return true;
    }
    let Some(intersection) = map.get(crossing.turn.parent) else {
        return false;
    };
    let (Some(ring), Some(turn)) = (
        intersection.roundabout_geometry(),
        intersection.raw_turn(crossing.turn),
    ) else {
        return false;
    };
    route.cur.kind == on_turn
        && vehicle
            .it
            .local_path()
            .contains(&turn.points.as_slice()[roundabout_merge_index(turn, ring)])
}

/// The approach a wait clock records is still held by its actor. A loaded
/// snapshot and a live deferral keep a clock only on this evidence, so a
/// resumed run carries the same arbitration age as the uninterrupted one.
fn clock_approach(
    map: &Map,
    world: &World,
    grid: &TransportGrid,
    crossings: &BTreeMap<EntryOwner, Crossing>,
    owner: EntryOwner,
    clock: &WaitClock,
) -> Option<HeldApproach> {
    if crossings.contains_key(&owner)
        || !crossing_valid(map, clock.crossing)
        || map
            .migrated_roundabout_paths
            .contains_key(&TraverseKind::Turn(clock.crossing.turn))
    {
        return None;
    }
    let actor = actor_on_grid(world, grid, owner)?;
    let boundary = actor.boundary(map)?;
    (boundary.valid
        && boundary.bounded
        && boundary.crossing == clock.crossing
        && at_directed_approach(map, clock.crossing, &actor))
    .then_some(HeldApproach {
        distance: boundary.distance,
        speed: actor.speed,
    })
}

struct HeldApproach {
    distance: f32,
    speed: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum HoldReason {
    Conflict,
    ExitFull,
    StopDwell,
    InvalidTraversal,
}

pub(crate) struct EntryBoundary {
    crossing: Crossing,
    pub distance: f32,
    pub valid: bool,
    pub controlled: bool,
    bounded: bool,
    overlaps: bool,
}

impl EntryBoundary {
    pub(crate) fn reached_by(&self, travel: f32) -> bool {
        travel > self.distance
    }
}

struct EntryRequest {
    user: MovingOwner,
    crossing: Crossing,
    role: ApproachRole,
    boundary: EntryBoundary,
    speed: f32,
}

#[derive(Clone, Copy)]
struct Sweep<'a> {
    owner: MovingOwner,
    crossing: Crossing,
    remaining: Option<(Vec3, &'a [Vec3])>,
    footprint: Option<Segment3>,
    speed: f32,
    waiting_at_curb: bool,
}

impl<'a> Sweep<'a> {
    fn pending(owner: MovingOwner, crossing: Crossing, speed: f32) -> Self {
        Self {
            owner,
            crossing,
            speed,
            remaining: None,
            footprint: None,
            waiting_at_curb: false,
        }
    }

    fn occupied(map: &Map, crossing: Crossing, actor: &Actor<'a>) -> Self {
        let mut sweep = Self::pending(actor.owner, crossing, actor.speed);
        if !map.is_yield_roundabout(crossing.turn.parent) {
            return sweep;
        }
        if matches!(actor.owner.owner, EntryOwner::Vehicle(_)) {
            let body = actor.direction * (actor.owner.half_extent - VEHICLE_BODY_RADIUS);
            sweep.footprint = Some(Segment3::new(actor.position - body, actor.position + body));
            // A circulating vehicle protects the path ahead and its current footprint.
            sweep.remaining = match actor.itinerary.get_travers() {
                Some(step)
                    if Some(crossing) == Crossing::from_traversal(*step)
                        && actor.itinerary.local_path().len() <= MAX_PATH_POINTS =>
                {
                    Some((actor.position, actor.itinerary.local_path()))
                }
                Some(step) if step.kind == TraverseKind::Lane(crossing.to_lane()) => {
                    Some((actor.position, &[][..]))
                }
                _ => None,
            };
        } else {
            sweep.remaining = walking_suffix(map, crossing, actor);
        }
        sweep
    }
}

fn walking_suffix<'a>(
    map: &Map,
    crossing: Crossing,
    actor: &Actor<'a>,
) -> Option<(Vec3, &'a [Vec3])> {
    let current = *actor.itinerary.get_travers()?;
    if Crossing::from_traversal(current) != Some(crossing) {
        return (current.kind == TraverseKind::Lane(crossing.to_lane())
            || follows_crosswalk_onto_corner(map, crossing, current))
        .then_some((actor.position, &[][..]));
    }
    let turn = map.get(crossing.turn.parent)?.raw_turn(crossing.turn)?;
    let path = actor.itinerary.local_path();
    let [terminal] = path else {
        return None;
    };
    let exit = if crossing.backwards {
        turn.points.first()
    } else {
        turn.points.last()
    };
    // Merge only straight, directed routes whose remaining spans are nested.
    (turn.points.len() == 2
        && *terminal == exit
        && turn.points.project_dist2(actor.position) <= 0.01f32.powi(2))
    .then_some((actor.position, path))
}

#[derive(Default)]
struct Sweeps<'a> {
    vehicles: Vec<Sweep<'a>>,
    walkers: Vec<Sweep<'a>>,
    walking_turns: BTreeSet<(TurnID, bool)>,
}

impl<'a> Sweeps<'a> {
    fn insert(&mut self, sweep: Sweep<'a>, roundabout: bool) {
        if matches!(sweep.owner.owner, EntryOwner::Vehicle(_)) {
            self.vehicles.push(sweep);
        } else if !roundabout || sweep.remaining.is_some() {
            self.walkers.push(sweep);
        } else {
            if self.walking_turns.insert((
                sweep.crossing.turn,
                sweep.waiting_at_curb && sweep.crossing.backwards,
            )) {
                self.walkers.push(sweep);
            }
        }
    }

    fn conflict_owner(
        &self,
        map: &Map,
        sweep: Sweep<'_>,
        roundabout: bool,
        work: &mut usize,
    ) -> Option<EntryOwner> {
        let mut conflicts_with = |other: &&Sweep<'_>| {
            if roundabout {
                roundabout_conflicts(map, sweep, **other, work)
            } else {
                conflicts(map, sweep, **other, work)
            }
        };
        let consider_walkers = !roundabout || matches!(sweep.owner.owner, EntryOwner::Vehicle(_));
        self.vehicles
            .iter()
            .chain(self.walkers.iter().filter(|_| consider_walkers))
            .find(&mut conflicts_with)
            .map(|other| other.owner.owner)
    }
}

struct Recovery<'a> {
    owner: MovingOwner,
    position: Vec3,
    path: &'a [Vec3],
    speed: f32,
}

struct Actor<'a> {
    owner: MovingOwner,
    collider: Transporter,
    itinerary: &'a Itinerary,
    position: Vec3,
    direction: Vec3,
    speed: f32,
}

impl<'a> Actor<'a> {
    fn get(world: &'a World, owner: EntryOwner) -> Option<Self> {
        let (itinerary, trans, speed, half_extent, collider) = match owner {
            EntryOwner::Vehicle(id) => {
                let vehicle = world.vehicles.get(id)?;
                let collider = vehicle.collider?;
                if vehicle.vehicle.state.is_parked() {
                    return None;
                }
                (
                    &vehicle.it,
                    &vehicle.trans,
                    vehicle.speed.0,
                    vehicle.vehicle.kind.width() * 0.5,
                    collider,
                )
            }
            EntryOwner::Human(id) => {
                let human = world.humans.get(id)?;
                let collider = human.collider?;
                if human.location != Location::Outside {
                    return None;
                }
                (&human.it, &human.trans, human.speed.0, 0.3, collider)
            }
        };
        Some(Self {
            owner: MovingOwner { owner, half_extent },
            collider,
            itinerary,
            position: trans.pos,
            direction: trans.dir,
            speed,
        })
    }

    fn boundary(&self, map: &Map) -> Option<EntryBoundary> {
        let mut travel = self.speed * DELTA;
        if matches!(self.owner.owner, EntryOwner::Vehicle(_))
            && self
                .itinerary
                .get_route()
                .and_then(|route| route.reversed_route.last())
                .is_some_and(|next| {
                    matches!(next.kind, TraverseKind::Turn(turn)
                    if map.is_yield_roundabout(turn.parent))
                })
        {
            travel += PEDESTRIAN_GAP_APPROACH;
        }
        entry_boundary(
            map,
            self.itinerary,
            self.position,
            travel,
            self.owner.half_extent,
        )
    }
}

#[derive(Default)]
pub(crate) struct JunctionFrame {
    grants: BTreeMap<EntryOwner, Crossing>,
    denied: BTreeMap<EntryOwner, HoldReason>,
    recoveries: BTreeMap<EntryOwner, IntersectionID>,
    mini: MiniFrame,
}

pub(crate) fn configured(map: &Map, junction: IntersectionID) -> Option<LightPolicy> {
    if map.is_yield_roundabout(junction) {
        return Some(LightPolicy::NoLights);
    }
    let rules = map.junction_rules(junction)?;
    if rules.approaches().is_empty() {
        return None;
    }
    rules
        .effective_mode(map, junction)
        .filter(|&mode| mode != LightPolicy::Lights)
}

pub(super) fn controls_road_decision(map: &Map, it: &Itinerary, position: Vec3) -> bool {
    if !map.needs_junction_entry_checks() {
        return false;
    }
    match it.get_travers().map(|traversal| traversal.kind) {
        Some(TraverseKind::Turn(turn)) => configured(map, turn.parent).is_some(),
        Some(TraverseKind::Lane(lane)) => entry_boundary(map, it, position, LOCAL_MARGIN, 0.0)
            .is_some_and(|boundary| {
                boundary.controlled
                    && boundary.valid
                    && boundary.bounded
                    && boundary.distance <= LOCAL_MARGIN
                    // A short lane can lie entirely within the junction search margin.
                    && map.get(lane).is_some_and(|lane| boundary.distance <= lane.points.length() * 0.5)
            }),
        None => false,
    }
}

pub(crate) fn entry_boundary(
    map: &Map,
    it: &Itinerary,
    position: Vec3,
    travel: f32,
    half_extent: f32,
) -> Option<EntryBoundary> {
    if !map.needs_junction_entry_checks() {
        return None;
    }
    let route = it.get_route()?;
    let next = *route.reversed_route.last()?;
    let crossing = Crossing::from_traversal(next)?;
    let rules = map.junction_rules(crossing.turn.parent);
    let roundabout = map.is_yield_roundabout(crossing.turn.parent);
    let controlled = configured(map, crossing.turn.parent).is_some()
        && !(roundabout && turn_kind(map, crossing.turn) == Some(TurnKind::WalkingCorner));
    if !controlled && rules.is_none_or(|rules| rules.allows(crossing.turn)) {
        return None;
    }
    // Endpoint proximity is a lower bound even for curved approach paths.
    let terminal = it.local_path().first().copied()?;
    if position.distance(terminal) > travel + half_extent + HOLD_TOLERANCE {
        return None;
    }
    let valid = map.allows_turn(crossing.turn)
        && (route.cur.kind.is_lane() || follows_walking_turn(map, route.cur, crossing))
        && route.cur.destination_lane() == crossing.from_lane()
        && route.cur.destination_intersection(map.lanes()) == Some(crossing.turn.parent)
        && (!crossing.backwards || crossing.turn.bidirectional);
    let distance = remaining_distance(it, position).map(|distance| distance - half_extent);
    Some(EntryBoundary {
        crossing,
        distance: distance.unwrap_or(0.0).max(0.0),
        valid,
        controlled,
        bounded: distance.is_some(),
        overlaps: distance.is_some_and(|distance| distance < -0.0001),
    })
}

fn turn_kind(map: &Map, turn: TurnID) -> Option<TurnKind> {
    Some(map.get(turn.parent)?.raw_turn(turn)?.kind)
}

fn follows_walking_turn(map: &Map, current: Traversable, crossing: Crossing) -> bool {
    let Some(previous) = Crossing::from_traversal(current) else {
        return false;
    };
    let walking = |turn| {
        matches!(
            turn_kind(map, turn),
            Some(TurnKind::WalkingCorner | TurnKind::Crosswalk)
        )
    };
    previous.turn.parent == crossing.turn.parent
        && previous.to_lane() == crossing.from_lane()
        && walking(previous.turn)
        && walking(crossing.turn)
}

fn remaining_distance(it: &Itinerary, position: Vec3) -> Option<f32> {
    let path = it.local_path();
    if path.len() > MAX_PATH_POINTS {
        return None;
    }
    Some(
        path.iter()
            .rev()
            .copied()
            .fold((position, 0.0), |(prev, length), next| {
                (next, length + prev.distance(next))
            })
            .1,
    )
}

impl JunctionFrame {
    pub(crate) fn prepare(
        world: &World,
        map: &Map,
        grid: &TransportGrid,
        state: &mut JunctionAdmission,
        tick: u64,
        driveways: &DrivewayTraffic,
        outbound_fire: &impl Fn(VehicleID) -> bool,
    ) -> Self {
        let mut frame = Self::default();
        if map.has_mini_roundabouts() {
            frame.prepare_minis(world, map, grid, &mut state.mini, tick, driveways);
        }
        let mut waiting = BTreeMap::new();
        let mut retained = BTreeMap::new();
        let mut deferred = BTreeSet::new();
        let mut occupied = BTreeMap::<IntersectionID, Sweeps<'_>>::new();
        for (&owner, &crossing) in &state.crossings {
            if let Some(actor) =
                Actor::get(world, owner).filter(|actor| still_occupies(map, crossing, actor))
            {
                occupied.entry(crossing.turn.parent).or_default().insert(
                    Sweep::occupied(map, crossing, &actor),
                    map.is_yield_roundabout(crossing.turn.parent),
                );
                retained.insert(owner, crossing);
            }
        }
        for junction in map.configured_junctions() {
            let Some(mode) = configured(map, junction) else {
                continue;
            };
            let inter = &map.intersections()[junction];
            let roundabout = map.is_yield_roundabout(junction);
            let reach = Vec2::splat(inter.radius + LOCAL_MARGIN);
            let center = inter.pos.xy();
            let mut owners = BTreeSet::new();
            let candidate_limit = if roundabout {
                MAX_ROUNDABOUT_CANDIDATES
            } else {
                MAX_LOCAL_OWNERS
            };
            let mut complete = true;
            for (i, (handle, position)) in grid.query(center - reach, center + reach).enumerate() {
                if i == candidate_limit {
                    complete = false;
                    break;
                }
                if roundabout && !position.is_close(center, reach.x) {
                    continue;
                }
                match grid.collider_owner(world, handle) {
                    ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(id)) => {
                        owners.insert(EntryOwner::Vehicle(id));
                    }
                    ColliderOwnerLookup::Owned(TraversalOwner::Human(id)) => {
                        owners.insert(EntryOwner::Human(id));
                    }
                    ColliderOwnerLookup::Deferred => complete = false,
                    _ => {}
                }
            }
            if !complete {
                deferred.insert(junction);
                continue;
            }
            let local = occupied.entry(junction).or_default();
            let actors: Vec<_> = owners
                .into_iter()
                .filter_map(|owner| Actor::get(world, owner))
                .filter(|actor| {
                    actor
                        .position
                        .xy()
                        .is_close(center, inter.radius + LOCAL_MARGIN)
                })
                .collect();
            let vehicles = actors
                .iter()
                .filter(|actor| matches!(actor.owner.owner, EntryOwner::Vehicle(_)))
                .collect::<Vec<_>>();
            let mut active_owners = vehicles.len();
            let mut requests = Vec::new();
            let mut recoveries = Vec::new();
            for actor in &actors {
                if actor.itinerary.egress_junction(map) == Some(junction) {
                    if let Some(path) = actor.itinerary.recovery_path(map, actor.position) {
                        active_owners += 1;
                        recoveries.push(Recovery {
                            owner: actor.owner,
                            position: actor.position,
                            path,
                            speed: actor.speed,
                        });
                    }
                    continue;
                }
                let boundary = actor.boundary(map).filter(|boundary| {
                    boundary.crossing.turn.parent == junction && boundary.valid && boundary.bounded
                });
                let active = actor
                    .itinerary
                    .get_travers()
                    .copied()
                    .and_then(Crossing::from_traversal)
                    .filter(|crossing| {
                        crossing.turn.parent == junction && still_occupies(map, *crossing, actor)
                    })
                    .or_else(|| {
                        boundary
                            .as_ref()
                            .filter(|boundary| {
                                boundary.overlaps
                                    // Roundabout pedestrians at either sidewalk mouth
                                    // can safely wait for a grant, even on the last point.
                                    && (!roundabout || matches!(actor.owner.owner, EntryOwner::Vehicle(_)))
                                    && at_directed_approach(map, boundary.crossing, actor)
                            })
                            .map(|b| b.crossing)
                    });
                if matches!(actor.owner.owner, EntryOwner::Human(_))
                    && (active.is_some() || boundary.is_some())
                {
                    active_owners += 1;
                }
                if let Some(crossing) = active {
                    let owner = actor.owner.owner;
                    if retained.len() >= MAX_REQUESTS && !retained.contains_key(&owner) {
                        complete = false;
                        break;
                    }
                    if retained.insert(owner, crossing) != Some(crossing) {
                        local.insert(Sweep::occupied(map, crossing, actor), roundabout);
                    }
                }
                let Some(boundary) =
                    boundary.filter(|b| retained.get(&actor.owner.owner) != Some(&b.crossing))
                else {
                    continue;
                };
                let role = match actor.owner.owner {
                    EntryOwner::Human(_) => ApproachRole::Yield,
                    EntryOwner::Vehicle(_) => {
                        let Some(lane) = map.get(boundary.crossing.from_lane()) else {
                            continue;
                        };
                        map.junction_rules(junction)
                            .and_then(|rules| rules.role(lane.parent))
                            .unwrap_or(if mode == LightPolicy::StopSigns {
                                ApproachRole::Stop
                            } else {
                                ApproachRole::Yield
                            })
                    }
                };
                requests.push(EntryRequest {
                    user: actor.owner,
                    crossing: boundary.crossing,
                    role,
                    boundary,
                    speed: actor.speed,
                });
            }
            if !complete || active_owners > MAX_LOCAL_OWNERS {
                deferred.insert(junction);
                continue;
            }
            frame.reserve(
                map,
                &state.waiting,
                &mut waiting,
                tick,
                local,
                &vehicles,
                &recoveries,
                requests,
                junction,
                outbound_fire,
            );
        }
        // Keep the arbitration age across a dense sample. A Stop claimant
        // must establish uninterrupted dwell again after the deferral.
        for (&owner, &clock) in &state.waiting {
            if waiting.len() >= MAX_REQUESTS {
                break;
            }
            // Only an actor that still holds its approach keeps its age, as in a loaded save.
            if deferred.contains(&clock.crossing.turn.parent)
                && clock_approach(map, world, grid, &retained, owner, &clock).is_some()
            {
                waiting.entry(owner).or_insert(WaitClock {
                    seen: tick,
                    stopped_since: None,
                    ..clock
                });
            }
        }
        // A driver on its way into a ring keeps the age it was granted its entry at, until it
        // has merged.
        for (&owner, &clock) in &state.waiting {
            if waiting.len() >= MAX_REQUESTS {
                break;
            }
            if !waiting.contains_key(&owner)
                && retained.get(&owner) == Some(&clock.crossing)
                && merge_pending(map, world, owner, clock.crossing)
            {
                waiting.insert(
                    owner,
                    WaitClock {
                        seen: tick,
                        stopped_since: None,
                        ..clock
                    },
                );
            }
        }
        state.replace_waiting(waiting);
        state.replace_crossings(retained);
        frame
    }

    fn reserve(
        &mut self,
        map: &Map,
        previous: &BTreeMap<EntryOwner, WaitClock>,
        waiting: &mut BTreeMap<EntryOwner, WaitClock>,
        tick: u64,
        occupied: &mut Sweeps<'_>,
        vehicles: &[&Actor<'_>],
        recoveries: &[Recovery<'_>],
        requests: Vec<EntryRequest>,
        junction: IntersectionID,
        outbound_fire: &impl Fn(VehicleID) -> bool,
    ) {
        let roundabout = map.is_yield_roundabout(junction);
        let mut work = MAX_TURN_SEGMENT_PAIRS;
        for recovery in recoveries {
            if recovery_can_move(map, junction, recovery, vehicles, &mut work) {
                self.recoveries.insert(recovery.owner.owner, junction);
            }
        }
        let mut eligible = Vec::new();
        let mut heads = BTreeMap::new();
        for request in &requests {
            if matches!(request.user.owner, EntryOwner::Vehicle(_)) {
                let candidate = (request.boundary.distance, request.user.owner);
                let head = heads
                    .entry(request.crossing.from_lane())
                    .or_insert(candidate);
                if candidate < *head {
                    *head = candidate;
                }
            }
        }
        for request in requests {
            let owner = request.user.owner;
            let crossing = request.crossing;
            if matches!(owner, EntryOwner::Vehicle(_)) && heads[&crossing.from_lane()].1 != owner {
                self.denied.insert(owner, HoldReason::Conflict);
                continue;
            }
            if waiting.len() >= MAX_REQUESTS && !waiting.contains_key(&owner) {
                self.denied.insert(owner, HoldReason::Conflict);
                continue;
            }
            let clock = previous.get(&owner).filter(|clock| {
                clock.crossing == crossing
                    && (clock.seen == tick || clock.seen.checked_add(1) == Some(tick))
            });
            let eligible_since = clock.map_or(tick, |clock| clock.eligible_since);
            let stopped_since = (request.boundary.distance <= HOLD_TOLERANCE
                && request.speed.abs() <= 0.2)
                .then(|| clock.and_then(|clock| clock.stopped_since).unwrap_or(tick));
            waiting.insert(
                owner,
                WaitClock {
                    crossing,
                    seen: tick,
                    eligible_since,
                    stopped_since,
                },
            );
            if request.role == ApproachRole::Stop
                && !stopped_since.is_some_and(|since| tick.saturating_sub(since) >= STOP_DWELL)
            {
                self.denied.insert(owner, HoldReason::StopDwell);
                continue;
            }
            let unaged = tick.saturating_sub(eligible_since) < AGE_PRIORITY;
            eligible.push((
                unaged,
                unaged.then_some(request.role),
                !unaged || !matches!(owner, EntryOwner::Vehicle(id) if outbound_fire(id)),
                eligible_since,
                owner,
                request,
            ));
        }
        eligible
            .sort_unstable_by_key(|&(unaged, role, emergency, since, owner, _)| {
                (unaged, role, emergency, since, owner)
            });
        let mut aged_holds = Sweeps::default();
        let mut pedestrian_gaps = Vec::new();
        if roundabout {
            pedestrian_gaps.extend(occupied.vehicles.iter().copied().filter(|vehicle| {
                vehicle.footprint.is_some_and(|body| {
                    map.get(junction)
                        .and_then(|inter| inter.raw_turn(vehicle.crossing.turn))
                        .is_some_and(|turn| {
                            body.middle()
                                .is_close(turn.points.first(), vehicle.owner.half_extent + GAP)
                        })
                })
            }));
        }
        if roundabout {
            // While a crossing group is on the zebra, close it to new starts
            // once a vehicle is waiting nearby. The group keeps moving, and
            // the next driver can use the first gap it leaves.
            for &(_, _, _, since, owner, ref request) in &eligible {
                if !matches!(owner, EntryOwner::Vehicle(_))
                    || request.speed > 0.2
                    || request.boundary.distance > PEDESTRIAN_GAP_APPROACH
                    || tick - since < PEDESTRIAN_GAP_AGE
                {
                    continue;
                }
                let sweep = Sweep::pending(request.user, request.crossing, request.speed);
                if occupied.walkers.iter().any(|&walker| {
                    !matches!(walker.remaining, Some((_, [])))
                        && crosswalk_gap_conflicts(map, walker, sweep, &mut work)
                }) {
                    pedestrian_gaps.push(sweep);
                }
            }
        }
        for (unaged, _, _, _, owner, request) in eligible {
            let sweep = Sweep::pending(request.user, request.crossing, request.speed);
            if matches!(owner, EntryOwner::Vehicle(_)) {
                match receiving_room(map, &request, vehicles, &mut work) {
                    Some(true) => {}
                    Some(false) => {
                        self.denied.insert(owner, HoldReason::ExitFull);
                        continue;
                    }
                    None => {
                        self.denied.insert(owner, HoldReason::Conflict);
                        continue;
                    }
                }
            }
            if roundabout
                && matches!(owner, EntryOwner::Vehicle(_))
                && request.speed <= 0.2
                && request.boundary.distance <= PEDESTRIAN_GAP_APPROACH
                && tick - waiting[&owner].eligible_since >= PEDESTRIAN_GAP_AGE
            {
                // A queued driver gets a gap between crossing groups.
                // Walkers already on the crossing keep their protection.
                pedestrian_gaps.push(sweep);
            }
            if !request.boundary.reached_by(request.speed * DELTA) {
                continue;
            }
            if aged_holds
                .conflict_owner(map, sweep, roundabout, &mut work)
                .is_some()
                || (roundabout
                    && matches!(owner, EntryOwner::Human(_))
                    && pedestrian_gaps
                        .iter()
                        .any(|&vehicle| crosswalk_gap_conflicts(map, sweep, vehicle, &mut work)))
            {
                self.denied.insert(owner, HoldReason::Conflict);
                continue;
            }
            let recovery_conflict = matches!(owner, EntryOwner::Vehicle(_))
                && recoveries
                    .iter()
                    .any(|recovery| recovery_conflicts(map, sweep, recovery, &mut work));
            let conflict = if recovery_conflict {
                None
            } else {
                occupied.conflict_owner(map, sweep, roundabout, &mut work)
            };
            if recovery_conflict || conflict.is_some() {
                self.denied.insert(owner, HoldReason::Conflict);
                if !unaged {
                    if !roundabout || matches!(owner, EntryOwner::Human(_)) {
                        aged_holds.insert(
                            Sweep {
                                waiting_at_curb: roundabout,
                                ..sweep
                            },
                            roundabout,
                        );
                    }
                }
            } else {
                occupied.insert(sweep, roundabout);
                self.grants.insert(owner, sweep.crossing);
            }
        }
    }

    pub(crate) fn permits_recovery(&self, owner: EntryOwner, junction: IntersectionID) -> bool {
        self.recoveries.get(&owner) == Some(&junction)
    }

    pub(crate) fn denial(&self, id: VehicleID) -> Option<HoldReason> {
        self.denied.get(&EntryOwner::Vehicle(id)).copied()
    }

    /// A grant is consumed only when the user would move their nose past the hold point.
    pub(crate) fn try_enter(
        &mut self,
        map: &Map,
        state: &mut JunctionAdmission,
        owner: EntryOwner,
        boundary: &EntryBoundary,
        on_initial_approach: bool,
    ) -> Result<(), HoldReason> {
        if !boundary.valid {
            return Err(HoldReason::InvalidTraversal);
        }
        if !boundary.controlled {
            return Ok(());
        }
        if !boundary.bounded {
            return Err(HoldReason::Conflict);
        }
        if map.has_mini(boundary.crossing.turn.parent) {
            if state.mini.claims.get(&owner).is_some_and(|claim| {
                self.mini.valid_claims.contains(&owner)
                    && claim.crossing == boundary.crossing
                    && claim.phase == MiniPhase::Entry
            }) {
                return Ok(());
            }
            let Some(claim) = self.mini.grants.remove(&owner) else {
                return Err(self
                    .denied
                    .get(&owner)
                    .copied()
                    .unwrap_or(HoldReason::Conflict));
            };
            if claim.crossing != boundary.crossing || state.mini.claims.contains_key(&owner) {
                return Err(HoldReason::Conflict);
            }
            state.mini.waiting.remove(&owner);
            state.mini.insert(claim);
            return Ok(());
        }
        if on_initial_approach && state.crossings.get(&owner) == Some(&boundary.crossing) {
            return Ok(());
        }
        if self.grants.get(&owner) != Some(&boundary.crossing) {
            return Err(self
                .denied
                .get(&owner)
                .copied()
                .unwrap_or(HoldReason::Conflict));
        }
        if state.crossings.len() >= MAX_REQUESTS && !state.crossings.contains_key(&owner) {
            return Err(HoldReason::Conflict);
        }
        self.grants.remove(&owner);
        // A driver that enters a ring keeps its clock until it has merged: the ring orders the
        // drivers converging on one port by it.
        if !matches!(owner, EntryOwner::Vehicle(_))
            || !map.is_yield_roundabout(boundary.crossing.turn.parent)
        {
            state.remove_waiting(owner);
        }
        state.insert_crossing(owner, boundary.crossing);
        Ok(())
    }
}

fn receiving_room(
    map: &Map,
    request: &EntryRequest,
    vehicles: &[&Actor<'_>],
    work: &mut usize,
) -> Option<bool> {
    let lane = map.get(request.crossing.to_lane())?;
    let needed = request.user.half_extent * 2.0 + GAP;
    if lane.points.length() < needed {
        return Some(false);
    }
    let start = lane.points.first();
    for actor in vehicles {
        *work = work.checked_sub(1)?;
        if actor.owner.owner == request.user.owner
            || (map.is_yield_roundabout(request.crossing.turn.parent)
                && (actor.speed > 0.5
                    || actor.itinerary.get_travers().is_none_or(|step| {
                        step.kind != TraverseKind::Lane(request.crossing.to_lane())
                    })))
            || !start
                .xy()
                .is_close(actor.position.xy(), needed + actor.owner.half_extent + 3.0)
        {
            continue;
        }
        // Model the footprint as an oriented capsule. Sweep only the storage
        // needed from the lane entrance and retain the deck separation.
        let body = actor.direction.xy().z0() * (actor.owner.half_extent - VEHICLE_BODY_RADIUS);
        let scale = |p: Vec3| p.xy().z(p.z * 2.0);
        let vehicle = Segment3::new(scale(actor.position - body), scale(actor.position + body));
        let mut remaining = needed;
        for segment in lane.points.segments() {
            *work = work.checked_sub(1)?;
            let length = segment.src.distance(segment.dst);
            if length == 0.0 {
                continue;
            }
            let tangent = segment.vec() / length;
            let storage_length = remaining.min(length);
            let center = (actor.position - segment.src).dot(tangent);
            let extent = body.dot(tangent).abs() + VEHICLE_BODY_RADIUS;
            // The entrance and its far edge are transverse cuts. Side
            // clearance must not inflate a bumper's longitudinal extent.
            if center + extent >= 0.0 && center - extent < storage_length {
                let end = segment.src + tangent * storage_length;
                let storage = Segment3::new(scale(segment.src), scale(end));
                if segments_close(
                    vehicle,
                    storage,
                    (VEHICLE_BODY_RADIUS + lane.kind.width() * 0.5).powi(2),
                ) {
                    return Some(false);
                }
            }
            remaining -= length;
            if remaining <= 0.0 {
                break;
            }
        }
    }
    Some(true)
}

fn at_directed_approach(map: &Map, crossing: Crossing, actor: &Actor<'_>) -> bool {
    let Some(lane) = map.get(crossing.from_lane()) else {
        return false;
    };
    if lane.points.len() > MAX_PATH_POINTS {
        return false;
    }
    let Some(current) = actor.itinerary.get_travers() else {
        return false;
    };
    let endpoint = match current.dir {
        TraverseDirection::Forward => lane.points.last(),
        TraverseDirection::Backward => lane.points.first(),
    };
    let Some(terminal) = actor.itinerary.local_path().first() else {
        return false;
    };
    if follows_walking_turn(map, *current, crossing) {
        let entry = lane.get_inter_node_pos(crossing.turn.parent);
        return terminal.is_close(entry, 0.05)
            && current.raw_points(map).is_some_and(|points| {
                points.len() <= MAX_PATH_POINTS
                    && points.project_dist2(actor.position) <= 0.8f32.powi(2)
            });
    }
    current.kind.is_lane()
        && terminal.is_close(endpoint, 0.05)
        && lane.points.project(actor.position).is_close(actor.position, 0.8)
}

fn still_occupies(map: &Map, crossing: Crossing, actor: &Actor<'_>) -> bool {
    let Some(turn) = map
        .get(crossing.turn.parent)
        .and_then(|inter| inter.raw_turn(crossing.turn))
    else {
        return false;
    };
    if actor.itinerary.is_pedestrian_egress() {
        return false;
    }
    let proper_mode = match actor.owner.owner {
        EntryOwner::Human(_) => {
            turn.kind == TurnKind::Crosswalk
                || (turn.kind == TurnKind::WalkingCorner
                    && !map.is_yield_roundabout(crossing.turn.parent))
        }
        EntryOwner::Vehicle(_) => turn.kind == TurnKind::Driving,
    };
    if !proper_mode || turn.points.len() > MAX_PATH_POINTS {
        return false;
    }
    let Some(&current) = actor.itinerary.get_travers() else {
        return false;
    };
    let position = actor.position;
    let half_extent = actor.owner.half_extent;
    if Crossing::from_traversal(current) == Some(crossing) {
        return turn.points.project(position).distance(position) <= half_extent + GAP;
    }
    let after_crosswalk =
        turn.kind == TurnKind::Crosswalk && follows_crosswalk_onto_corner(map, crossing, current);
    if !current.kind.is_lane() && !after_crosswalk && !follows_walking_turn(map, current, crossing)
    {
        return false;
    }
    if !after_crosswalk && current.destination_lane() == crossing.from_lane() {
        let entry = if crossing.backwards {
            turn.points.last()
        } else {
            turn.points.first()
        };
        return entry.distance(position) < half_extent
            && at_directed_approach(map, crossing, actor)
            && actor.boundary(map).is_some_and(|boundary| {
                boundary.crossing == crossing && boundary.valid && boundary.overlaps
            });
    }
    if !after_crosswalk
        && (current.destination_lane() != crossing.to_lane()
            || current.destination_intersection(map.lanes()) == Some(crossing.turn.parent))
    {
        return false;
    }
    let exit = if crossing.backwards {
        turn.points.first()
    } else {
        turn.points.last()
    };
    exit.distance(position) <= half_extent + GAP
}

fn follows_crosswalk_onto_corner(map: &Map, crossing: Crossing, current: Traversable) -> bool {
    Crossing::from_traversal(current).is_some_and(|corner| {
        corner.turn.parent == crossing.turn.parent
            && corner.from_lane() == crossing.to_lane()
            && turn_kind(map, corner.turn) == Some(TurnKind::WalkingCorner)
    })
}

fn recovery_can_move(
    map: &Map,
    junction: IntersectionID,
    recovery: &Recovery<'_>,
    vehicles: &[&Actor<'_>],
    work: &mut usize,
) -> bool {
    let mut position = recovery.position;
    let mut distance = recovery.speed.max(0.0) * DELTA;
    for &next in recovery.path.iter().rev() {
        let offset = next - position;
        let movement = Segment3::new(position, position + offset.cap_magnitude(distance));
        for vehicle in vehicles {
            if *work == 0 {
                return false;
            }
            *work -= 1;
            let body = vehicle.direction * (vehicle.owner.half_extent - VEHICLE_BODY_RADIUS);
            let footprint = Segment3::new(vehicle.position - body, vehicle.position + body);
            // Pad the current footprint by the distance the car could move
            // before the next barrier, even if its path bends.
            let radius = recovery.owner.half_extent + VEHICLE_BODY_RADIUS;
            let mut travel = vehicle.speed.max(0.0) * DELTA;
            if !segments_close(movement, footprint, (radius + travel).powi(2)) {
                continue;
            }
            if let Some(boundary) = vehicle.boundary(map).filter(|boundary| {
                boundary.controlled
                    && boundary.valid
                    && !boundary.overlaps
                    && boundary.crossing.turn.parent == junction
                    && boundary.reached_by(travel)
            }) {
                let sweep = Sweep::pending(vehicle.owner, boundary.crossing, vehicle.speed);
                if recovery_conflicts(map, sweep, recovery, work) {
                    // The same recovery sweep will stop this approach at its hold point.
                    travel = boundary.distance;
                }
            }
            if !segments_close(movement, footprint, (radius + travel).powi(2)) {
                continue;
            }
            // A walker already in contact can step away from a stopped car.
            // At equal distance along the body, only permit steps towards its end.
            let away = movement.src - footprint.project(movement.src);
            let step = movement.vec();
            let ending_gap = movement.dst.distance2(footprint.project(movement.dst));
            if travel > HOLD_TOLERANCE
                || away.dot(step) < 0.0
                || (ending_gap <= away.mag2() && (movement.src - vehicle.position).dot(step) <= 0.0)
            {
                return false;
            }
        }
        distance -= offset.mag();
        if distance <= 0.0 {
            break;
        }
        position = next;
    }
    true
}

fn remaining_segments(position: Vec3, path: &[Vec3]) -> impl Iterator<Item = Segment3> + '_ {
    let next = path.iter().rev().copied();
    let stationary = path.is_empty().then_some(Segment3::new(position, position));
    stationary.into_iter().chain(
        std::iter::once(position)
            .chain(next.clone())
            .zip(next)
            .map(|(a, b)| Segment3::new(a, b)),
    )
}

fn recovery_conflicts(
    map: &Map,
    vehicle: Sweep<'_>,
    recovery: &Recovery<'_>,
    work: &mut usize,
) -> bool {
    let Some(turn) = map
        .get(vehicle.crossing.turn.parent)
        .and_then(|inter| inter.raw_turn(vehicle.crossing.turn))
    else {
        return true;
    };
    if !map.is_yield_roundabout(vehicle.crossing.turn.parent) {
        return sweep_conflicts(
            turn.points.segments(),
            || remaining_segments(recovery.position, recovery.path),
            (vehicle.owner.half_extent + recovery.owner.half_extent + GAP).powi(2),
            work,
        );
    }
    let clearance2 = (VEHICLE_BODY_RADIUS + recovery.owner.half_extent + GAP).powi(2);
    let reach = vehicle.owner.half_extent * 2.0 + GAP + vehicle.speed.powi(2) / 12.0;
    sweep_conflicts(
        prefix(turn.points.segments(), reach),
        || remaining_segments(recovery.position, recovery.path),
        clearance2,
        work,
    )
}

fn prefix(
    segments: impl Iterator<Item = Segment3>,
    mut distance: f32,
) -> impl Iterator<Item = Segment3> {
    segments.map_while(move |segment| {
        if distance <= 0.0 {
            return None;
        }
        let offset = segment.vec();
        let dst = segment.src + offset.cap_magnitude(distance);
        distance -= offset.mag();
        Some(Segment3::new(segment.src, dst))
    })
}

pub(crate) fn roundabout_merge_index(
    turn: &crate::map::Turn,
    ring: crate::map::RoundaboutGeometry,
) -> usize {
    let points = turn.points.as_slice();
    (1..points.len())
        .find(|&i| (points[i].xy().distance(ring.center.xy()) - ring.radius).abs() < 0.025)
        .unwrap_or(points.len() - 1)
}

struct SweepCursor<I: Iterator<Item = Vec3>> {
    points: std::iter::Peekable<I>,
    position: Vec3,
    direction: Vec3,
}

impl<I: Iterator<Item = Vec3>> SweepCursor<I> {
    fn new(points: I, position: Vec3, direction: Vec3) -> Self {
        Self {
            points: points.peekable(),
            position,
            direction,
        }
    }

    fn advance(&mut self, mut distance: f32, body: f32) -> Segment3 {
        let rear = self.position - self.direction * body;
        while let Some(&point) = self.points.peek() {
            let offset = point - self.position;
            let length = offset.mag();
            if length > 0.0 {
                self.direction = offset / length;
            }
            if length > distance {
                self.position += self.direction * distance;
                break;
            }
            self.position = point;
            self.points.next();
            distance -= length;
        }
        Segment3::new(rear, self.position + self.direction * body)
    }
}

fn roundabout_apron_conflict(
    entry: &crate::map::Turn,
    other: &crate::map::Turn,
    first: Sweep<'_>,
    second: Sweep<'_>,
    work: &mut usize,
) -> bool {
    const APRON_SECONDS: f32 = 0.25;
    if *work == 0 {
        return true;
    }
    *work -= 1;
    let Some(direction) = entry.points.first_dir() else {
        return true;
    };
    let Some(other_direction) = other.points.first_dir() else {
        return true;
    };
    let position = entry.points.first() - direction * first.owner.half_extent;
    let (other_position, other_direction) = second.footprint.map_or(
        (
            other.points.first() - other_direction * second.owner.half_extent,
            other_direction,
        ),
        |body| {
            (
                body.middle(),
                body.vec().try_normalize().unwrap_or(other_direction),
            )
        },
    );
    let entry_path = entry.points.as_slice();
    let other_path = second
        .remaining
        .map_or(other.points.as_slice(), |(_, path)| path);
    let other_points = (0..other_path.len()).map(|index| {
        if second.remaining.is_some() {
            other_path[other_path.len() - 1 - index]
        } else {
            other_path[index]
        }
    });
    let mut entry_cursor = SweepCursor::new(entry_path.iter().copied(), position, direction);
    let mut other_cursor = SweepCursor::new(other_points, other_position, other_direction);
    let advance_speed = |speed: f32, extent: f32| {
        let target = if extent > super::VehicleKind::Car.width() * 0.5 {
            7.2
        } else {
            9.0
        };
        speed + (target - speed).clamp(-6.0 * APRON_SECONDS, 2.5 * APRON_SECONDS)
    };
    let first_body = first.owner.half_extent - VEHICLE_BODY_RADIUS;
    let second_body = second.owner.half_extent - VEHICLE_BODY_RADIUS;
    let clearance2 = (VEHICLE_BODY_RADIUS * 2.0 + GAP).powi(2);
    if second.remaining.is_none() && first.crossing.from_lane() == second.crossing.from_lane() {
        return true;
    }
    // The entry reservation covers the immediate movement across the
    // zebra. The road controller arbitrates the later merge at the ring.
    let speed = advance_speed(first.speed, first.owner.half_extent);
    let other_speed = if second.footprint.is_none() {
        advance_speed(second.speed, second.owner.half_extent)
    } else {
        second.speed
    };
    let first_segment = entry_cursor.advance(speed * APRON_SECONDS, first_body);
    let second_segment = other_cursor.advance(other_speed * APRON_SECONDS, second_body);
    segments_close(first_segment, second_segment, clearance2)
}

fn crosswalk_gap_conflicts(
    map: &Map,
    walker: Sweep<'_>,
    vehicle: Sweep<'_>,
    work: &mut usize,
) -> bool {
    let Some(intersection) = map.get(walker.crossing.turn.parent) else {
        return true;
    };
    let Some((walk, drive)) = intersection
        .raw_turn(walker.crossing.turn)
        .zip(intersection.raw_turn(vehicle.crossing.turn))
    else {
        return true;
    };
    let clearance = walker.owner.half_extent + VEHICLE_BODY_RADIUS + GAP;
    sweep_conflicts(
        walk.points.segments(),
        || {
            prefix(
                drive.points.segments(),
                vehicle.owner.half_extent * 2.0 + GAP,
            )
        },
        clearance.powi(2),
        work,
    )
}

fn crosswalk_launch(turn: &crate::map::Turn, crossing: Crossing) -> Segment3 {
    const LAUNCH_DISTANCE: f32 = 2.0;
    let (from, to) = if crossing.backwards {
        (turn.points.last(), turn.points.first())
    } else {
        (turn.points.first(), turn.points.last())
    };
    Segment3::new(from, from + (to - from).cap_magnitude(LAUNCH_DISTANCE))
}

fn roundabout_conflicts(map: &Map, first: Sweep<'_>, second: Sweep<'_>, work: &mut usize) -> bool {
    if *work == 0 {
        return true;
    }
    *work -= 1;
    if first.owner.owner == second.owner.owner {
        return false;
    }
    let Some(intersection) = map.get(first.crossing.turn.parent) else {
        return true;
    };
    let Some((a, b)) = intersection
        .raw_turn(first.crossing.turn)
        .zip(intersection.raw_turn(second.crossing.turn))
    else {
        return true;
    };
    let first_is_vehicle = matches!(first.owner.owner, EntryOwner::Vehicle(_));
    let second_is_vehicle = matches!(second.owner.owner, EntryOwner::Vehicle(_));
    match (first_is_vehicle, second_is_vehicle) {
        (true, true) => {
            if first.speed * DELTA > first.owner.half_extent {
                return conflicts(map, first, second, work);
            }
            roundabout_apron_conflict(a, b, first, second, work)
        }
        (true, false) => {
            let margin = GAP * (first.speed / 3.0).clamp(0.25, 1.0);
            let reach = first.owner.half_extent * 2.0 + margin;
            let clearance2 = (VEHICLE_BODY_RADIUS + second.owner.half_extent + margin).powi(2);
            if let Some((position, path)) = second.remaining {
                use super::VehicleKind;
                let kind = if first.owner.half_extent == VehicleKind::Car.width() * 0.5 {
                    VehicleKind::Car
                } else if first.owner.half_extent == VehicleKind::Truck.width() * 0.5 {
                    VehicleKind::Truck
                } else {
                    VehicleKind::Bus
                };
                let speed = first.speed;
                let duration = 2.0 * reach
                    / (speed + (speed * speed + 2.0 * kind.acceleration() * reach).sqrt());
                return sweep_conflicts(
                    prefix(a.points.segments(), reach),
                    || {
                        prefix(
                            remaining_segments(position, path),
                            (second.speed * duration).max(0.01),
                        )
                    },
                    clearance2,
                    work,
                );
            }
            if second.waiting_at_curb {
                return sweep_conflicts(
                    prefix(a.points.segments(), reach),
                    || std::iter::once(crosswalk_launch(b, second.crossing)),
                    clearance2,
                    work,
                );
            }
            sweep_conflicts(
                prefix(a.points.segments(), reach),
                || b.points.segments(),
                clearance2,
                work,
            )
        }
        (false, true) => {
            let launch = crosswalk_launch(a, first.crossing);
            let clearance2 = (first.owner.half_extent + VEHICLE_BODY_RADIUS + GAP).powi(2);
            if let Some(footprint) = second.footprint {
                if sweep_conflicts(
                    std::iter::once(launch),
                    || std::iter::once(footprint),
                    clearance2,
                    work,
                ) {
                    return true;
                }
            }
            if let Some((position, path)) = second.remaining {
                let reach = second.speed.powi(2) / 12.0 + second.owner.half_extent + GAP;
                return sweep_conflicts(
                    std::iter::once(launch),
                    || prefix(remaining_segments(position, path), reach),
                    clearance2,
                    work,
                );
            }
            let reach = second.owner.half_extent * 2.0 + GAP;
            sweep_conflicts(
                std::iter::once(launch),
                || prefix(b.points.segments(), reach),
                clearance2,
                work,
            )
        }
        (false, false) => false,
    }
}

fn conflicts(map: &Map, first: Sweep<'_>, second: Sweep<'_>, work: &mut usize) -> bool {
    if *work == 0 {
        return true;
    }
    *work -= 1;
    if first.owner.owner == second.owner.owner {
        return false;
    }
    if (second.remaining.is_none() && first.crossing.from_lane() == second.crossing.from_lane())
        || first.crossing.to_lane() == second.crossing.to_lane()
    {
        return true;
    }
    let Some(intersection) = map.get(first.crossing.turn.parent) else {
        return true;
    };
    let Some((a, b)) = intersection
        .raw_turn(first.crossing.turn)
        .zip(intersection.raw_turn(second.crossing.turn))
    else {
        return true;
    };
    let clearance2 = (first.owner.half_extent + second.owner.half_extent + GAP).powi(2);
    if let Some((position, path)) = second.remaining {
        sweep_conflicts(
            remaining_segments(position, path),
            || a.points.segments(),
            clearance2,
            work,
        )
    } else {
        sweep_conflicts(
            a.points.segments(),
            || b.points.segments(),
            clearance2,
            work,
        )
    }
}

fn sweep_conflicts<Other: Iterator<Item = Segment3>>(
    segments: impl Iterator<Item = Segment3>,
    other: impl Fn() -> Other,
    clearance2: f32,
    work: &mut usize,
) -> bool {
    for a in segments {
        for b in other() {
            if *work == 0 {
                return true;
            }
            *work -= 1;
            if segments_close(a, b, clearance2) {
                return true;
            }
        }
    }
    false
}

pub(crate) fn segments_close(a: Segment3, b: Segment3, clearance2: f32) -> bool {
    if [a.src, a.dst]
        .iter()
        .any(|&p| b.project(p).distance2(p) <= clearance2)
        || [b.src, b.dst]
            .iter()
            .any(|&p| a.project(p).distance2(p) <= clearance2)
    {
        return true;
    }
    let a_dir = a.vec();
    let b_dir = b.vec();
    let normal = a_dir.cross(b_dir);
    let normal2 = normal.mag2();
    let offset = b.src - a.src;
    if normal2 == 0.0 || offset.dot(normal).powi(2) > clearance2 * normal2 {
        return false;
    }
    let range = 0.0..=normal2;
    range.contains(&offset.cross(b_dir).dot(normal))
        && range.contains(&offset.cross(a_dir).dot(normal))
}

#[cfg(test)]
#[test]
fn p7_junction_conflict_respects_crossing_decks_and_segment_interiors() {
    use geom::vec3;

    let route = Segment3::new(vec3(-10.0, 0.0, 0.0), vec3(10.0, 0.0, 0.0));
    let crossing = |deck| Segment3::new(vec3(0.0, -10.0, deck), vec3(0.0, 10.0, deck));
    assert!(segments_close(route, crossing(0.0), 0.25));
    assert!(!segments_close(route, crossing(6.0), 0.25));
    let disjoint = Segment3::new(vec3(-10.0, 4.0, 0.0), vec3(10.0, 4.0, 0.0));
    assert!(!segments_close(route, disjoint, 4.0));
}

#[cfg(test)]
impl JunctionAdmission {
    pub(crate) fn take_wait_reset_visits() -> usize {
        WAIT_RESET_VISITS.take()
    }

    pub(crate) fn seed_vehicle_wait(&mut self, vehicle: VehicleID, turn: TurnID, tick: u64) {
        let owner = EntryOwner::Vehicle(vehicle);
        self.remove_waiting(owner);
        self.waiting_owners
            .entry(turn.parent)
            .or_default()
            .insert(owner);
        self.waiting.insert(
            owner,
            WaitClock {
                crossing: Crossing {
                    turn,
                    backwards: false,
                },
                seen: tick,
                eligible_since: 0,
                stopped_since: Some(0),
            },
        );
    }

    pub(crate) fn seed_saved_vehicle_claim(&mut self, vehicle: VehicleID, turn: TurnID, tick: u64) {
        let owner = EntryOwner::Vehicle(vehicle);
        let crossing = Crossing {
            turn,
            backwards: false,
        };
        self.insert_crossing(owner, crossing);
        self.seed_vehicle_wait(vehicle, turn, tick);
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum MiniPhase {
    Entry,
    Merge,
    Circulating,
    LeavingTurn,
    Crosswalk,
    Exit,
    Recovery,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct MiniClaim {
    owner: EntryOwner,
    crossing: Crossing,
    phase: MiniPhase,
    geometry: u64,
    receiving: Option<[f32; 2]>,
    granted_at: u64,
    eligible_since: u64,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
pub(crate) struct MiniContinuation {
    pub(crate) owner: EntryOwner,
    claim: Option<MiniClaim>,
    wait: Option<WaitClock>,
    scans: [Option<CrowdedScan>; 3],
    step: Option<MiniStepProbe>,
}

#[derive(Clone, Default)]
struct MiniAdmission {
    claims: BTreeMap<EntryOwner, MiniClaim>,
    by_junction: BTreeMap<IntersectionID, BTreeSet<EntryOwner>>,
    by_exit: BTreeMap<LaneID, BTreeSet<EntryOwner>>,
    waiting: BTreeMap<EntryOwner, WaitClock>,
    work: MiniWork,
    geometry: MiniSweepCache,
    crowded: BTreeMap<(EntryOwner, Crossing, MiniProbe), CrowdedScan>,
    steps: BTreeMap<EntryOwner, MiniStepProbe>,
    budgets: BTreeMap<IntersectionID, MiniTickBudget>,
}

impl MiniAdmission {
    fn insert(&mut self, claim: MiniClaim) {
        self.by_junction
            .entry(claim.crossing.turn.parent)
            .or_default()
            .insert(claim.owner);
        if claim.receiving.is_some() {
            self.by_exit
                .entry(claim.crossing.to_lane())
                .or_default()
                .insert(claim.owner);
        }
        self.claims.insert(claim.owner, claim);
    }

    fn claims_at(&self, junction: IntersectionID) -> impl Iterator<Item = &MiniClaim> {
        self.by_junction
            .get(&junction)
            .into_iter()
            .flatten()
            .map(|owner| &self.claims[owner])
    }
}

#[derive(Clone, Default)]
struct MiniSweepCache {
    revision: Option<(u64, (u64, u64))>,
    sweeps: BTreeMap<(Crossing, u32, bool), Arc<MiniSweep>>,
}

impl MiniSweepCache {
    fn begin(&mut self, map: &Map, active: &BTreeSet<IntersectionID>) {
        let revision = (map.identity(), map.directed_route_revision());
        if self.revision.replace(revision) != Some(revision) {
            self.sweeps.clear();
        } else {
            self.sweeps
                .retain(|(crossing, _, _), _| active.contains(&crossing.turn.parent));
        }
    }

    fn sweep(
        &mut self,
        map: &Map,
        crossing: Crossing,
        mover: MovingOwner,
    ) -> Option<Arc<MiniSweep>> {
        use std::collections::btree_map::Entry;
        let key = (
            crossing,
            mover.half_extent.to_bits(),
            matches!(mover.owner, EntryOwner::Vehicle(_)),
        );
        match self.sweeps.entry(key) {
            Entry::Occupied(entry) => Some(Arc::clone(entry.get())),
            Entry::Vacant(entry) => Some(Arc::clone(
                entry.insert(Arc::new(MiniSweep::new(map, crossing, mover)?)),
            )),
        }
    }
}

/// A sweep uses the body axes along fitted segments and the receiving storage.
/// Extending every segment also covers the swing at polyline vertices.
struct MiniSweep {
    axes: Vec<Segment3>,
    radius: f32,
    geometry: u64,
    receiving: Option<[f32; 2]>,
    turn_axes: usize,
}

impl MiniSweep {
    fn new(map: &Map, crossing: Crossing, mover: MovingOwner) -> Option<Self> {
        let junction = map.get(crossing.turn.parent)?;
        let ring = junction
            .roundabout_geometry()
            .filter(|ring| ring.is_mini())?;
        let turn = junction.raw_turn(crossing.turn)?;
        if !map.allows_turn(crossing.turn) || crossing.backwards && !crossing.turn.bidirectional {
            return None;
        }
        let radius = match (mover.owner, turn.kind) {
            (EntryOwner::Vehicle(_), TurnKind::Driving) => VEHICLE_BODY_RADIUS,
            (EntryOwner::Human(_), TurnKind::Crosswalk) => mover.half_extent,
            _ => return None,
        };
        let [from, to] = [map.get(crossing.from_lane())?, map.get(crossing.to_lane())?];
        if turn.points.len() > MAX_PATH_POINTS
            || from.points.len() > MAX_PATH_POINTS
            || to.points.len() > MAX_PATH_POINTS
        {
            return None;
        }
        let extension = mover.half_extent - radius;
        let mut axes = Vec::new();
        for segment in turn.points.segments() {
            let dir = segment.vec().try_normalize()?;
            axes.push(Segment3::new(
                segment.src - dir * extension,
                segment.dst + dir * extension,
            ));
        }
        let turn_axes = axes.len();
        let mut geometry = Vec::new();
        geometry.extend_from_slice(&ring.radius.to_le_bytes());
        let receiving = if matches!(mover.owner, EntryOwner::Vehicle(_)) {
            let fitted = ring.mini_movement(turn)?;
            let needed = mover.half_extent * 2.0 + GAP;
            if needed > fitted.receiving[1] || needed > to.points.length() {
                return None;
            }
            let mut remaining = needed;
            for segment in to.points.segments() {
                let length = segment.vec().mag();
                let dir = segment.vec().try_normalize()?;
                axes.push(Segment3::new(
                    segment.src,
                    segment.src + dir * remaining.min(length),
                ));
                remaining -= length;
                if remaining <= 0.0 {
                    break;
                }
            }
            Some([0.0, needed])
        } else {
            None
        };
        for axis in &axes {
            for p in [axis.src, axis.dst] {
                if !p.is_finite() {
                    return None;
                }
                for v in [p.x, p.y, p.z] {
                    geometry.extend_from_slice(&(v + 0.0).to_le_bytes());
                }
            }
        }
        Some(Self {
            axes,
            radius,
            geometry: common::hash_u64(geometry),
            receiving,
            turn_axes,
        })
    }

    fn matches(&self, claim: MiniClaim) -> bool {
        self.geometry == claim.geometry && self.receiving == claim.receiving
    }

    fn conflicts(&self, other: &Self, work: &mut usize) -> bool {
        sweep_conflicts(
            self.axes.iter().copied(),
            || other.axes.iter().copied(),
            (self.radius + other.radius + GAP).powi(2),
            work,
        )
    }
}

#[derive(Clone, Copy)]
struct MiniBody {
    owner: Option<EntryOwner>,
    axis: Segment3,
    radius: f32,
}

impl MiniBody {
    fn new(owner: Option<EntryOwner>, position: Vec3, dir: Vec3, half: f32, radius: f32) -> Self {
        let axis = dir
            .try_normalize_to((half - radius).max(0.0))
            .unwrap_or(Vec3::ZERO);
        Self {
            owner,
            axis: Segment3::new(position - axis, position + axis),
            radius,
        }
    }

    fn actor(actor: &Actor<'_>) -> Self {
        let radius = match actor.owner.owner {
            EntryOwner::Vehicle(_) => VEHICLE_BODY_RADIUS,
            EntryOwner::Human(_) => actor.owner.half_extent,
        };
        Self::new(
            Some(actor.owner.owner),
            actor.position,
            actor.direction,
            actor.owner.half_extent,
            radius,
        )
    }
}

#[derive(Default)]
struct MiniFrame {
    grants: BTreeMap<EntryOwner, MiniClaim>,
    areas: BTreeMap<IntersectionID, MiniArea>,
    steps: BTreeMap<EntryOwner, (MiniStepProbe, Poll<bool>)>,
    old_axes: BTreeMap<EntryOwner, Vec3>,
    valid_claims: BTreeSet<EntryOwner>,
    work: MiniWork,
}

#[derive(Clone, Copy, Default)]
pub(crate) struct MiniWork {
    pub(crate) active: usize,
    pub(crate) candidates: usize,
    pub(crate) segment_checks: usize,
    pub(crate) deferred: usize,
}

#[derive(Default)]
struct MiniArea {
    bodies: Vec<MiniBody>,
    complete: bool,
}

struct MiniRequest {
    claim: MiniClaim,
    sweep: Arc<MiniSweep>,
    distance: f32,
    ready: bool,
}

fn mini_body(
    world: &World,
    grid: &TransportGrid,
    handle: flat_spatial::grid::GridHandle,
) -> Option<MiniBody> {
    let (pos, state) = grid.get(handle)?;
    let owner = match grid.collider_owner(world, handle) {
        ColliderOwnerLookup::Owned(TraversalOwner::Vehicle(id)) => Some(EntryOwner::Vehicle(id)),
        ColliderOwnerLookup::Owned(TraversalOwner::Human(id)) => Some(EntryOwner::Human(id)),
        _ => None,
    };
    let actor = owner.and_then(|owner| Actor::get(world, owner));
    Some(actor.as_ref().map(MiniBody::actor).unwrap_or_else(|| {
        let radius = if state.group == TransportationGroup::Vehicles {
            VEHICLE_BODY_RADIUS
        } else {
            state.radius
        };
        MiniBody::new(
            owner,
            pos.z(state.height),
            state.dir.z0(),
            state.radius,
            radius,
        )
    }))
}

fn sample_mini_bodies(
    world: &World,
    grid: &TransportGrid,
    bounds: AABB,
    visit_limit: usize,
    left: &mut usize,
    work: &mut MiniWork,
) -> MiniArea {
    let mut area = MiniArea {
        bodies: Vec::new(),
        complete: true,
    };
    for (count, (handle, pos)) in grid.query(bounds.ll, bounds.ur).enumerate() {
        if *left == 0 {
            area.complete = false;
            break;
        }
        *left -= 1;
        work.candidates += 1;
        if count == visit_limit {
            area.complete = false;
            break;
        }
        if bounds.contains(pos) {
            if let Some(body) = mini_body(world, grid, handle) {
                area.bodies.push(body);
            } else {
                area.complete = false;
            }
        }
    }
    area
}

// Crowded tiles advance independently, so a busy corner cannot hide a head
// on another arm. These samples discover requests; only fresh sweep-local
// occupancy can clear a grant when the broad sample is incomplete.
fn discover_crowded_mini(
    world: &World,
    grid: &TransportGrid,
    bounds: AABB,
    tick: u64,
    budget: &mut usize,
    work: &mut MiniWork,
) -> Vec<MiniBody> {
    let cells = grid.storage();
    let (left, bottom) = cells.cell_id(bounds.ll);
    let (right, top) = cells.cell_id(bounds.ur);
    let cell_count = (left.abs_diff(right) as usize + 1) * (bottom.abs_diff(top) as usize + 1);
    let slice = (MAX_ROUNDABOUT_CANDIDATES / cell_count).max(1);
    let mut bodies = Vec::new();
    for y in bottom..=top {
        for x in left..=right {
            let Some(cell) = cells.cell((x, y)).filter(|cell| !cell.objs.is_empty()) else {
                continue;
            };
            let count = cell.objs.len();
            let start = (tick as usize).wrapping_mul(slice) % count;
            for step in 0..slice.min(count) {
                if *budget == 0 {
                    return bodies;
                }
                *budget -= 1;
                work.candidates += 1;
                let (handle, pos) = cell.objs[(start + step) % count];
                if bounds.contains(pos) {
                    bodies.extend(mini_body(world, grid, handle));
                }
            }
        }
    }
    bodies
}

#[derive(Clone, Copy, Eq, Ord, PartialEq, PartialOrd)]
enum MiniProbe {
    Receiving,
    Movement,
    Continuing,
}

impl MiniProbe {
    const ALL: [Self; 3] = [Self::Receiving, Self::Movement, Self::Continuing];
}

// Scale a slice to the worst-case work for a quarter of the queried population,
// with a small-query floor. The junction's existing segment-pair ceiling also
// caps body visits and axis checks, including rechecks of the completed prefix.
const MINI_SCAN_SLICES: usize = 4;
const MINI_SINGLE_TICK_BODIES: usize = MAX_ROUNDABOUT_CANDIDATES / MINI_SCAN_SLICES;

#[derive(Clone)]
struct MiniTickBudget {
    left: usize,
    scan_count: usize,
}

impl Default for MiniTickBudget {
    fn default() -> Self {
        Self {
            left: MAX_TURN_SEGMENT_PAIRS,
            scan_count: 0,
        }
    }
}

impl MiniTickBudget {
    fn scan(
        &mut self,
        bodies: usize,
        axes: usize,
        run: impl FnOnce(&mut usize) -> Poll<bool>,
    ) -> Poll<bool> {
        // Share the available work across the remaining probes and leave a share
        // for pose and reservation checks. Even under contention a slice can
        // check a whole body whenever there is room in the shared budget.
        let whole_body = axes + 1;
        let share = (self.left / (self.scan_count + 1)).max(whole_body);
        self.scan_count -= 1;
        let slice = self.left.min(share).min(bodies.saturating_mul(whole_body));
        let mut left = slice;
        let result = run(&mut left);
        self.left -= slice - left;
        result
    }
}

#[derive(Clone, Copy, Default, Serialize, Deserialize)]
struct CrowdedScan {
    cell: usize,
    after: Option<GridHandle>,
    seen: u64,
}

struct BodyProbe<'a> {
    axes: &'a [Segment3],
    bounds: AABB,
    height: [f32; 2],
    margin: f32,
}

impl<'a> BodyProbe<'a> {
    fn new(axes: &'a [Segment3], margin: f32) -> Self {
        let bounds = axes
            .iter()
            .map(|axis| axis.flatten().bbox())
            .reduce(|a, b| AABB::new_ll_ur(a.ll.min(b.ll), a.ur.max(b.ur)))
            .expect("mini probe has at least one axis")
            .expand(margin + VEHICLE_LOOKUP_MARGIN);
        let height = axes
            .iter()
            .fold([f32::INFINITY, f32::NEG_INFINITY], |[low, high], axis| {
                [
                    low.min(axis.src.z.min(axis.dst.z)),
                    high.max(axis.src.z.max(axis.dst.z)),
                ]
            });
        Self {
            axes,
            bounds,
            height: [height[0] - margin, height[1] + margin],
            margin,
        }
    }

    fn cells(&self, grid: &TransportGrid) -> impl Iterator<Item = (i32, i32)> + Clone {
        let storage = grid.storage();
        let (left, bottom) = storage.cell_id(self.bounds.ll);
        let (right, top) = storage.cell_id(self.bounds.ur);
        (bottom..=top).flat_map(move |y| (left..=right).map(move |x| (x, y)))
    }

    // Reserve room for a whole body so an axis check never needs its own cursor.
    // Only the visit and the axes actually tested are consumed.
    fn visit(&self, left: &mut usize) -> bool {
        if *left <= self.axes.len() {
            return false;
        }
        *left -= 1;
        true
    }

    fn blocks(
        &self,
        world: &World,
        grid: &TransportGrid,
        owner: EntryOwner,
        handle: GridHandle,
        left: &mut usize,
    ) -> bool {
        let Some((pos, _)) = grid.get(handle) else {
            return true;
        };
        if !self.bounds.contains(pos) {
            return false;
        }
        let Some(body) = mini_body(world, grid, handle) else {
            return true;
        };
        let low = body.axis.src.z.min(body.axis.dst.z);
        let high = body.axis.src.z.max(body.axis.dst.z);
        if body.owner == Some(owner)
            || self.height[1] < low - body.radius
            || self.height[0] > high + body.radius
        {
            return false;
        }
        let clearance = self.margin + body.radius;
        let bounds = body.axis.flatten().bbox().expand(clearance);
        self.axes.iter().any(|&axis| {
            *left -= 1;
            bounds.intersects(&axis.flatten().bbox())
                && axis.src.z.min(axis.dst.z) <= high + clearance
                && axis.src.z.max(axis.dst.z) >= low - clearance
                && segments_close(axis, body.axis, clearance.powi(2))
        })
    }
}

impl CrowdedScan {
    fn includes(&self, cell: usize, handle: GridHandle) -> bool {
        cell < self.cell || cell == self.cell && self.after.is_some_and(|after| handle <= after)
    }

    fn advance(
        &mut self,
        world: &World,
        grid: &TransportGrid,
        owner: EntryOwner,
        probe: &BodyProbe<'_>,
        tick: u64,
        budget: &mut MiniTickBudget,
        work: &mut MiniWork,
    ) -> Poll<bool> {
        if tick.saturating_sub(self.seen) > 1 {
            *self = Self::default();
        }
        self.seen = tick;
        let local = probe
            .cells(grid)
            .filter_map(|cell| grid.mini_cell_handles(cell))
            .map(BTreeSet::len)
            .sum::<usize>();
        let bodies = local.div_ceil(MINI_SCAN_SLICES).max(MINI_SINGLE_TICK_BODIES);
        budget.scan(bodies, probe.axes.len(), |left| {
            self.scan(world, grid, owner, probe, left, work)
        })
    }

    fn scan(
        &mut self,
        world: &World,
        grid: &TransportGrid,
        owner: EntryOwner,
        probe: &BodyProbe<'_>,
        left: &mut usize,
        work: &mut MiniWork,
    ) -> Poll<bool> {
        use std::ops::Bound::{Excluded, Included, Unbounded};

        let cells = probe.cells(grid);
        for (index, cell) in cells.clone().enumerate().take(self.cell + 1) {
            let through = if index < self.cell {
                Unbounded
            } else if let Some(after) = self.after {
                Included(after)
            } else {
                break;
            };
            if let Some(occupants) = grid.mini_cell_handles(cell) {
                for handle in grid.mini_cell_changes(cell, through) {
                    if !probe.visit(left) {
                        // Keep the verified part. Everything from the first
                        // unchecked change becomes ordinary scan work again.
                        self.cell = index;
                        self.after = occupants.range(..handle).next_back().copied();
                        return Poll::Pending;
                    }
                    work.candidates += 1;
                    if occupants.contains(&handle) && probe.blocks(world, grid, owner, handle, left) {
                        self.cell = 0;
                        self.after = None;
                        return Poll::Ready(true);
                    }
                }
            }
        }
        for (index, cell) in cells.enumerate().skip(self.cell) {
            if let Some(occupants) = grid.mini_cell_handles(cell) {
                let start = self.after.map_or(Unbounded, Excluded);
                for &handle in occupants.range((start, Unbounded)) {
                    if !probe.visit(left) {
                        return Poll::Pending;
                    }
                    work.candidates += 1;
                    if probe.blocks(world, grid, owner, handle, left) {
                        return Poll::Ready(true);
                    }
                    self.after = Some(handle);
                }
            }
            self.cell = index + 1;
            self.after = None;
        }
        Poll::Ready(false)
    }

    fn validate(
        &self,
        world: &World,
        grid: &TransportGrid,
        owner: EntryOwner,
        probe: &BodyProbe<'_>,
        tick: u64,
        work: &mut usize,
    ) -> Result<bool, &'static str> {
        if self.seen > tick || self.cell > probe.cells(grid).count() {
            return Err("invalid mini scan cursor");
        }
        if tick.saturating_sub(self.seen) > 1 {
            return Ok(false);
        }
        for (index, cell) in probe.cells(grid).enumerate().take(self.cell + 1) {
            if let Some(occupants) = grid.storage().cell(cell) {
                for &(handle, _) in &occupants.objs {
                    if self.includes(index, handle) {
                        if !probe.visit(work) {
                            return Err("mini validation work exhausted");
                        }
                        if probe.blocks(world, grid, owner, handle, work) {
                            // Post-admission motion can invalidate a previously clear prefix.
                            return Ok(false);
                        }
                    } else {
                        *work = work.checked_sub(1).ok_or("mini validation work exhausted")?;
                    }
                }
            }
        }
        Ok(true)
    }
}

fn sweep_probe(sweep: &MiniSweep, probe: MiniProbe) -> BodyProbe<'_> {
    let start = if probe == MiniProbe::Receiving { sweep.turn_axes } else { 0 };
    BodyProbe::new(&sweep.axes[start..], sweep.radius + GAP)
}

#[derive(Clone, Copy, Serialize, Deserialize)]
struct MiniStepProbe {
    from: Vec3,
    to: Vec3,
    old_axis: Vec3,
}

impl MiniStepProbe {
    const ROUNDING: f32 = 0.0001;
    // Allow steering to settle while a short, fixed step is being checked.
    const HEADING_DRIFT: f32 = super::road::BODY_OVERLAP_TOLERANCE / 16.0;

    fn matches_heading(self, old_axis: Vec3) -> bool {
        self.old_axis.distance(old_axis) <= Self::HEADING_DRIFT
    }

    fn matches(self, other: Self, mover: MovingOwner) -> bool {
        if self.from != other.from || self.to.distance(other.to) > Self::ROUNDING {
            return false;
        }
        let (saved, _) = mini_step_axes(mover, self.from, self.to, Some(self.old_axis));
        let (actual, _) = mini_step_axes(mover, other.from, other.to, Some(other.old_axis));
        let drift = Self::HEADING_DRIFT + Self::ROUNDING;
        saved.into_iter().zip(actual).all(|(a, b)| {
            a.src.distance(b.src) <= drift && a.dst.distance(b.dst) <= drift
        })
    }

    fn bounded(self) -> bool {
        // A step must stay within the local lookup margin. Normal one-tick
        // travel is shorter than this even on the approaches to the mini.
        self.from.distance(self.to) <= VEHICLE_LOOKUP_MARGIN
    }

    fn axes(self, owner: MovingOwner) -> ([Segment3; 3], f32) {
        let (axes, radius) = mini_step_axes(owner, self.from, self.to, Some(self.old_axis));
        let margin = radius - super::road::BODY_OVERLAP_TOLERANCE
            + Self::HEADING_DRIFT + Self::ROUNDING;
        (axes, margin)
    }
}

fn mini_phase(map: &Map, crossing: Crossing, actor: &Actor<'_>) -> Option<MiniPhase> {
    let turn = map.get(crossing.turn.parent)?.raw_turn(crossing.turn)?;
    let position = actor.position;
    let body = MiniBody::actor(actor);
    let touches = turn
        .points
        .segments()
        .any(|segment| segments_close(segment, body.axis, (body.radius + GAP).powi(2)));
    let current = actor
        .itinerary
        .get_travers()
        .copied()
        .and_then(Crossing::from_traversal);
    if actor.itinerary.is_pedestrian_egress() && current == Some(crossing) && touches {
        return Some(MiniPhase::Recovery);
    }
    if current == Some(crossing)
        && (touches
            || turn.points.project_dist2(position) <= (actor.owner.half_extent + GAP).powi(2))
    {
        let ring = map.get(crossing.turn.parent)?.roundabout_geometry()?;
        let Some(movement) = ring.mini_movement(turn) else {
            return Some(MiniPhase::Crosswalk);
        };
        let progress = turn.points.length_at_proj(turn.points.project(position));
        return Some(if progress < movement.merge_at {
            MiniPhase::Merge
        } else if progress < movement.exit_at {
            MiniPhase::Circulating
        } else {
            MiniPhase::LeavingTurn
        });
    }
    if turn.kind == TurnKind::Crosswalk
        && (position.is_close(turn.points.first(), actor.owner.half_extent)
            || position.is_close(turn.points.last(), actor.owner.half_extent))
        && mini_pedestrian_curb_clear(map, position)
    {
        return None;
    }
    let entry = if crossing.backwards {
        turn.points.last()
    } else {
        turn.points.first()
    };
    if position.is_close(entry, actor.owner.half_extent + GAP)
        && actor.boundary(map).is_some_and(|boundary| {
            boundary.crossing == crossing
                && boundary.valid
                && boundary.distance <= HOLD_TOLERANCE
                && at_directed_approach(map, crossing, actor)
        })
    {
        return Some(MiniPhase::Entry);
    }
    // A changed itinerary cannot remove space still occupied by the body.
    touches.then_some(MiniPhase::Exit)
}

/// A walker who reverses on its occupied bidirectional crosswalk keeps the
/// same swept reservation. Only the direction and continuation phase change.
fn continuing_mini_claim(map: &Map, actor: &Actor<'_>, mut claim: MiniClaim) -> Option<MiniClaim> {
    if claim.crossing.turn.bidirectional
        && actor.itinerary.is_pedestrian_egress()
        && actor.itinerary.recovery_path(map, actor.position).is_some()
    {
        if let Some(recovery) = actor
            .itinerary
            .get_travers()
            .copied()
            .and_then(Crossing::from_traversal)
        {
            if recovery.turn == claim.crossing.turn {
                claim.crossing = recovery;
            }
        }
    }
    claim.phase = mini_phase(map, claim.crossing, actor)?;
    Some(claim)
}

impl JunctionFrame {
    fn prepare_minis(
        &mut self,
        world: &World,
        map: &Map,
        grid: &TransportGrid,
        state: &mut MiniAdmission,
        tick: u64,
        driveways: &DrivewayTraffic,
    ) {
        let mut previous = std::mem::take(state);
        let mut active = grid.active_minis().clone();
        active.extend(previous.by_junction.keys().copied());
        state.geometry = std::mem::take(&mut previous.geometry);
        let revision = state.geometry.revision;
        state.geometry.begin(map, &active);
        if state.geometry.revision == revision {
            state.crowded = std::mem::take(&mut previous.crowded);
            state.steps = std::mem::take(&mut previous.steps);
        }

        let mut reserved = BTreeMap::<EntryOwner, (MiniClaim, Arc<MiniSweep>)>::new();
        let mut incomplete = BTreeSet::new();
        for (&owner, &claim) in &previous.claims {
            let Some(actor) = actor_on_grid(world, grid, owner) else {
                continue;
            };
            let Some(claim) = continuing_mini_claim(map, &actor, claim) else {
                continue;
            };
            state.insert(claim);
            if let Some(sweep) = state
                .geometry
                .sweep(map, claim.crossing, actor.owner)
                .filter(|s| s.matches(claim))
            {
                self.mini.valid_claims.insert(owner);
                reserved.insert(owner, (claim, sweep));
            } else {
                incomplete.insert(claim.crossing.turn.parent);
            }
        }

        // Snapshot all local occupancies before selecting any new grant.
        let mut known_heads = BTreeMap::<IntersectionID, Vec<EntryOwner>>::new();
        for (&owner, wait) in &previous.waiting {
            known_heads
                .entry(wait.crossing.turn.parent)
                .or_default()
                .push(owner);
        }
        let mut requests = Vec::new();
        let mut remaining = BTreeMap::new();
        let before_visits = self.mini.work.candidates;
        for junction in active {
            let Some(bounds) = map.mini_runtime_bounds(junction) else {
                continue;
            };
            self.mini.work.active += 1;
            let bounds = bounds.expand(VEHICLE_LOOKUP_MARGIN);
            let mut budget = MiniTickBudget::default();
            let mut area = sample_mini_bodies(
                world,
                grid,
                bounds,
                MAX_ROUNDABOUT_CANDIDATES,
                &mut budget.left,
                &mut self.mini.work,
            );
            area.complete &= !incomplete.contains(&junction);
            if !area.complete {
                self.mini.work.deferred += 1;
            }
            let mut owners: BTreeSet<_> =
                area.bodies.iter().filter_map(|body| body.owner).collect();
            if !area.complete {
                owners.extend(known_heads.get(&junction).into_iter().flatten().copied());
                owners.extend(
                    discover_crowded_mini(
                        world, grid, bounds, tick, &mut budget.left, &mut self.mini.work,
                    )
                    .into_iter()
                    .filter_map(|body| body.owner),
                );
            }
            for owner in owners {
                let Some(actor) = actor_on_grid(world, grid, owner) else {
                    continue;
                };
                let owner = actor.owner.owner;
                if state.claims.contains_key(&owner) {
                    continue;
                }
                if actor.itinerary.egress_junction(map) == Some(junction)
                    && actor.itinerary.recovery_path(map, actor.position).is_some()
                {
                    if let Some(crossing) = actor
                        .itinerary
                        .get_travers()
                        .copied()
                        .and_then(Crossing::from_traversal)
                    {
                        if let Some(sweep) = state.geometry.sweep(map, crossing, actor.owner) {
                            let claim = MiniClaim {
                                owner,
                                crossing,
                                phase: MiniPhase::Recovery,
                                receiving: None,
                                geometry: sweep.geometry,
                                granted_at: tick,
                                eligible_since: tick,
                            };
                            // Recovery starts from occupied space and is selected with the same sweeps.
                            requests.push(MiniRequest {
                                claim,
                                sweep,
                                distance: 0.0,
                                ready: true,
                            });
                        }
                    }
                    continue;
                }
                let Some(boundary) = actor.boundary(map).filter(|boundary| {
                    boundary.crossing.turn.parent == junction && boundary.valid && boundary.bounded
                }) else {
                    continue;
                };
                if !boundary.controlled || !at_directed_approach(map, boundary.crossing, &actor) {
                    continue;
                }
                let Some(sweep) = state.geometry.sweep(map, boundary.crossing, actor.owner) else {
                    self.denied.insert(owner, HoldReason::InvalidTraversal);
                    continue;
                };
                let claim = MiniClaim {
                    owner,
                    crossing: boundary.crossing,
                    phase: MiniPhase::Entry,
                    receiving: sweep.receiving,
                    geometry: sweep.geometry,
                    granted_at: tick,
                    eligible_since: tick,
                };
                let ready = actor.speed <= crate::map::MINI_SPEED_MPS + HOLD_TOLERANCE
                    && boundary.reached_by(actor.speed * DELTA);
                requests.push(MiniRequest {
                    claim,
                    sweep,
                    distance: boundary.distance,
                    ready,
                });
            }
            remaining.insert(junction, budget);
            self.mini.areas.insert(junction, area);
        }

        // One head per directed approach. Requests may age while the controller
        // holds them, including when a whole clear interval has yet to open.
        let mut heads = BTreeMap::new();
        for request in &requests {
            let claim = request.claim;
            if claim.phase == MiniPhase::Entry {
                let head = (ordered_float::OrderedFloat(request.distance), claim.owner);
                let best = heads
                    .entry((claim.crossing.turn.parent, claim.crossing.from_lane()))
                    .or_insert(head);
                *best = (*best).min(head);
            }
        }
        requests.retain(|request| {
            let claim = request.claim;
            claim.phase != MiniPhase::Entry
                || heads[&(claim.crossing.turn.parent, claim.crossing.from_lane())].1 == claim.owner
        });
        for request in &requests {
            let budget = remaining.get_mut(&request.claim.crossing.turn.parent).unwrap();
            budget.scan_count += usize::from(request.sweep.receiving.is_some())
                + usize::from(request.ready);
        }
        for (&owner, (claim, _)) in &reserved {
            if state.steps.contains_key(&owner) {
                remaining.get_mut(&claim.crossing.turn.parent).unwrap().scan_count += 1;
            }
        }

        for (&owner, (claim, _)) in &reserved {
            let Some(actor) = Actor::get(world, owner) else {
                continue;
            };
            let old_axis = MiniBody::actor(&actor).axis.vec() * 0.5;
            self.mini.old_axes.insert(owner, old_axis);
            if let Some(step) = state.steps.remove(&owner) {
                if step.from == actor.position && step.matches_heading(old_axis) {
                    let (axes, margin) = step.axes(actor.owner);
                    let probe = BodyProbe::new(&axes, margin);
                    let budget = remaining.get_mut(&claim.crossing.turn.parent).unwrap();
                    let blocked = state.crowded
                        .entry((owner, claim.crossing, MiniProbe::Continuing))
                        .or_default()
                        .advance(world, grid, owner, &probe, tick, budget, &mut self.mini.work);
                    self.mini.steps.insert(owner, (step, blocked));
                    state.steps.insert(owner, step);
                } else {
                    state.crowded.remove(&(owner, claim.crossing, MiniProbe::Continuing));
                }
            }
        }

        requests.retain_mut(|request| {
            let claim = &mut request.claim;
            if claim.phase == MiniPhase::Recovery {
                return true;
            }
            let junction = claim.crossing.turn.parent;
            let previous_wait = previous.waiting.get(&claim.owner).filter(|wait| {
                wait.crossing == claim.crossing && wait.seen.saturating_add(1) >= tick
            });
            let budget = remaining.get_mut(&junction).unwrap();
            let blocked = if request.sweep.receiving.is_none() {
                Poll::Ready(false)
            } else {
                state.crowded
                    .entry((claim.owner, claim.crossing, MiniProbe::Receiving))
                    .or_default()
                    .advance(
                        world, grid, claim.owner, &sweep_probe(&request.sweep, MiniProbe::Receiving),
                        tick, budget, &mut self.mini.work,
                    )
            };
            let exit_full = blocked == Poll::Ready(true);
            let eligible_since = previous_wait.map_or(tick, |wait| {
                if exit_full {
                    wait.eligible_since
                        .saturating_add(tick - wait.seen)
                        .min(tick)
                } else {
                    wait.eligible_since
                }
            });
            state.waiting.insert(
                claim.owner,
                WaitClock {
                    crossing: claim.crossing,
                    seen: tick,
                    eligible_since,
                    stopped_since: None,
                },
            );
            claim.eligible_since = eligible_since;
            if exit_full {
                self.denied.insert(claim.owner, HoldReason::ExitFull);
            }
            request.ready
                && blocked == Poll::Ready(false)
                && Actor::get(world, claim.owner).is_some_and(|actor| {
                    mini_pose_follows_claim(map, &actor, *claim, &mut budget.left).unwrap_or(false)
                })
        });

        for (&owner, &wait) in &previous.waiting {
            let partial = self
                .mini
                .areas
                .get(&wait.crossing.turn.parent)
                .is_some_and(|area| !area.complete);
            if partial
                && !state.claims.contains_key(&owner)
                && actor_on_grid(world, grid, owner)
                    .is_some_and(|actor| mini_waiting(map, &actor, wait))
            {
                state
                    .waiting
                    .entry(owner)
                    .or_insert(WaitClock { seen: tick, ..wait });
            }
        }

        let mut grants_by_junction = BTreeMap::<IntersectionID, Vec<EntryOwner>>::new();
        let mut grants_by_lane = BTreeMap::<LaneID, Vec<EntryOwner>>::new();
        let mut priority_holds = BTreeMap::<IntersectionID, Vec<Arc<MiniSweep>>>::new();
        requests.sort_unstable_by_key(|request| {
            let claim = request.claim;
            (
                claim.phase == MiniPhase::Entry,
                claim.eligible_since,
                claim.owner,
                claim.crossing.turn,
            )
        });
        let driveway_sweeps: Vec<_> = if requests.is_empty() {
            Vec::new()
        } else {
            driveways
                .active_sweeps()
                .map(|(owner, sweep)| {
                    let bounds = sweep.bounds().expand(super::VehicleKind::Car.width() * 0.5);
                    (owner, bounds, sweep)
                })
                .collect()
        };
        for MiniRequest { claim, sweep, .. } in requests {
            let junction = claim.crossing.turn.parent;
            let owner = claim.owner;
            let budget = remaining.get_mut(&junction).unwrap();
            let work = &mut budget.left;
            if *work == 0 || incomplete.contains(&junction) {
                self.denied.insert(owner, HoldReason::Conflict);
                continue;
            }
            if priority_holds
                .get(&junction)
                .is_some_and(|older| older.iter().any(|other| sweep.conflicts(other, work)))
            {
                self.denied.insert(owner, HoldReason::Conflict);
                continue;
            }
            let lanes = [claim.crossing.from_lane(), claim.crossing.to_lane()];
            let neighbours = lanes.map(|id| {
                map.get(id)
                    .and_then(|lane| map.get(lane.parent)?.other_end(junction))
            });
            let local = std::iter::once(junction).chain(neighbours.into_iter().flatten());
            let mut conflicts = BTreeSet::new();
            for joint in local {
                conflicts.extend(state.mini_owners_at(joint));
                conflicts.extend(
                    grants_by_junction
                        .get(&joint)
                        .into_iter()
                        .flatten()
                        .copied(),
                );
            }
            for lane in lanes {
                conflicts.extend(state.by_exit.get(&lane).into_iter().flatten().copied());
                conflicts.extend(grants_by_lane.get(&lane).into_iter().flatten().copied());
            }
            let driveway_blocked = driveway_sweeps.iter().any(|&(vehicle, bounds, driveway)| {
                if owner == EntryOwner::Vehicle(vehicle) {
                    return false;
                }
                let radius = sweep.radius + VEHICLE_BODY_RADIUS;
                sweep.axes.iter().any(|axis| {
                    bounds.expand(radius).intersects(&axis.flatten().bbox())
                        && sweep_conflicts(
                            std::iter::once(*axis),
                            || driveway.body_axes(),
                            radius.powi(2),
                            work,
                        )
                })
            });
            let reserved_conflict = driveway_blocked
                || conflicts.into_iter().any(|other| {
                    reserved.get(&other).is_none_or(|(other, other_sweep)| {
                        shared_receiving(claim, *other) || sweep.conflicts(other_sweep, work)
                    })
                });
            let blocked = if reserved_conflict {
                Poll::Ready(true)
            } else {
                state.crowded
                    .entry((owner, claim.crossing, MiniProbe::Movement))
                    .or_default()
                    .advance(
                        world, grid, owner, &sweep_probe(&sweep, MiniProbe::Movement),
                        tick, budget, &mut self.mini.work,
                    )
            };
            if blocked != Poll::Ready(false) {
                self.denied.insert(owner, HoldReason::Conflict);
                priority_holds.entry(junction).or_default().push(sweep);
                continue;
            }
            if let Some(actor) = Actor::get(world, owner) {
                self.mini.old_axes.insert(owner, MiniBody::actor(&actor).axis.vec() * 0.5);
            }
            if claim.phase == MiniPhase::Recovery {
                state.insert(claim);
                state.waiting.remove(&owner);
            } else {
                self.mini.grants.insert(owner, claim);
            }
            grants_by_junction.entry(junction).or_default().push(owner);
            if claim.receiving.is_some() {
                grants_by_lane
                    .entry(claim.crossing.to_lane())
                    .or_default()
                    .push(owner);
            }
            self.mini.valid_claims.insert(owner);
            reserved.insert(owner, (claim, sweep));
        }
        for (&owner, claim) in &state.claims {
            if claim.phase == MiniPhase::Recovery {
                self.recoveries.insert(owner, claim.crossing.turn.parent);
            }
        }
        let visits = self.mini.work.candidates - before_visits;
        self.mini.work.segment_checks += remaining
            .values()
            .map(|budget| MAX_TURN_SEGMENT_PAIRS - budget.left)
            .sum::<usize>() - visits;
        state.budgets = remaining;
        state
            .crowded
            .retain(|_, scan| tick.saturating_sub(scan.seen) <= 1);
        state.steps.retain(|owner, _| state.claims.contains_key(owner));
        state.work = self.mini.work;
    }

    pub(crate) fn mini_step_travel(&self, owner: EntryOwner, from: Vec3, travel: f32) -> f32 {
        self.mini.steps.get(&owner).map_or(travel, |(step, _)| {
            if step.from == from {
                travel.min(step.to.distance(from))
            } else {
                travel
            }
        })
    }

    pub(crate) fn mini_step_clear(
        &self,
        map: &Map,
        admission: &mut JunctionAdmission,
        mover: MovingOwner,
        speed: f32,
        traversal: Option<&Traversable>,
        from: Vec3,
        to: Vec3,
    ) -> Poll<bool> {
        if from == to || !map.has_mini_roundabouts() {
            return Poll::Ready(true);
        }
        let claim = admission.mini.claims.get(&mover.owner).copied();
        let kind = traversal.map(|step| step.kind);
        if let Some(claim) = claim {
            if !self.mini.valid_claims.contains(&mover.owner) {
                return Poll::Ready(false);
            }
            let Some(area) = self.mini.areas.get(&claim.crossing.turn.parent) else {
                return Poll::Ready(false);
            };
            let from_lane = TraverseKind::Lane(claim.crossing.from_lane());
            let to_lane = TraverseKind::Lane(claim.crossing.to_lane());
            let turn = TraverseKind::Turn(claim.crossing.turn);
            if claim.phase == MiniPhase::Recovery
                || kind.is_some_and(|kind| {
                    kind == from_lane
                        || kind == to_lane
                        || kind == turn
                        || matches!(mover.owner, EntryOwner::Human(_))
                            && traversal.is_some_and(|step| {
                                follows_crosswalk_onto_corner(map, claim.crossing, *step)
                            })
                })
            {
                if (kind == Some(turn) || claim.phase == MiniPhase::Exit)
                    && (speed > crate::map::MINI_SPEED_MPS + 0.01
                        || to.distance(from) > crate::map::MINI_SPEED_MPS * DELTA + 0.01)
                    && matches!(mover.owner, EntryOwner::Vehicle(_))
                {
                    return Poll::Ready(false);
                }
                let fitted = if claim.phase == MiniPhase::Recovery {
                    map.get(claim.crossing.turn.parent)
                        .and_then(|joint| joint.raw_turn(claim.crossing.turn))
                        .is_some_and(|turn| {
                            recovery_step_follows(&turn.points, claim.crossing.backwards, from, to)
                        })
                } else {
                    traversal.is_some_and(|step| {
                        (!matches!(mover.owner, EntryOwner::Vehicle(_))
                            || step.dir == TraverseDirection::Forward)
                            && step.raw_points(map).is_some_and(|path| {
                                mini_segment_follows(path, step.dir, from, to)
                            })
                    })
                };
                if !fitted {
                    return Poll::Ready(false);
                }
                let old_axis = self.mini.old_axes.get(&mover.owner).copied();
                let (swept, radius) = mini_step_axes(mover, from, to, old_axis);
                if !admission.movement_receiving_clear(map, &swept, radius, mover.owner) {
                    return Poll::Ready(false);
                }
                let step = MiniStepProbe {
                    from,
                    to,
                    old_axis: old_axis.unwrap_or(Vec3::ZERO),
                };
                if let Some((saved, blocked)) = self.mini.steps.get(&mover.owner) {
                    if saved.matches(step, mover) {
                        return blocked.map(|blocked| !blocked);
                    }
                }
                if area.complete && area.bodies.len() <= MINI_SINGLE_TICK_BODIES {
                    let budget = admission
                        .mini
                        .budgets
                        .get_mut(&claim.crossing.turn.parent)
                        .unwrap();
                    if budget.left >= area.bodies.len() * (swept.len() + 1) {
                        return Poll::Ready(mini_step_clear_of_bodies(
                            &area.bodies,
                            mover.owner,
                            &swept,
                            radius,
                            &mut budget.left,
                            &mut admission.mini.work,
                        ));
                    }
                }
                if !step.bounded() {
                    return Poll::Ready(false);
                }
                admission.mini.steps.insert(mover.owner, step);
                admission.mini.crowded.remove(&(mover.owner, claim.crossing, MiniProbe::Continuing));
                return Poll::Pending;
            }
            return Poll::Ready(false);
        }
        if let Some(TraverseKind::Turn(turn)) = kind {
            if map.has_mini(turn.parent) && turn_kind(map, turn) != Some(TurnKind::WalkingCorner) {
                return Poll::Ready(false);
            }
        }
        if let Some(TraverseKind::Lane(lane)) = kind {
            if map.get(lane).is_some_and(|lane| {
                lane.points
                    .project_dist2(from)
                    .max(lane.points.project_dist2(to))
                    <= 0.1
            }) {
                let (swept, radius) = mini_step_axes(mover, from, to, None);
                return Poll::Ready(
                    admission.movement_receiving_clear(map, &swept, radius, mover.owner),
                );
            }
        }
        Poll::Ready(
            mini_unreserved_step_clear(map, from, to, mover.half_extent)
                && admission.movement_receiving_clear(
                    map,
                    &[Segment3::new(from, to)],
                    mover.half_extent,
                    mover.owner,
                ),
        )
    }
}

const MINI_PATH_TOLERANCE: f32 = 0.12;

fn mini_segment_follows(path: &PolyLine3, dir: TraverseDirection, from: Vec3, to: Vec3) -> bool {
    if path.len() < 2 || path.len() > MAX_PATH_POINTS || !to.is_finite() {
        return false;
    }
    let (a, a_index) = path.project_segment(from);
    let (b, b_index) = path.project_segment(to);
    let middle = from.lerp(to, 0.5);
    let forward = a_index < b_index
        || a_index == b_index && (b - a).dot(path[b_index] - path[b_index - 1]) >= -0.001;
    let backward = a_index > b_index
        || a_index == b_index && (b - a).dot(path[b_index] - path[b_index - 1]) <= 0.001;
    from.is_close(a, MINI_PATH_TOLERANCE)
        && to.is_close(b, MINI_PATH_TOLERANCE)
        && middle.is_close(path.project(middle), MINI_PATH_TOLERANCE)
        && match dir {
            TraverseDirection::Forward => forward,
            TraverseDirection::Backward => backward,
        }
}

fn recovery_step_follows(path: &PolyLine3, backwards: bool, from: Vec3, to: Vec3) -> bool {
    if path.len() != 2 || !to.is_finite() {
        return false;
    }
    let a = path.project(from);
    let b = path.project(to);
    let direction = if backwards {
        path.first() - path.last()
    } else {
        path.last() - path.first()
    };
    (b - a).dot(direction) >= -0.001 && to.distance2(b) <= from.distance2(a) + 0.0001
}

impl MiniAdmission {
    fn mini_owners_at(&self, junction: IntersectionID) -> impl Iterator<Item = EntryOwner> + '_ {
        self.by_junction
            .get(&junction)
            .into_iter()
            .flatten()
            .copied()
    }
}

const VEHICLE_LOOKUP_MARGIN: f32 = 8.0;

fn shared_receiving(a: MiniClaim, b: MiniClaim) -> bool {
    a.receiving.is_some() && b.receiving.is_some() && a.crossing.to_lane() == b.crossing.to_lane()
}

fn mini_step_axes(
    mover: MovingOwner,
    from: Vec3,
    to: Vec3,
    old_axis: Option<Vec3>,
) -> ([Segment3; 3], f32) {
    let radius = match mover.owner {
        EntryOwner::Vehicle(_) => VEHICLE_BODY_RADIUS,
        EntryOwner::Human(_) => mover.half_extent,
    };
    let extent = mover.half_extent - radius;
    let axis = (to - from).try_normalize_to(extent).unwrap_or(Vec3::ZERO);
    let old_axis = old_axis.unwrap_or(axis);
    let swept = [
        Segment3::new(from - axis, to + axis),
        Segment3::new(from - old_axis, to - axis),
        Segment3::new(from + old_axis, to + axis),
    ];
    (swept, radius)
}

fn mini_step_clear_of_bodies(
    bodies: &[MiniBody],
    owner: EntryOwner,
    swept: &[Segment3],
    radius: f32,
    left: &mut usize,
    work: &mut MiniWork,
) -> bool {
    !bodies.iter().any(|body| {
        *left -= 1;
        work.candidates += 1;
        body.owner != Some(owner)
            && swept.iter().any(|&segment| {
                *left -= 1;
                work.segment_checks += 1;
                let clearance = radius + body.radius - super::road::BODY_OVERLAP_TOLERANCE;
                segments_close(segment, body.axis, clearance.powi(2))
            })
    })
}

/// Direct placements and undirected steps have no turn grant. Use the same
/// fitted paths to exclude them from the protected space.
pub(crate) fn mini_unreserved_step_clear(map: &Map, from: Vec3, to: Vec3, half: f32) -> bool {
    mini_footprint_clear(map, from, to, half, false)
}

pub(crate) fn mini_pedestrian_curb_clear(map: &Map, position: Vec3) -> bool {
    mini_footprint_clear(map, position, position, 0.3, true)
}

fn mini_footprint_clear(map: &Map, from: Vec3, to: Vec3, half: f32, curb: bool) -> bool {
    if !map.has_mini_roundabouts() {
        return true;
    }
    let step = Segment3::new(from, to);
    let bounds = AABB::new_ll_ur(from.xy().min(to.xy()), from.xy().max(to.xy())).expand(half);
    let mut work = MAX_TURN_SEGMENT_PAIRS;
    let Ok(junctions) = map.runtime_mini_candidates(bounds, &mut work) else {
        return false;
    };
    for joint in junctions {
        let Some(junction) = map.get(joint) else {
            return false;
        };
        for turn in junction
            .turns()
            .filter(|turn| matches!(turn.kind, TurnKind::Driving | TurnKind::Crosswalk))
        {
            if curb
                && turn.kind == TurnKind::Crosswalk
                && (from.is_close(turn.points.first(), half)
                    || from.is_close(turn.points.last(), half))
            {
                continue;
            }
            if sweep_conflicts(
                std::iter::once(step),
                || turn.points.segments(),
                (half + VEHICLE_BODY_RADIUS).powi(2),
                &mut work,
            ) {
                return false;
            }
        }
    }
    true
}

pub(super) fn vehicle_step_axes(from: Transform, to: Transform, half: f32) -> [Segment3; 5] {
    let extent = half - VEHICLE_BODY_RADIUS;
    let old = from.dir.try_normalize_to(extent).unwrap_or(Vec3::ZERO);
    let new = to.dir.try_normalize_to(extent).unwrap_or(Vec3::ZERO);
    [
        Segment3::new(from.pos - old, from.pos + old),
        Segment3::new(to.pos - new, to.pos + new),
        Segment3::new(from.pos - old, to.pos - new),
        Segment3::new(from.pos + old, to.pos + new),
        Segment3::new(from.pos, to.pos),
    ]
}

fn receiving_candidates(
    map: &Map,
    movement: &[Segment3],
    half: f32,
    work: &mut usize,
) -> Result<BTreeSet<IntersectionID>, crate::map::ConnectionError> {
    let bounds = movement
        .iter()
        .fold(movement[0].flatten().bbox(), |bounds, step| {
            let step = step.flatten().bbox();
            AABB::new_ll_ur(bounds.ll.min(step.ll), bounds.ur.max(step.ur))
        })
        .expand(half);
    map.runtime_mini_candidates(bounds, work)
}

fn receiving_claims_clear<'a>(
    map: &Map,
    claims: impl Iterator<Item = &'a MiniClaim>,
    movement: &[Segment3],
    half: f32,
    work: &mut usize,
) -> bool {
    let clearance2 = (half + VEHICLE_BODY_RADIUS).powi(2);
    for claim in claims {
        let Some([_, end]) = claim.receiving else {
            continue;
        };
        let Some(lane) = map.get(claim.crossing.to_lane()) else {
            return false;
        };
        let mut length = 0.0;
        for segment in lane.points.segments() {
            let distance = segment.vec().mag();
            if distance == 0.0 {
                if *work == 0 {
                    return false;
                }
                *work -= 1;
                continue;
            }
            let fraction = ((end - length) / distance).clamp(0.0, 1.0);
            let storage = Segment3::new(segment.src, segment.src.lerp(segment.dst, fraction));
            if sweep_conflicts(
                movement.iter().copied(),
                || std::iter::once(storage),
                clearance2,
                work,
            ) {
                return false;
            }
            length += distance;
            if length >= end {
                break;
            }
        }
    }
    true
}

impl JunctionAdmission {
    pub(crate) fn mini_wait(&self, owner: EntryOwner, tick: u64) -> Option<u64> {
        self.mini
            .waiting
            .get(&owner)
            .map(|wait| tick.saturating_sub(wait.eligible_since))
    }

    pub(crate) fn mini_work(&self) -> MiniWork {
        self.mini.work
    }

    pub(crate) fn standard_claims_at(
        &self,
        junction: IntersectionID,
    ) -> impl Iterator<Item = TurnID> + '_ {
        self.crossing_owners
            .get(&junction)
            .into_iter()
            .flatten()
            .map(|owner| self.crossings[owner].turn)
    }

    pub(crate) fn mini_claims_at(
        &self,
        junction: IntersectionID,
    ) -> impl Iterator<Item = &MiniClaim> {
        self.mini.claims_at(junction)
    }

    pub(crate) fn unreserved_placement_clear(
        &self,
        map: &Map,
        from: Vec3,
        to: Vec3,
        half: f32,
    ) -> bool {
        mini_unreserved_step_clear(map, from, to, half)
            && self.receiving_clear(map, &[Segment3::new(from, to)], half)
    }

    pub(crate) fn unreserved_vehicle_step_clear(
        &self,
        map: &Map,
        from: Transform,
        to: Transform,
        half: f32,
    ) -> bool {
        if !map.has_mini_roundabouts() {
            return true;
        }
        let movement = vehicle_step_axes(from, to, half);
        movement
            .iter()
            .all(|step| mini_unreserved_step_clear(map, step.src, step.dst, VEHICLE_BODY_RADIUS))
            && self.receiving_clear(map, &movement, VEHICLE_BODY_RADIUS)
    }

    pub(crate) fn pedestrian_release_clear(&self, map: &Map, position: Vec3) -> bool {
        mini_pedestrian_curb_clear(map, position)
            && self.receiving_clear(map, &[Segment3::new(position, position)], 0.3)
    }

    pub(crate) fn mini_vehicle_speed_protected(&self, id: VehicleID) -> bool {
        self.mini
            .claims
            .get(&EntryOwner::Vehicle(id))
            .is_some_and(|claim| claim.phase != MiniPhase::Entry)
    }

    fn receiving_clear(&self, map: &Map, movement: &[Segment3], half: f32) -> bool {
        if self.mini.claims.is_empty() {
            return true;
        }
        let mut work = MAX_TURN_SEGMENT_PAIRS;
        let Ok(joints) = receiving_candidates(map, movement, half, &mut work) else {
            return false;
        };
        joints.into_iter().all(|joint| {
            receiving_claims_clear(map, self.mini.claims_at(joint), movement, half, &mut work)
        })
    }

    fn movement_receiving_clear(
        &mut self,
        map: &Map,
        movement: &[Segment3],
        half: f32,
        owner: EntryOwner,
    ) -> bool {
        let mini = &mut self.mini;
        if mini.claims.is_empty() {
            return true;
        }
        // Bound the spatial lookup before charging geometry to each receiving junction.
        let mut lookup_work = MAX_TURN_SEGMENT_PAIRS;
        let Ok(joints) = receiving_candidates(map, movement, half, &mut lookup_work) else {
            return false;
        };
        for joint in joints {
            let Some(owners) = mini.by_junction.get(&joint) else {
                continue;
            };
            let Some(budget) = mini.budgets.get_mut(&joint) else {
                return false;
            };
            let claims = owners
                .iter()
                .filter(|&&other| other != owner)
                .map(|other| &mini.claims[other]);
            let before = budget.left;
            let clear = receiving_claims_clear(map, claims, movement, half, &mut budget.left);
            mini.work.segment_checks += before - budget.left;
            if !clear {
                return false;
            }
        }
        true
    }

    pub(crate) fn mini_continuations(
        &self,
        map: &Map,
        world: &World,
        work: &mut usize,
    ) -> Result<Vec<MiniContinuation>, &'static str> {
        let scans = |owner, crossing| MiniProbe::ALL.map(|probe| {
            self.mini.crowded.get(&(owner, crossing, probe)).copied()
        });
        let mut records = BTreeMap::new();
        for (&owner, &claim) in &self.mini.claims {
            let Some(actor) = Actor::get(world, owner) else {
                continue;
            };
            let Some(claim) = continuing_mini_claim(map, &actor, claim) else {
                continue;
            };
            charge_mini_claim(map, claim.crossing, work)?;
            records.insert(
                owner,
                MiniContinuation {
                    owner,
                    claim: Some(claim),
                    wait: None,
                    scans: scans(owner, claim.crossing),
                    step: self.mini.steps.get(&owner).copied(),
                },
            );
        }
        for (&owner, &wait) in &self.mini.waiting {
            let Some(actor) = Actor::get(world, owner) else {
                continue;
            };
            charge_mini_claim(map, wait.crossing, work)?;
            if mini_waiting(map, &actor, wait) {
                records.entry(owner).or_insert(MiniContinuation {
                    owner,
                    claim: None,
                    wait: Some(wait),
                    scans: scans(owner, wait.crossing),
                    step: None,
                });
            }
        }
        if map.has_mini_roundabouts() {
            for id in world.humans.keys() {
                *work = work
                    .checked_sub(1)
                    .ok_or("mini validation work exhausted")?;
                let owner = EntryOwner::Human(id);
                if let Some(actor) = Actor::get(world, owner) {
                    if pending_mini_recovery(map, &actor).is_some() {
                        records.entry(owner).or_insert(MiniContinuation {
                            owner,
                            claim: None,
                            wait: None,
                            scans: [None; 3],
                            step: None,
                        });
                    }
                }
            }
        }
        Ok(records.into_values().collect())
    }

    /// Validate against unpublished map paths, including all current users of
    /// fitted turns. Publish the claim partition only after the entire check.
    pub(crate) fn restore_mini_continuations(
        &mut self,
        map: &Map,
        world: &World,
        grid: &TransportGrid,
        tick: u64,
        records: &[MiniContinuation],
        work: &mut usize,
    ) -> Result<(), &'static str> {
        if records.len() > world.humans.len() + world.vehicles.len()
            || !records.windows(2).all(|pair| pair[0].owner < pair[1].owner)
        {
            return Err("invalid mini continuation order or count");
        }
        let mut candidate = MiniAdmission::default();
        let mut sweeps = BTreeMap::<EntryOwner, MiniSweep>::new();
        let mut pending = BTreeMap::new();
        let mut handles = BTreeMap::new();
        for record in records {
            let actor = actor_on_grid(world, grid, record.owner).ok_or("missing mini owner")?;
            if !actor.position.is_finite()
                || (actor.direction.mag2() - 1.0).abs() > 0.03
                || !actor.direction.is_finite()
                || !actor.speed.is_finite()
                || actor.speed < 0.0
                || handles.insert(actor.collider.0, record.owner).is_some()
                || !mini_collider_matches(grid, &actor)
            {
                return Err("invalid mini owner pose");
            }
            match (record.claim, record.wait) {
                (Some(claim), None) => {
                    charge_mini_claim(map, claim.crossing, work)?;
                    let sweep = MiniSweep::new(map, claim.crossing, actor.owner)
                        .filter(|sweep| sweep.matches(claim))
                        .ok_or("invalid mini movement geometry")?;
                    if claim.owner != record.owner
                        || claim.eligible_since > claim.granted_at
                        || claim.granted_at > tick
                        || mini_phase(map, claim.crossing, &actor) != Some(claim.phase)
                    {
                        return Err("invalid mini claim phase or clock");
                    }
                    if matches!(record.owner, EntryOwner::Vehicle(_))
                        && claim.phase != MiniPhase::Entry
                        && actor.speed > crate::map::MINI_SPEED_MPS + 0.01
                    {
                        return Err("invalid mini turn speed");
                    }
                    if !mini_pose_follows_claim(map, &actor, claim, work)? {
                        return Err("invalid mini fitted pose or waypoints");
                    }
                    let joint = claim.crossing.turn.parent;
                    let lanes = [claim.crossing.from_lane(), claim.crossing.to_lane()];
                    let related = lanes
                        .into_iter()
                        .filter_map(|lane| map.get(map.get(lane)?.parent)?.other_end(joint));
                    for joint in std::iter::once(joint).chain(related) {
                        for other in candidate.claims_at(joint) {
                            if shared_receiving(claim, *other)
                                || sweep.conflicts(&sweeps[&other.owner], work)
                            {
                                return Err("overlapping or unproved mini reservations");
                            }
                        }
                    }
                    candidate.insert(claim);
                    sweeps.insert(record.owner, sweep);
                }
                (None, Some(wait)) => {
                    charge_mini_claim(map, wait.crossing, work)?;
                    if wait.stopped_since.is_some()
                        || wait.eligible_since > wait.seen
                        || wait.seen > tick
                        || tick.saturating_sub(wait.seen) > 1
                        || !mini_waiting(map, &actor, wait)
                    {
                        return Err("invalid mini wait clock");
                    }
                    candidate.waiting.insert(record.owner, wait);
                }
                (None, None) => {
                    let crossing = pending_mini_recovery(map, &actor)
                        .ok_or("invalid pending mini recovery")?;
                    charge_mini_claim(map, crossing, work)?;
                    pending.insert(record.owner, crossing);
                }
                _ => return Err("invalid mini continuation"),
            }
        }
        if map.has_mini_roundabouts() {
            let owners = world
                .vehicles
                .keys()
                .map(EntryOwner::Vehicle)
                .chain(world.humans.keys().map(EntryOwner::Human));
            for owner in owners {
                *work = work
                    .checked_sub(1)
                    .ok_or("mini validation work exhausted")?;
                let Some(actor) = Actor::get(world, owner) else {
                    continue;
                };
                if handles.get(&actor.collider.0).is_some_and(|&recorded| recorded != owner) {
                    return Err("mini collider has multiple owners");
                }
                let Some(step) = actor.itinerary.get_travers() else {
                    continue;
                };
                match step.kind {
                    TraverseKind::Turn(turn)
                        if map.has_mini(turn.parent)
                            && turn_kind(map, turn) != Some(TurnKind::WalkingCorner) =>
                    {
                        let crossing = Crossing::from_traversal(*step).unwrap();
                        if candidate
                            .claims
                            .get(&owner)
                            .is_none_or(|claim| claim.crossing != crossing)
                            && pending.get(&owner) != Some(&crossing)
                        {
                            return Err("missing mini turn continuation");
                        }
                    }
                    TraverseKind::Lane(lane) if matches!(owner, EntryOwner::Vehicle(_)) => {
                        let Some(lane) = map.get(lane) else { continue };
                        if !map.has_mini(lane.src)
                            || actor.position.distance(lane.points.first())
                                > actor.owner.half_extent + GAP
                        {
                            continue;
                        }
                        let joint = map.get(lane.src).ok_or("missing mini exit junction")?;
                        for turn in joint
                            .turns()
                            .filter(|turn| turn.kind == TurnKind::Driving && turn.id.dst == lane.id)
                        {
                            let crossing = Crossing {
                                turn: turn.id,
                                backwards: false,
                            };
                            charge_mini_claim(map, crossing, work)?;
                            if mini_phase(map, crossing, &actor) == Some(MiniPhase::Exit)
                                && candidate
                                    .claims
                                    .get(&owner)
                                    .is_none_or(|claim| claim.crossing.to_lane() != lane.id)
                            {
                                return Err("missing mini exit continuation");
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        for record in records {
            let Some(crossing) = record.claim.map(|claim| claim.crossing)
                .or_else(|| record.wait.map(|wait| wait.crossing))
            else {
                continue;
            };
            if record.step.is_none() && record.scans.iter().all(Option::is_none) {
                continue;
            }
            let owner = record.owner;
            let actor = Actor::get(world, owner).ok_or("missing mini scan owner")?;
            let sweep = MiniSweep::new(map, crossing, actor.owner).ok_or("invalid mini scan sweep")?;
            let step = record.step.filter(|step| {
                record.claim.is_some() && step.from == actor.position && step.bounded()
                    && step.matches_heading(MiniBody::actor(&actor).axis.vec() * 0.5)
            });
            if let Some(step) = step {
                candidate.steps.insert(owner, step);
            }
            for (kind, scan) in MiniProbe::ALL.into_iter().zip(record.scans) {
                let Some(scan) = scan else { continue };
                let (axes, margin);
                let probe = match kind {
                    MiniProbe::Receiving if sweep.receiving.is_none() => continue,
                    MiniProbe::Receiving | MiniProbe::Movement => sweep_probe(&sweep, kind),
                    MiniProbe::Continuing => {
                        let Some(step) = step else { continue };
                        (axes, margin) = step.axes(actor.owner);
                        BodyProbe::new(&axes, margin)
                    }
                };
                if scan.validate(world, grid, owner, &probe, tick, work)? {
                    candidate.crowded.insert((owner, crossing, kind), scan);
                }
            }
        }
        candidate.geometry.revision = Some((map.identity(), map.directed_route_revision()));
        self.mini = candidate;
        Ok(())
    }
}

fn pending_mini_recovery(map: &Map, actor: &Actor<'_>) -> Option<Crossing> {
    let junction = actor.itinerary.egress_junction(map)?;
    let crossing = Crossing::from_traversal(*actor.itinerary.get_travers()?)?;
    if !matches!(actor.owner.owner, EntryOwner::Human(_)) || !map.has_mini(junction) {
        return None;
    }
    let path = actor.itinerary.recovery_path(map, actor.position)?;
    let turn = map.get(junction)?.raw_turn(crossing.turn)?;
    let mut previous = actor.position;
    for &next in path.iter().rev() {
        if !recovery_step_follows(&turn.points, crossing.backwards, previous, next) {
            return None;
        }
        previous = next;
    }
    Some(crossing)
}

fn mini_collider_matches(grid: &TransportGrid, actor: &Actor<'_>) -> bool {
    let Some((pos, collider)) = grid.get(actor.collider.0) else {
        return false;
    };
    // Itinerary movement follows the ordinary collider synchronization in the tick.
    let lag = actor
        .speed
        .max(collider.speed)
        .min(crate::map::MINI_SPEED_MPS)
        * DELTA
        + 0.04;
    let expected_radius = actor.owner.half_extent;
    collider.speed.is_finite()
        && collider.speed >= 0.0
        && (collider.radius - expected_radius).abs() <= 0.02
        && (collider.height - actor.position.z).abs() <= lag
        && actor.position.xy().is_close(pos, lag)
        && collider.dir.is_finite()
        && collider.dir.dot(actor.direction.xy()) > 0.8
}

fn mini_pose_follows_claim(
    map: &Map,
    actor: &Actor<'_>,
    claim: MiniClaim,
    work: &mut usize,
) -> Result<bool, &'static str> {
    if claim.phase == MiniPhase::Recovery {
        return Ok(pending_mini_recovery(map, actor) == Some(claim.crossing));
    }
    let travers = match actor.itinerary.get_travers().copied() {
        Some(step) => step,
        None if claim.phase == MiniPhase::Exit && actor.itinerary.local_path().is_empty() => {
            let turn = Traversable::new(
                TraverseKind::Turn(claim.crossing.turn),
                if claim.crossing.backwards {
                    TraverseDirection::Backward
                } else {
                    TraverseDirection::Forward
                },
            );
            if let Some(path) = turn
                .raw_points(map)
                .filter(|path| path.len() <= MAX_PATH_POINTS)
            {
                *work = work
                    .checked_sub(path.len())
                    .ok_or("mini validation work exhausted")?;
                if actor
                    .position
                    .is_close(path.project(actor.position), MINI_PATH_TOLERANCE)
                {
                    return Ok(mini_heading_on_path(path, turn.dir, actor));
                }
            }
            Traversable::new(
                TraverseKind::Lane(claim.crossing.to_lane()),
                TraverseDirection::Forward,
            )
        }
        None => return Ok(false),
    };
    if matches!(actor.owner.owner, EntryOwner::Vehicle(_))
        && travers.dir != TraverseDirection::Forward
    {
        return Ok(false);
    }
    let correct = match (claim.phase, travers.kind) {
        (MiniPhase::Entry, TraverseKind::Lane(lane)) => lane == claim.crossing.from_lane(),
        (MiniPhase::Entry, _) => follows_walking_turn(map, travers, claim.crossing),
        (MiniPhase::Exit, TraverseKind::Lane(lane)) => lane == claim.crossing.to_lane(),
        (MiniPhase::Exit, _) => follows_crosswalk_onto_corner(map, claim.crossing, travers),
        (_, TraverseKind::Turn(turn)) => turn == claim.crossing.turn,
        _ => false,
    };
    let Some(path) = travers
        .raw_points(map)
        .filter(|path| path.len() >= 2 && correct)
    else {
        return Ok(false);
    };
    let local = actor.itinerary.local_path();
    if path.len() > MAX_PATH_POINTS || local.len() > MAX_PATH_POINTS {
        return Ok(false);
    }
    *work = work
        .checked_sub((1 + local.len()) * path.len())
        .ok_or("mini validation work exhausted")?;
    let on_path = mini_heading_on_path(path, travers.dir, actor);
    let mut previous = actor.position;
    for &next in local.iter().rev() {
        if !mini_segment_follows(path, travers.dir, previous, next) {
            return Ok(false);
        }
        previous = next;
    }
    Ok(on_path)
}

fn mini_heading_on_path(path: &PolyLine3, direction: TraverseDirection, actor: &Actor<'_>) -> bool {
    let heading = match direction {
        TraverseDirection::Forward => actor.direction,
        TraverseDirection::Backward => -actor.direction,
    };
    path.segments().any(|segment| {
        segment
            .project(actor.position)
            .is_close(actor.position, MINI_PATH_TOLERANCE)
            && segment
                .vec()
                .try_normalize()
                .is_some_and(|dir| dir.dot(heading) > 0.2)
    })
}

fn charge_mini_claim(map: &Map, crossing: Crossing, work: &mut usize) -> Result<(), &'static str> {
    let turn = map
        .get(crossing.turn.parent)
        .and_then(|junction| junction.raw_turn(crossing.turn))
        .ok_or("missing mini turn")?;
    let lengths = [crossing.from_lane(), crossing.to_lane()]
        .into_iter()
        .map(|lane| map.get(lane).map_or(0, |lane| lane.points.len()))
        .sum::<usize>();
    *work = work
        .checked_sub(1 + lengths + turn.points.len())
        .ok_or("mini validation work exhausted")?;
    Ok(())
}

fn mini_waiting(map: &Map, actor: &Actor<'_>, wait: WaitClock) -> bool {
    map.has_mini(wait.crossing.turn.parent)
        && actor.boundary(map).is_some_and(|boundary| {
            boundary.crossing == wait.crossing
                && boundary.valid
                && boundary.bounded
                && at_directed_approach(map, wait.crossing, actor)
        })
}

impl MiniClaim {
    pub(crate) fn traversals(&self) -> (TurnID, [LaneID; 2]) {
        (
            self.crossing.turn,
            [self.crossing.from_lane(), self.crossing.to_lane()],
        )
    }
}

#[test]
fn p11_mini_clearance_shares_work_with_changed_prefixes() {
    use crate::tests::TestCtx;
    use slotmapd::Key;

    let ctx = TestCtx::new();
    let junction = crate::tests::p11_mini_movement::mini(&ctx);
    let map = ctx.g.map();
    let center = map.get(junction).unwrap().pos;
    let axes = [Segment3::new(center, center + Vec3::X); 33];
    let alongside = center - 2.0 * Vec3::Y;
    let step = [Segment3::new(alongside, alongside + Vec3::X); 3];
    let probes = [&step[..1], &axes[..], &step[..]].map(|axes| BodyProbe::new(axes, 1.0));
    let mut grid = TransportGrid::new(32);
    let crowd = center.xy() + Vec2::Y * 6.0;
    let crowd_size = 16_385_usize;
    let handles: Vec<_> = (0..crowd_size)
        .map(|_| {
            grid.insert(
                crowd,
                super::TransportState {
                    height: center.z,
                    radius: 0.3,
                    group: TransportationGroup::Pedestrians,
                    ..Default::default()
                },
            )
        })
        .collect();
    grid.refresh_mini_colliders(&map, ctx.g.world());
    let cell = probes[1]
        .cells(&grid)
        .position(|cell| cell == grid.storage().cell_id(crowd))
        .unwrap();
    let owner = EntryOwner::Vehicle(VehicleID::null());
    let mut scans = [CrowdedScan::default(); 3];
    scans[1] = CrowdedScan {
        cell,
        after: Some(handles[1023]),
        seen: 1,
    };
    for &handle in &handles[1..512] {
        grid.get_mut(handle).unwrap();
    }
    grid.mini_cells.begin_tick();
    grid.get_mut(handles[0]).unwrap();
    let blocker = handles[511];
    grid.set_position(blocker, center.xy());
    grid.maintain_deterministic();
    assert_eq!(grid.get(blocker).unwrap().0, center.xy());

    let mut budget = MiniTickBudget {
        scan_count: probes.len(),
        ..Default::default()
    };
    let mut measured = MiniWork::default();
    let mut spent = 0;
    for (scan, probe) in scans.iter_mut().zip(&probes) {
        let before = measured.candidates;
        assert_eq!(
            scan.advance(ctx.g.world(), &grid, owner, probe, 2, &mut budget, &mut measured),
            Poll::Pending,
        );
        let visits = measured.candidates - before;
        assert!(visits > 0);
        spent += visits * (probe.axes.len() + 1);
    }
    assert_eq!(spent + budget.left, MAX_TURN_SEGMENT_PAIRS);
    assert!(scans[1].includes(cell, handles[0]));
    assert!(!scans[1].includes(cell, blocker));

    // Let the change history expire. The unchecked blocker must still be found
    // by the ordinary scan, since it is no longer covered by the cursor.
    grid.mini_cells.begin_tick();
    grid.mini_cells.begin_tick();
    let mut tick = 2;
    let mut advance = |grid: &TransportGrid, scan: &mut CrowdedScan| {
        tick += 1;
        let mut budget = MiniTickBudget {
            scan_count: 1,
            ..Default::default()
        };
        scan.advance(ctx.g.world(), grid, owner, &probes[1], tick, &mut budget, &mut measured)
    };
    assert!((0..4).any(|_| advance(&grid, &mut scans[1]) == Poll::Ready(true)));
    grid.remove(blocker).unwrap();
    assert!((0..crowd_size.div_ceil(MINI_SINGLE_TICK_BODIES))
        .any(|_| advance(&grid, &mut scans[1]) == Poll::Ready(false)));
}
