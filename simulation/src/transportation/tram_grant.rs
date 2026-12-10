use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use geom::{Intersect, Segment, Transform, Vec2, Vec3};
use serde::{Deserialize, Serialize};
use slotmapd::Key;

use crate::map::{IntersectionID, LaneKind, Map, TrafficBehavior, TraverseKind, TurnID, TurnKind};
use crate::map_dynamic::{distance_on_path, Itinerary};
use crate::map_dynamic::transit::{bounded_map, elapsed_ticks, TramTransit, MAX_TRAM_RUNS};
use crate::utils::resources::Resources;
use crate::world::VehicleID;
use crate::{ParCommandBuffer, VehicleEnt, World};
use prototypes::{game_secs_to_ticks, GameTime, DELTA};

use super::tram_footprint::{Footprint, TurnPath, TRAM_HALF_WIDTH};
use super::{footprints_overlap, TransportGrid, Transporter, VehicleKind};

const PENDING_DRAIN_TICKS: u64 = game_secs_to_ticks(15 * 60);
pub(crate) const PENDING_MAX_TICKS: u64 = PENDING_DRAIN_TICKS;
pub(crate) const STALL_RECOVER_TICKS: u64 = game_secs_to_ticks(60 * 60);
const COOLDOWN_TICKS: u64 = game_secs_to_ticks(60);
pub(crate) const CLEAR_MARGIN: f32 = 0.5;
const MAX_SWEEP_CANDIDATES: usize = 256;
use crate::map::{
    tram_braking_gate, tram_sweep_samples, TRAM_MIN_SECTION_CHORD,
    TRAM_SWEEP_PAD as SWEEP_PADDING, TRAM_SWEEP_STEP as SAMPLE_STEP,
};
const DECK_REACH: f32 = 5.0 + SAMPLE_STEP * 0.5;
const MAX_TRAM_CLAIMS: usize = 2 * MAX_TRAM_RUNS;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClaimState {
    Pending,
    Active,
    Cooldown,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Claim {
    pub tram: VehicleID,
    pub junction: IntersectionID,
    pub turn: TurnID,
    pub state: ClaimState,
    pub since: u64,
    pub(crate) half_length: f32,
    stopped_since: Option<u64>,
    // Keep the approved approach extent across a save while the tram is moving.
    active_start: Option<f32>,
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub struct TramGrants {
    // A tram must clear its previous junction before it takes another claim.
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_TRAM_CLAIMS>")]
    claims: BTreeMap<VehicleID, Claim>,
    #[serde(skip)]
    geometry_revision: Option<(u64, u64, u64)>,
    #[serde(skip)]
    sweep_cache: SweepIndex,
}

type TramSweep = (VehicleID, ClaimState, Arc<Sweep>);

/// Derived broad phase shared by movers, placement and reservation acquisition.
#[derive(Clone, Default)]
pub(crate) struct SweepIndex {
    entries: BTreeMap<VehicleID, TramSweep>,
    cells: BTreeMap<(i32, i32), BTreeSet<VehicleID>>,
    unavailable: BTreeSet<VehicleID>,
    turns: BTreeMap<TurnID, BTreeSet<VehicleID>>,
}

impl SweepIndex {
    fn cell(position: Vec2) -> (i32, i32) {
        const CELL_SIZE: f32 = 3.0 * crate::map::TRAM_BODY_LENGTH;
        ((position.x / CELL_SIZE).floor() as i32, (position.y / CELL_SIZE).floor() as i32)
    }

    fn cells(min: Vec2, max: Vec2) -> impl Iterator<Item = (i32, i32)> {
        let ((left, bottom), (right, top)) = (Self::cell(min), Self::cell(max));
        (left..=right).flat_map(move |x| (bottom..=top).map(move |y| (x, y)))
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    fn insert(&mut self, id: VehicleID, state: ClaimState, sweep: Sweep) {
        if let Some(turn) = sweep.turn {
            self.turns.entry(turn).or_default().insert(id);
        }
        if sweep.poses.is_empty() {
            self.unavailable.insert(id);
        } else {
            for cell in Self::cells(sweep.min, sweep.max) {
                self.cells.entry(cell).or_default().insert(id);
            }
        }
        self.entries.insert(id, (id, state, Arc::new(sweep)));
    }

    fn remove(&mut self, id: VehicleID) {
        let Some((_, _, sweep)) = self.entries.remove(&id) else { return };
        if let Some(turn) = sweep.turn {
            let owners = self.turns.get_mut(&turn).unwrap();
            owners.remove(&id);
            if owners.is_empty() {
                self.turns.remove(&turn);
            }
        }
        if sweep.poses.is_empty() {
            self.unavailable.remove(&id);
        } else {
            for cell in Self::cells(sweep.min, sweep.max) {
                let owners = self.cells.get_mut(&cell).unwrap();
                owners.remove(&id);
                if owners.is_empty() {
                    self.cells.remove(&cell);
                }
            }
        }
    }

    pub(crate) fn active_sweep(&self, tram: VehicleID) -> Option<&Sweep> {
        let (_, state, sweep) = self.entries.get(&tram)?;
        (*state == ClaimState::Active).then_some(sweep)
    }

    pub(crate) fn near(&self, pos: Vec3, radius: f32) -> impl Iterator<Item = &TramSweep> {
        self.along(pos, pos, radius)
    }

    pub(crate) fn along(&self, from: Vec3, to: Vec3, radius: f32) -> impl Iterator<Item = &TramSweep> {
        let extent = Vec2::splat(radius);
        self.in_bounds(
            from.xy().min(to.xy()) - extent,
            from.xy().max(to.xy()) + extent,
            None,
        )
    }

    pub(crate) fn body_step(&self, from: Vec3, to: Vec3, body: Footprint) -> impl Iterator<Item = &TramSweep> {
        let padding = match body {
            Footprint::Disc(_) => 0.0,
            Footprint::Sections(_) => from.distance(to) * 0.5,
        };
        self.along(from, to, body.bound() + padding)
    }

    fn in_bounds(
        &self,
        min: Vec2,
        max: Vec2,
        _query_junction: Option<IntersectionID>,
    ) -> impl Iterator<Item = &TramSweep> {
        let mut candidates = self.unavailable.clone();
        let ((left, bottom), (right, top)) = (Self::cell(min), Self::cell(max));
        let width = i64::from(right) - i64::from(left) + 1;
        let height = i64::from(top) - i64::from(bottom) + 1;
        if width.saturating_mul(height) <= self.cells.len() as i64 {
            for cell in Self::cells(min, max) {
                if let Some(owners) = self.cells.get(&cell) {
                    candidates.extend(owners);
                }
            }
        } else {
            for (&(_, y), owners) in self.cells.range((left, i32::MIN)..=(right, i32::MAX)) {
                if (bottom..=top).contains(&y) {
                    candidates.extend(owners);
                }
            }
        }
        candidates.into_iter().filter_map(move |id| {
            let item @ (_, _, sweep) = &self.entries[&id];
            // Charge the requesting junction, or the claim's junction for a spatial check.
            // A candidate still costs a probe when its bounds miss the movement.
            #[cfg(feature = "junction-work")]
            if super::junction_work::watches(
                _query_junction.or_else(|| sweep.turn.map(|turn| turn.parent)),
            ) {
                super::junction_work::record(|work| work.grant_probes += 1);
            }
            (sweep.poses.is_empty() || !sweep.disjoint(min, max)).then_some(item)
        })
    }
}

fn geometry_revision(map: &Map) -> (u64, u64, u64) {
    (
        map.identity(),
        map.walking_topology_generation,
        map.driving_policy_generation,
    )
}

impl TramGrants {
    pub fn is_empty(&self) -> bool {
        self.claims.is_empty()
    }

    pub fn claim(&self, tram: VehicleID) -> Option<Claim> {
        self.claims.get(&tram).copied()
    }

    pub fn release_all(&mut self, tram: VehicleID) {
        self.claims.remove(&tram);
        self.sweep_cache.remove(tram);
    }

    pub fn blocks(&self, map: &Map, owner: Option<VehicleID>, turn: TurnID) -> bool {
        if self.is_empty() {
            return false;
        }
        let Some(movement) = map.get(turn.parent).and_then(|junction| junction.find_turn(turn)) else {
            return true;
        };
        let bounds = movement.points.bbox().flatten().expand(VehicleKind::Car.width() * 0.5);
        self.blocks_entry(map, owner, turn, None)
            || self.sweeps(map).in_bounds(bounds.ll, bounds.ur, Some(turn.parent))
                .any(|(id, _, sweep)| Some(*id) != owner && sweep.meets_turn(map, turn))
    }

    pub(crate) fn blocks_entry(
        &self,
        map: &Map,
        owner: Option<VehicleID>,
        turn: TurnID,
        pose: Option<(Vec3, f32)>,
    ) -> bool {
        if self.is_empty() {
            return false;
        }
        let Some(junction) = map.get(turn.parent) else { return true };
        let conflicts = junction.tram_conflicts(turn);
        if conflicts.is_empty() {
            return false;
        }
        let sweeps = self.sweeps(map);
        #[cfg(feature = "junction-work")]
        let measure = super::junction_work::watches(Some(turn.parent));
        conflicts.iter().any(|other| {
            sweeps.turns.get(other).is_some_and(|owners| {
                owners.iter().any(|&id| {
                    #[cfg(feature = "junction-work")]
                    if measure {
                        super::junction_work::record(|work| work.grant_probes += 1);
                    }
                    if Some(id) == owner {
                        return false;
                    }
                    let (_, state, sweep) = &sweeps.entries[&id];
                    // Pending claims let users already in the sweep clear it.
                    *state != ClaimState::Pending
                        || pose.is_none_or(|(position, radius)| {
                            !sweep.overlaps(position, Footprint::Disc(radius))
                        })
                })
            })
        })
    }

    pub(crate) fn release_obsolete_cooldown(&mut self, tram: VehicleID, it: &crate::map_dynamic::Itinerary) {
        if self.claim(tram).is_some_and(|claim| {
            claim.state == ClaimState::Cooldown && approaching_turn(it) != Some(claim.turn)
        }) {
            self.release_all(tram);
        }
    }

    pub(crate) fn admits_tram(&self, tram: Option<VehicleID>, turn: TurnID) -> bool {
        tram.and_then(|id| self.claim(id))
            .is_some_and(|claim| claim.turn == turn && claim.state == ClaimState::Active)
    }

    pub(crate) fn sweeps(&self, map: &Map) -> Cow<'_, SweepIndex> {
        if self.is_empty() || self.geometry_revision == Some(geometry_revision(map)) {
            return Cow::Borrowed(&self.sweep_cache);
        }
        Cow::Owned(self.build_sweep_index(map))
    }

    fn build_sweep_index(&self, map: &Map) -> SweepIndex {
        let mut index = SweepIndex::default();
        for claim in self.claims.values().filter(|claim| claim.state != ClaimState::Cooldown) {
            index.insert(claim.tram, claim.state, Sweep::for_claim(map, claim));
        }
        index
    }

    fn refresh_cache(&mut self, map: &Map) {
        let revision = geometry_revision(map);
        if self.geometry_revision != Some(revision) {
            self.sweep_cache = self.build_sweep_index(map);
            self.geometry_revision = Some(revision);
        }
    }

    pub(crate) fn occupied_junctions(&self) -> impl Iterator<Item = IntersectionID> + '_ {
        self.claims.values().filter_map(|claim| {
            (claim.state != ClaimState::Cooldown).then_some(claim.junction)
        })
    }

    pub fn occupies_junction(&self, junction: IntersectionID) -> bool {
        self.claims
            .values()
            .any(|claim| claim.junction == junction && claim.state != ClaimState::Cooldown)
    }

    #[cfg(test)]
    pub(crate) fn reserve_fixture(&mut self, map: &Map, tram: VehicleID, turn: TurnID, tick: u64) {
        let half_length = VehicleKind::Tram.body_length() * 0.5;
        self.refresh_cache(map);
        self.sweep_cache.remove(tram);
        let sweep = Sweep::new(map, turn, half_length * 2.0).unwrap();
        self.sweep_cache.insert(tram, ClaimState::Active, sweep);
        self.claims.insert(
            tram,
            Claim {
                tram,
                junction: turn.parent,
                turn,
                state: ClaimState::Active,
                since: tick,
                half_length,
                stopped_since: None,
                active_start: None,
            },
        );
    }

    #[cfg(test)]
    pub(crate) fn cool_fixture(&mut self, tram: VehicleID) {
        self.claims.get_mut(&tram).unwrap().state = ClaimState::Cooldown;
        self.sweep_cache.remove(tram);
    }

    pub fn validate(&self, map: &Map, world: &World, grid: &TransportGrid, now: u64) -> bool {
        if self.claims.iter().any(|(&id, claim)| {
            id != claim.tram
                || claim.junction != claim.turn.parent
                || claim.since > now
                || claim.active_start.is_some_and(|start| {
                    claim.state != ClaimState::Active || !start.is_finite() || start > 0.0
                })
                || claim
                    .stopped_since
                    .is_some_and(|tick| tick < claim.since || tick > now)
                || !world.vehicles.get(id).is_some_and(|vehicle| {
                    let current = vehicle.it.get_travers().map(|step| step.kind);
                    let on_approach = current == Some(TraverseKind::Lane(claim.turn.src))
                        && approaching_turn(&vehicle.it) == Some(claim.turn);
                    let inside_approach = claim.active_start.is_none_or(|start| {
                        map.get(claim.turn.src).is_some_and(|lane| {
                            distance_on_path(&lane.points, vehicle.trans.pos) + 0.05
                                >= lane.points.length() + start
                        })
                    });
                    matches!(vehicle.vehicle.kind, VehicleKind::Tram)
                        && tram_half_length(grid, vehicle) == Some(claim.half_length)
                        && match claim.state {
                            ClaimState::Active => {
                                (on_approach && inside_approach)
                                    || current == Some(TraverseKind::Turn(claim.turn))
                                    || current == Some(TraverseKind::Lane(claim.turn.dst))
                            }
                            ClaimState::Pending | ClaimState::Cooldown => on_approach,
                        }
                })
                || !map
                    .get(claim.junction)
                    .and_then(|i| i.find_turn(claim.turn))
                    .is_some_and(|turn| turn.kind == TurnKind::Tram)
        }) {
            return false;
        }
        for (id, tram) in world.vehicles.iter().filter(|(_, vehicle)| {
            matches!(vehicle.vehicle.kind, VehicleKind::Tram)
        }) {
            let Some(half) = tram_half_length(grid, tram) else {
                return false;
            };
            let active = self.claim(id).filter(|claim| claim.state == ClaimState::Active);
            match tram.it.get_travers().map(|step| step.kind) {
                Some(TraverseKind::Turn(turn)) => {
                    if active.is_none_or(|claim| claim.turn != turn) {
                        return false;
                    }
                }
                Some(TraverseKind::Lane(lane)) => {
                    let Some(track) = map.get(lane) else { return false };
                    let offset = distance_on_path(&track.points, tram.trans.pos);
                    if offset < half + CLEAR_MARGIN
                        && active.is_none_or(|claim| claim.turn.dst != lane)
                    {
                        return false;
                    }
                    if let Some(turn) = approaching_turn(&tram.it).filter(|turn| turn.src == lane) {
                        if track.points.length() - offset < half - 0.05
                            && active.is_none_or(|claim| claim.turn != turn)
                        {
                            return false;
                        }
                    }
                }
                None => {
                    if retry_lane(map, tram.trans.pos, half).is_none_or(|lane| {
                        let (_, _, direction) = map.lanes()[lane].points.project_segment_dir(tram.trans.pos);
                        direction.dot(tram.trans.dir) <= 0.0
                    }) {
                        return false;
                    }
                }
            }
        }
        let sweeps = self.sweeps(map);
        sweeps.entries.values().all(|(owner, _, sweep)| {
            !sweep.poses.is_empty()
                && sweeps.in_bounds(sweep.min, sweep.max, None)
                    .filter(|(other, _, _)| other > owner)
                    .all(|(_, _, other)| !tram_movements_conflict(sweep, other))
        })
    }
}

pub(crate) fn retry_lane(map: &Map, position: Vec3, half_length: f32) -> Option<crate::map::LaneID> {
    let id = map.nearest_lane(position, LaneKind::Tram, Some(0.25))?;
    let lane = &map.lanes()[id];
    if lane.points.project_dist2(position) > 0.25_f32.powi(2) {
        return None;
    }
    let offset = distance_on_path(&lane.points, position);
    let clearance = half_length + CLEAR_MARGIN;
    (offset >= clearance && lane.points.length() - offset >= clearance).then_some(id)
}

pub(crate) fn tram_snapshot_motion_allowed() -> bool {
    #[cfg(test)]
    if TEST_TRAM_MOTION_LOAD.get() || TEST_TRAM_SERVICE_LOAD.get() {
        return true;
    }
    crate::map_dynamic::transit::tram_enabled()
}

#[cfg(test)]
pub(crate) fn with_tram_snapshot_fixture<T>(f: impl FnOnce() -> T) -> T {
    TEST_TRAM_SERVICE_LOAD.with(|flag| {
        let before = flag.replace(true);
        let value = f();
        flag.set(before);
        value
    })
}

pub(crate) fn tram_motion_fixture_only() -> bool {
    #[cfg(test)]
    return TEST_TRAM_MOTION_LOAD.get();
    #[cfg(not(test))]
    false
}

#[cfg(test)]
thread_local! {
    static TEST_TRAM_SERVICE_LOAD: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static TEST_TRAM_MOTION_LOAD: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The area occupied from the head reaching the junction through measured tail clearance.
pub(crate) struct Sweep {
    turn: Option<TurnID>,
    poses: Vec<(Vec3, Footprint)>,
    min: Vec2,
    max: Vec2,
    reach: f32,
}

impl Sweep {
    fn for_claim(map: &Map, claim: &Claim) -> Self {
        Self::with_start(map, claim.turn, claim.half_length * 2.0, claim.active_start)
            .unwrap_or_else(|| Self { turn: Some(claim.turn), ..Self::unavailable() })
    }

    pub(crate) fn new(map: &Map, id: TurnID, length: f32) -> Option<Self> {
        Self::with_start(map, id, length, None)
    }

    fn with_start(map: &Map, id: TurnID, length: f32, active_start: Option<f32>) -> Option<Self> {
        if !map.get(id.parent)?.tram_conflicts_ready() {
            return None;
        }
        let path = TurnPath::new(map, id)?;
        let half = length * 0.5;
        let approach = map.get(id.src)?;
        let (samples, progress) = tram_sweep_samples(approach, path.turn_length(), length, active_start).ok()?;
        let mut poses = Vec::with_capacity(samples);
        for progress in progress {
            let sections = path.body(progress, half).sections(Vec2::ZERO)?;
            if sections
                .iter()
                .any(|section| section.axis()[1].mag2() < TRAM_MIN_SECTION_CHORD.powi(2))
            {
                return None;
            }
            // Each section anchor moves at most the path distance to the nearest
            // sample. For a chord at least 3.75 m long between samples, a corner
            // moves by at most 0.125 m * (1 + 2 * 1.5 / 3.75) = 0.225 m.
            let body = Footprint::Sections(sections.map(|section| section.expand(SWEEP_PADDING)));
            poses.push((path.point(progress), body));
        }
        let reach = half + TRAM_HALF_WIDTH + 2.0 * SWEEP_PADDING;
        let min = poses.iter().map(|(pos, _)| pos.xy()).reduce(Vec2::min)? - Vec2::splat(reach);
        let max = poses.iter().map(|(pos, _)| pos.xy()).reduce(Vec2::max)? + Vec2::splat(reach);
        Some(Self {
            turn: Some(id),
            poses,
            min,
            max,
            reach,
        })
    }

    fn unavailable() -> Self {
        Self {
            turn: None,
            poses: Vec::new(),
            min: Vec2::ZERO,
            max: Vec2::ZERO,
            reach: 0.0,
        }
    }

    fn disjoint(&self, min: Vec2, max: Vec2) -> bool {
        max.x < self.min.x || max.y < self.min.y || min.x > self.max.x || min.y > self.max.y
    }

    pub(crate) fn overlaps(&self, pos: Vec3, body: Footprint) -> bool {
        let radius = body.bound();
        let extent = Vec2::splat(radius);
        self.poses.is_empty()
            || (!self.disjoint(pos.xy() - extent, pos.xy() + extent)
                && self.poses.iter().any(|&(point, tram)| {
                    (pos.z - point.z).abs() <= DECK_REACH
                        && point.xy().is_close(pos.xy(), radius + self.reach)
                        && footprints_overlap((pos.xy(), body), (point.xy(), tram))
                }))
    }

    pub(crate) fn blocks_step(&self, state: ClaimState, from: Vec3, to: Vec3, radius: f32) -> bool {
        self.blocks_step_with_deck_reach(state, from, to, radius, DECK_REACH)
    }

    pub(crate) fn blocks_driveway(&self, from: Vec3, to: Vec3, radius: f32) -> bool {
        self.blocks_step_with_deck_reach(ClaimState::Active, from, to, radius, 1.25)
    }

    fn blocks_step_with_deck_reach(
        &self,
        state: ClaimState,
        from: Vec3,
        to: Vec3,
        radius: f32,
        deck_reach: f32,
    ) -> bool {
        if from == to {
            return false;
        }
        if self.poses.is_empty() {
            return true;
        }
        // Pending claims close ingress while letting existing occupants drain.
        if state == ClaimState::Pending && self.overlaps(from, Footprint::Disc(radius)) {
            return false;
        }
        let extent = Vec2::splat(radius);
        let min = from.xy().min(to.xy()) - extent;
        let max = from.xy().max(to.xy()) + extent;
        if self.disjoint(min, max) {
            return false;
        }
        let step = Segment::new(from.xy(), to.xy());
        self.poses.iter().any(|&(point, body)| {
            if point.z + deck_reach < from.z.min(to.z)
                || point.z - deck_reach > from.z.max(to.z)
                || !step
                    .project(point.xy())
                    .is_close(point.xy(), radius + self.reach)
            {
                return false;
            }
            body.sections(point.xy()).unwrap().iter().any(|section| {
                section.is_close(from.xy(), radius)
                    || section.is_close(to.xy(), radius)
                    || section.intersects(&step)
                    || section
                        .segments()
                        .iter()
                        .any(|edge| step.project(edge.src).is_close(edge.src, radius))
            })
        })
    }

    pub(crate) fn blocks_body_step(
        &self,
        state: ClaimState,
        from: Vec3,
        to: Vec3,
        body: Footprint,
    ) -> bool {
        if let Footprint::Disc(radius) = body {
            return self.blocks_step(state, from, to, radius);
        }
        if from == to || (state == ClaimState::Pending && self.overlaps(from, body)) {
            return false;
        }
        // Translating the sections by half the step encloses the segment when
        // padded by its remaining half. Track articulation is rechecked at the
        // next movement waypoint using the installed travel path.
        let centre = (from + to) * 0.5;
        let padding = from.distance(to) * 0.5;
        self.overlaps(
            centre,
            Footprint::Sections(
                body.sections(Vec2::ZERO)
                    .unwrap()
                    .map(|section| section.expand(padding)),
            ),
        )
    }

    pub(crate) fn occupied(&self, grid: &TransportGrid, ignore: Option<Transporter>) -> bool {
        #[cfg(feature = "junction-work")]
        super::junction_work::query(false);
        #[cfg(feature = "junction-work")]
        let measure = super::junction_work::watches(self.turn.map(|turn| turn.parent));
        let reach = Vec2::splat(grid.max_radius());
        for (index, (handle, xy)) in grid
            .query_aabb(self.min - reach, self.max + reach)
            .enumerate()
        {
            #[cfg(feature = "junction-work")]
            if measure {
                super::junction_work::record(|work| work.grant_probes += 1);
            }
            if index >= MAX_SWEEP_CANDIDATES {
                #[cfg(feature = "junction-work")]
                super::junction_work::record(|work| work.capped_queries += 1);
                return true;
            }
            if ignore.is_some_and(|own| handle == own.0) {
                continue;
            }
            if let Some((_, state)) = grid.get(handle) {
                if self.overlaps(xy.z(state.height), grid.body(handle, state)) {
                    return true;
                }
            }
        }
        false
    }

    pub(crate) fn meets_turn(&self, map: &Map, id: TurnID) -> bool {
        let Some(turn) = map.get(id.parent).and_then(|joint| joint.find_turn(id)) else {
            return true;
        };
        let steps = (turn.points.length() / SAMPLE_STEP).ceil() as usize;
        let radius = if matches!(turn.kind, TurnKind::Crosswalk | TurnKind::WalkingCorner) {
            0.3
        } else {
            VehicleKind::Car.width() * 0.5
        };
        steps >= crate::map::MAX_TRAM_SWEEP_STEPS
            || (0..=steps).any(|i| {
                self.overlaps(
                    turn.points.point_along(i as f32 * SAMPLE_STEP),
                    Footprint::Disc(radius),
                )
            })
    }
}

fn tram_movements_conflict(a: &Sweep, b: &Sweep) -> bool {
    a.poses.is_empty()
        || b.poses.is_empty()
        || (!a.disjoint(b.min, b.max) && b.poses.iter().any(|&(pos, body)| a.overlaps(pos, body)))
}

pub(crate) fn pedestrian_body() -> Footprint {
    Footprint::Disc(0.3)
}

pub(crate) fn placement_clear(resources: &Resources, position: Vec3, body: Footprint) -> bool {
    let tram = resources.read::<TramTransit>();
    if tram.grants.is_empty() {
        return true;
    }
    let map = resources.read::<Map>();
    let blocked = tram
        .grants
        .sweeps(&map)
        .near(position, body.bound())
        .any(|(_, _, sweep)| sweep.overlaps(position, body));
    !blocked
}

pub(crate) fn vehicle_placement_clear(
    resources: &Resources,
    pose: geom::Transform,
    kind: VehicleKind,
) -> bool {
    placement_clear(
        resources,
        pose.pos,
        super::footprint(&super::TransportState {
            dir: pose.dir.xy(),
            radius: kind.body_length() * 0.5,
            ..Default::default()
        }),
    )
}

pub(crate) fn pedestrian_placement_clear(resources: &Resources, pos: Vec3) -> bool {
    placement_clear(resources, pos, pedestrian_body())
}

pub(crate) fn service_path_clear(resources: &Resources, path: &[Vec3], radius: f32) -> bool {
    let tram = resources.read::<TramTransit>();
    if tram.grants.is_empty() {
        return true;
    }
    let map = resources.read::<Map>();
    let sweeps = tram.grants.sweeps(&map);
    path.first().is_none_or(|&pos| {
        !sweeps.near(pos, radius).any(|(_, _, sweep)| sweep.overlaps(pos, Footprint::Disc(radius)))
    }) && path.windows(2).all(|pair| {
        !sweeps.along(pair[0], pair[1], radius)
            .any(|(_, _, sweep)| sweep.blocks_step(ClaimState::Active, pair[0], pair[1], radius))
    })
}

/// Pick a nearby sidewalk destination for a forced disembark or placement.
pub(crate) fn pedestrian_recovery_position(resources: &Resources, pos: Vec3) -> Option<Vec3> {
    let tram = resources.read::<TramTransit>();
    if tram.grants.is_empty() {
        return Some(pos);
    }
    let map = resources.read::<Map>();
    let sweeps = tram.grants.sweeps(&map);
    let clear = |p| {
        sweeps.near(p, pedestrian_body().bound())
            .all(|(_, _, sweep)| !sweep.overlaps(p, pedestrian_body()))
    };
    if clear(pos) {
        return Some(pos);
    }
    let lane = map.get(map.nearest_lane(
        pos,
        LaneKind::Walking,
        Some(VehicleKind::Tram.body_length()),
    )?)?;
    let along = distance_on_path(&lane.points, pos);
    // Search in both directions for up to one body length from the projection.
    let radius = VehicleKind::Tram.body_length() as i32;
    (0..=radius)
        .flat_map(|offset| [offset, -offset])
        .map(|offset| {
            lane.points
                .point_along((along + offset as f32).clamp(0.0, lane.points.length()))
        })
        .find(|&candidate| (candidate.z - pos.z).abs() <= 2.0 && clear(candidate))
}

pub(crate) fn approaching_turn(it: &crate::map_dynamic::Itinerary) -> Option<TurnID> {
    let route = it.get_route()?;
    match route.reversed_route.last()?.kind {
        TraverseKind::Turn(turn) => Some(turn),
        _ => None,
    }
}

pub(crate) fn tail_clear(map: &Map, turn: TurnID, center: Vec3, length: f32) -> bool {
    let Some(lane) = map.get(turn.dst) else {
        return false;
    };
    if lane.points.len() < 2 {
        return false;
    }
    distance_on_path(&lane.points, center) - length * 0.5 >= CLEAR_MARGIN
}

pub(crate) fn tram_half_length(grid: &TransportGrid, tram: &VehicleEnt) -> Option<f32> {
    let (_, state) = grid.get(tram.collider?.0)?;
    matches!(state.radius, 8.0 | 11.0).then_some(state.radius)
}

fn tram_request_rank(eta: u64, id: VehicleID) -> (u64, u64) {
    (eta, id.data().as_ffi())
}

pub(crate) fn tram_grant_update(world: &mut World, resources: &mut Resources) {
    let grid = resources.read::<TransportGrid>();
    if grid.max_radius() <= super::tram_footprint::BUS_RADIUS {
        return;
    }
    let map = resources.read::<Map>();
    let fire = resources.read::<crate::souls::service_dispatch::FireFleet>();
    let driveways = resources.read::<super::DrivewayTraffic>();
    let tick = elapsed_ticks(resources).0;
    let time = resources.read::<GameTime>().seconds;
    let mut overlay = resources.write::<TramTransit>();
    let grants = &mut overlay.grants;
    grants.refresh_cache(&map);
    let mut requests = Vec::new();

    for (id, tram) in world.vehicles.iter() {
        #[cfg(feature = "junction-work")]
        {
            let junction = tram.it.get_travers().and_then(|step| step.destination_intersection(map.lanes()));
            if super::junction_work::watches(junction) {
                super::junction_work::record(|work| work.grant_probes += 1);
            }
        }
        if !matches!(tram.vehicle.kind, VehicleKind::Tram) {
            continue;
        }
        let Some(half_length) = tram_half_length(&grid, tram) else {
            continue;
        };
        let next = approaching_turn(&tram.it);
        if let Some(claim) = grants.claims.get_mut(&id) {
            if claim.state == ClaimState::Active {
                let on_exit = tram.it.get_travers().map(|step| step.kind)
                    == Some(TraverseKind::Lane(claim.turn.dst));
                if !on_exit || !tail_clear(&map, claim.turn, tram.trans.pos, half_length * 2.0) {
                    if tram.speed.0 >= 0.01 {
                        claim.stopped_since = None;
                    } else if tick - *claim.stopped_since.get_or_insert(tick) >= STALL_RECOVER_TICKS
                    {
                        resources.read::<ParCommandBuffer<VehicleEnt>>().kill(id);
                    }
                    continue;
                }
                grants.release_all(id);
            } else if next != Some(claim.turn)
                || (claim.state == ClaimState::Cooldown && tick - claim.since >= COOLDOWN_TICKS)
            {
                grants.release_all(id);
            } else if claim.state == ClaimState::Cooldown {
                continue;
            }
        }

        let Some(turn) = next.filter(|turn| {
            tram.it
                .get_travers()
                .is_some_and(|leg| leg.kind == TraverseKind::Lane(turn.src))
        }) else {
            continue;
        };
        let Some(lane) = map.get(turn.src).filter(|lane| lane.kind == LaneKind::Tram) else {
            continue;
        };
        // Distance to the head along track so a curved approach sorts correctly.
        let distance =
            lane.points.length() - distance_on_path(&lane.points, tram.trans.pos) - half_length;
        let approach_speed = lane.speed_limit * tram.vehicle.kind.speed_factor();
        let gate = tram_braking_gate(lane.speed_limit);
        if distance <= gate && approach_speed > 0.0 {
            let eta = (distance.max(0.0) / approach_speed / DELTA).ceil() as u64;
            requests.push((eta, id, turn, half_length));
        }
    }

    requests.sort_unstable_by_key(|&(eta, id, ..)| tram_request_rank(eta, id));
    for (_, id, turn, half_length) in requests {
        #[cfg(feature = "junction-work")]
        let measure = super::junction_work::watches(Some(turn.parent));
        #[cfg(feature = "junction-work")]
        if measure {
            super::junction_work::record(|work| work.grant_probes += 1);
        }
        let tram = &world.vehicles[id];
        if !grants.sweep_cache.entries.contains_key(&id) {
            if grants.claims.len() >= MAX_TRAM_CLAIMS {
                continue;
            }
            let Some(sweep) = Sweep::new(&map, turn, half_length * 2.0) else {
                continue;
            };
            if fire.conflicts_with_tram_sweep(&sweep)
                || grants.sweep_cache.in_bounds(sweep.min, sweep.max, Some(turn.parent))
                    .any(|(_, _, other)| tram_movements_conflict(&sweep, other))
            {
                continue;
            }
            grants.claims.insert(
                id,
                Claim {
                    tram: id,
                    junction: turn.parent,
                    turn,
                    half_length,
                    state: ClaimState::Pending,
                    since: tick,
                    stopped_since: None,
                    active_start: None,
                },
            );
            grants.sweep_cache.insert(id, ClaimState::Pending, sweep);
        }
        let claim = grants.claims.get_mut(&id).unwrap();
        let (_, _, sweep) = &grants.sweep_cache.entries[&id];
        let signal_allows = match map.lanes()[turn.src].control.get_behavior(time) {
            TrafficBehavior::GREEN => true,
            TrafficBehavior::STOP => {
                let approach = &map.lanes()[turn.src].points;
                let distance = approach.length() - distance_on_path(approach, tram.trans.pos);
                tram.speed.0 < 0.01 && distance <= half_length + CLEAR_MARGIN
            }
            TrafficBehavior::RED | TrafficBehavior::ORANGE => false,
        };
        let age = tick - claim.since;
        let receiving = signal_allows
            && !driveways.crosses_tram_grant(sweep)
            && !driveways.priority_crossing_before_grant(
                &map,
                &tram.it,
                tram.trans.pos,
                grid.body(
                    tram.collider.unwrap().0,
                    grid.get(tram.collider.unwrap().0).unwrap().1,
                ),
                tram.speed.0,
                tick,
                sweep,
            )
            && super::junction_admission::tram_receiving_room(
                world,
                &map,
                &grid,
                id,
                turn,
                half_length,
            );
        let full_clear = receiving && !sweep.occupied(&grid, tram.collider);
        let trimmed = if receiving && !full_clear {
            // A tram following behind may already occupy the upstream part
            // of the pending sweep. It cannot reach the first tram's future
            // sweep while this claim holds.
            let approach = &map.lanes()[turn.src].points;
            let start = (distance_on_path(approach, tram.trans.pos) - approach.length()).min(0.0);
            Sweep::with_start(&map, turn, half_length * 2.0, Some(start))
                .filter(|sweep| !sweep.occupied(&grid, tram.collider))
                .map(|sweep| (start, sweep))
        } else {
            None
        };
        if full_clear || trimmed.is_some() {
            claim.state = ClaimState::Active;
            claim.since = tick;
            if let Some((start, sweep)) = trimmed {
                claim.active_start = Some(start);
                grants.sweep_cache.remove(id);
                grants.sweep_cache.insert(id, ClaimState::Active, sweep);
            } else {
                grants.sweep_cache.entries.get_mut(&id).unwrap().1 = ClaimState::Active;
            }
        } else if age >= PENDING_MAX_TICKS {
            claim.state = ClaimState::Cooldown;
            claim.since = tick;
            grants.sweep_cache.remove(id);
        }
    }
}

/// INT-B: takes the entity parts instead of `&VehicleEnt` so the pooled-collider
/// decision callbacks (which see no VehicleEnt) can apply the same cap.
pub(super) fn road_speed_cap(
    map: &Map,
    grants: &TramGrants,
    sweeps: &SweepIndex,
    owner: VehicleID,
    kind: VehicleKind,
    it: &Itinerary,
    trans: &Transform,
    speed: f32,
    body: Footprint,
) -> Option<f32> {
    let tram = matches!(kind, VehicleKind::Tram);
    if sweeps.is_empty() && !tram {
        return None;
    }
    let position = trans.pos;
    let goal = it.get_point()?;
    let deceleration = kind.deceleration();
    let mut cap = f32::INFINITY;
    if tram {
        if let Some(turn) = approaching_turn(it).filter(|turn| {
            it.get_travers()
                .is_some_and(|step| step.kind == TraverseKind::Lane(turn.src))
                && !grants.admits_tram(Some(owner), *turn)
        }) {
            let path = &map.get(turn.src)?.points;
            let distance = path.length()
                - distance_on_path(path, position)
                - body.extent(trans.dir.xy());
            cap = (2.0 * deceleration * distance.max(0.0)).sqrt();
        }
    }
    if speed > 0.0 {
        let travel = speed * DELTA + speed.powi(2) / (2.0 * deceleration);
        let step = goal - position;
        let step = if step.mag2() > travel * travel {
            step.normalize_to(travel)
        } else {
            step
        };
        let local: Vec<_> = sweeps.body_step(position, position + step, body).collect();
        let overlaps = |distance: f32| {
            local.iter().copied().any(|(id, state, sweep)| {
                *id != owner
                    && sweep.blocks_body_step(*state, position, position + step * distance, body)
            })
        };
        if overlaps(1.0) {
            let (mut low, mut high) = (0.0, 1.0);
            for _ in 0..6 {
                let middle = (low + high) * 0.5;
                if overlaps(middle) {
                    high = middle;
                } else {
                    low = middle;
                }
            }
            cap = cap.min((2.0 * deceleration * step.mag() * low).sqrt());
        }
    }
    cap.is_finite().then_some(cap)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{LaneID, LanePattern, LanePatternBuilder, RoadSegmentKind};
    use crate::map_dynamic::Itinerary;
    use crate::transportation::queue_diagnostics::QueueDiagnostics;
    use crate::transportation::{
        spawn_driving_tram, spawn_driving_vehicle, tram_berth_reached, RoadThroughput, RoadUserKind,
    };
    use crate::Simulation;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, Transform};

    fn flat() -> Simulation {
        crate::tests::init_test_simulation();
        Simulation::new_authored_flat(2, 6042).unwrap()
    }

    fn tram_pattern(driving_lanes: usize) -> LanePattern {
        let lanes: Vec<_> = std::iter::repeat_n((LaneKind::Driving, 10.0), driving_lanes)
            .chain([(LaneKind::Tram, 10.5), (LaneKind::Walking, 1.4)])
            .collect();
        LanePattern {
            lanes_forward: lanes.clone(),
            lanes_backward: lanes,
            local_one_way: false,
        }
    }

    fn crossing(lights: bool) -> (Simulation, TurnID) {
        crossing_with_seed(lights, 6042)
    }

    fn crossing_with_seed(lights: bool, seed: u64) -> (Simulation, TurnID) {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, seed).unwrap();
        let turn = {
            let mut map = sim.map_mut();
            let add = |map: &mut Map, x, y| {
                let xy = vec2(x, y);
                map.add_intersection(xy.z(map.environment().height(xy).unwrap()))
            };
            let west = add(&mut map, 100.0, 400.0);
            let junction = add(&mut map, 400.0, 400.0);
            let east = add(&mut map, 700.0, 400.0);
            let west_road = map
                .connect(
                    west,
                    junction,
                    &tram_pattern(if lights { 1 } else { 2 }),
                    RoadSegmentKind::Straight,
                )
                .unwrap();
            let east_road = map
                .connect(junction, east, &tram_pattern(1), RoadSegmentKind::Straight)
                .unwrap();
            if lights {
                let south = add(&mut map, 400.0, 120.0);
                let north = add(&mut map, 400.0, 680.0);
                let pattern = LanePatternBuilder::new().parking(false).build();
                map.connect(south, junction, &pattern, RoadSegmentKind::Straight)
                    .unwrap();
                map.connect(junction, north, &pattern, RoadSegmentKind::Straight)
                    .unwrap();
                map.try_update_intersection(south, |_| {}).unwrap();
                map.try_update_intersection(north, |_| {}).unwrap();
            }
            for at in [west, east, junction] {
                map.try_update_intersection(at, |_| {}).unwrap();
            }
            if lights {
                map.try_update_intersection(junction, |joint| {
                    joint.light_policy = crate::map::LightPolicy::Lights
                })
                .unwrap();
            }
            let turn = map.intersections()[junction]
                .turns()
                .find(|turn| {
                    turn.kind == TurnKind::Tram
                        && map.lanes()[turn.id.src].parent == west_road
                        && map.lanes()[turn.id.dst].parent == east_road
                })
                .expect("fixture tram turn from TR-A")
                .id;
            turn
        };
        (sim, turn)
    }

    fn on_lane(map: &Map, lane: LaneID, offset: f32) -> Transform {
        let (position, direction) = map.lanes()[lane].points.point_dir_along(offset);
        Transform::new_dir(position, direction)
    }

    fn place_tram(sim: &mut Simulation, turn: TurnID, approach: f32, half: f32) -> VehicleID {
        try_place_tram(sim, turn, approach, half).expect("tram fixture spawn")
    }

    fn try_place_tram(
        sim: &mut Simulation,
        turn: TurnID,
        approach: f32,
        half: f32,
    ) -> Option<VehicleID> {
        let (pose, it) = {
            let map = sim.map();
            let start = map.lanes()[turn.src].points.length() - approach;
            let it =
                Itinerary::tram_fixture_route(&map, turn.src, start, Some(turn), turn.dst, 50.0)
                    .unwrap();
            (on_lane(&map, turn.src, start), it)
        };
        let id = spawn_driving_tram(sim, pose, it)?;
        let handle = sim.world.vehicles[id].collider.unwrap().0;
        let map = sim.map();
        let mut grid = sim.write::<TransportGrid>();
        let (_, state) = grid.get_mut(handle).unwrap();
        state.radius = half;
        let body = super::super::footprint_on_route(
            &map,
            &sim.world.vehicles[id].it,
            pose.pos,
            state,
            Some(turn),
        );
        grid.set_tram_body(handle, body);
        Some(id)
    }

    fn schedule() -> crate::utils::scheduler::SeqSchedule {
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| {
            matches!(
                name,
                "pedestrian_decision_system"
                    | "transport_grid_synchronize"
                    | "tram_grant_update"
                    | "vehicle_decision_system"
                    | "vehicle_state_update_system"
                    | "itinerary_update"
            )
        });
        schedule
    }

    #[test]
    fn p8_tram_motion_articulated_footprint_and_stock_discs() {
        for half in [8.0, 11.0] {
            for index in 0..20_000 {
                let angle = index as f32 * std::f32::consts::TAU / 20_000.0;
                let arc = |radius: f32, theta: f32| vec2(theta.cos(), theta.sin()) * radius;
                let tram = arc(14.0, angle);
                let car = arc(18.65, angle);
                let body = Footprint::along(tram, half, |offset| arc(14.0, angle + offset / 14.0));
                assert!(!footprints_overlap(
                    (tram, body),
                    (car, Footprint::Disc(2.25))
                ));
                assert!(footprints_overlap(
                    (tram, body),
                    (tram, Footprint::Disc(2.25))
                ));
                assert_eq!(
                    footprints_overlap((tram, Footprint::Disc(2.25)), (car, Footprint::Disc(3.0))),
                    tram.is_close(car, 2.25 + 3.0),
                );
            }
        }
        let sim = flat();
        let grid = sim.read::<TransportGrid>();
        assert_eq!(grid.max_radius(), 4.5);
        for braking in [0.0, 4.0, 25.0, 100.0] {
            assert_eq!(
                grid.road_query_radius(braking, &Default::default()),
                12.0 + braking
            );
        }
    }

    #[test]
    fn p8_tram_motion_both_lengths_keep_moving_around_a_loop() {
        const TICKS: usize = 20_000;
        for half in [8.0, 11.0] {
            let (mut sim, lanes) = crate::map_dynamic::transit::tram_service_loop_fixture();
            let turns: Vec<_> = {
                let map = sim.map();
                lanes.iter().zip(lanes.iter().cycle().skip(1)).map(|(&from, &to)| {
                    let joint = map.lanes()[from].dst;
                    let turn = TurnID::new(joint, from, to, false);
                    assert!(Sweep::new(&map, turn, 2.0 * half).is_some());
                    turn
                }).collect()
            };
            let tram = place_tram(&mut sim, turns[0], 40.0, half);
            let mut schedule = schedule();
            let mut exits = 0;
            for _ in 0..TICKS {
                sim.tick(&mut schedule, &[]);
                let vehicle = &sim.world.vehicles[tram];
                let seconds = f64::from(sim.read::<GameTime>().seconds);
                if vehicle.it.has_ended(seconds) {
                    let current = turns[exits % turns.len()];
                    assert!(vehicle
                        .it
                        .get_travers()
                        .is_some_and(|step| { step.kind == TraverseKind::Lane(current.dst) }));
                    exits += 1;
                    let turn = turns[exits % turns.len()];
                    let route = Itinerary::tram_fixture_route(
                        &sim.map(),
                        turn.src,
                        50.0,
                        Some(turn),
                        turn.dst,
                        50.0,
                    )
                    .unwrap();
                    sim.world.vehicles[tram].it = route;
                }
            }
            eprintln!("loop body length={} m completed {exits} legs", 2.0 * half);
            assert!(exits >= turns.len());
            assert_eq!(sim.read::<TransportGrid>().len(), 1);
        }
    }

    #[test]
    fn p8_tram_motion_oriented_berth_and_spawn_extent() {
        for half in [8.0, 11.0] {
            let (mut sim, turn) = crossing(false);
            let tram = place_tram(&mut sim, turn, 70.0, half);
            let (pose, belt, platform) = {
                let map = sim.map();
                let lane = &map.lanes()[turn.src];
                (
                    sim.world.vehicles[tram].trans,
                    lane.points.length() - 70.0,
                    lane.points.length(),
                )
            };
            let actor = &sim.world.vehicles[tram];
            let valid = |pose, lane, window| {
                tram_berth_reached(
                    &sim.map(),
                    &actor.it,
                    pose,
                    lane,
                    actor.trans.dir,
                    window,
                    half * 2.0,
                )
            };
            assert!(valid(pose, turn.src, 0.0..=platform));
            assert!(!valid(pose, turn.dst, 0.0..=platform));
            assert!(!valid(
                Transform::new_dir(pose.pos, -pose.dir),
                turn.src,
                0.0..=platform
            ));
            assert!(!valid(pose, turn.src, belt - half + 0.25..=belt + half));
            let bad = Transform::new_dir(pose.pos + pose.dir * (half + 2.25 - 0.1), pose.dir);
            assert!(spawn_driving_vehicle(&mut sim, VehicleKind::Car, bad).is_none());
            let overpass = Transform::new_dir(bad.pos + Vec3::Z * 5.1, bad.dir);
            assert!(spawn_driving_vehicle(&mut sim, VehicleKind::Car, overpass).is_some());
            let side = pose.dir.xy().perpendicular().z0() * 4.65;
            assert!(spawn_driving_vehicle(
                &mut sim,
                VehicleKind::Car,
                Transform::new_dir(pose.pos + side, pose.dir)
            )
            .is_some());
        }
    }

    #[test]
    fn p8_tram_motion_exit_storage_tail_release_and_throughput() {
        for lights in [false, true] {
            for half in [8.0, 11.0] {
                let (mut sim, turn) = crossing(lights);
                let blocker = {
                    let pose = on_lane(&sim.map(), turn.dst, 2.0 * half - 2.0);
                    spawn_driving_vehicle(&mut sim, VehicleKind::Truck, pose).unwrap()
                };
                let tram = place_tram(&mut sim, turn, 38.0, half);
                let mut schedule = schedule();
                let mut pending = 0;
                let observe = |sim: &Simulation| sim.read::<TramTransit>().grants.claim(tram);
                for _ in 0..600 {
                    sim.tick(&mut schedule, &[]);
                    if let Some(claim) = observe(&sim) {
                        assert_eq!(claim.state, ClaimState::Pending);
                        pending += 1;
                    }
                }
                assert!(pending > 0);
                sim.read::<ParCommandBuffer<VehicleEnt>>().kill(blocker);
                crate::utils::scheduler::drain_commands(&mut sim);
                let dest_road = sim.map().lanes()[turn.dst].parent;
                let mut active = false;
                for _ in 0..(2 * PENDING_MAX_TICKS) {
                    sim.tick(&mut schedule, &[]);
                    let claim = observe(&sim);
                    active |= claim.is_some_and(|claim| claim.state == ClaimState::Active);
                    let actor = &sim.world.vehicles[tram];
                    if active && claim.is_none() {
                        assert!(tail_clear(&sim.map(), turn, actor.trans.pos, half * 2.0));
                        break;
                    }
                }
                assert!(active);
                assert!(observe(&sim).is_none());
                let elapsed = elapsed_ticks(&sim.resources).0;
                let throughput = sim.read::<RoadThroughput>();
                assert_eq!(
                    throughput.recent_count(dest_road, RoadUserKind::Tram, elapsed),
                    1
                );
                assert_eq!(throughput.recent(dest_road, elapsed), [0, 0, 1, 0]);
            }
        }
    }

    #[test]
    fn p8_tram_motion_direct_admission_claim_persistence_and_drop() {
        let (mut sim, turn) = crossing(true);
        let tram = place_tram(&mut sim, turn, 65.0, 11.0);
        let time = elapsed_ticks(&sim.resources).0;
        let tram_data = {
            let map = sim.map();
            let mut tram_data = sim.read::<TramTransit>().clone();
            tram_data.grants.reserve_fixture(&map, tram, turn, time);
            tram_data
        };
        let snapshot = Bincode::encode(&tram_data).unwrap();
        let restored: TramTransit = Bincode::decode(&snapshot).unwrap();
        assert_eq!(snapshot, Bincode::encode(&restored).unwrap());
        assert_eq!(
            restored.grants.claim(tram).unwrap().state,
            ClaimState::Active
        );
        assert!(restored.grants.validate(
            &sim.map(),
            sim.world(),
            &sim.read::<TransportGrid>(),
            time
        ));
        *sim.write::<TramTransit>() = restored;

        use crate::world_command::{PrepareBudget, Rejection, WorldCommand};
        let edit = WorldCommand::MapRemoveIntersection(turn.parent);
        let before = sim.hashes();
        assert!(matches!(
            edit.prepare_single(&sim, &mut PrepareBudget::for_preview(8192)),
            Err(Rejection::TramOccupied)
        ));
        assert_eq!(sim.hashes(), before);

        let path = TurnPath::new(&sim.map(), turn).unwrap().point(0.0);
        let position = Transform::new_dir(path, Vec3::X);
        let truck = crate::transportation::spawn_truck_at_depot(&mut sim, path);
        crate::transportation::unpark(&mut sim, truck);
        assert!(sim.world.vehicles[truck].collider.is_none());
        assert!(spawn_driving_vehicle(&mut sim, VehicleKind::Truck, position).is_none());
        assert!(!pedestrian_placement_clear(&sim.resources, path));
        assert!(!service_path_clear(
            &sim.resources,
            &[path, path + Vec3::X],
            3.0
        ));
        assert!(pedestrian_recovery_position(&sim.resources, path)
            .is_none_or(|safe| pedestrian_placement_clear(&sim.resources, safe)));

        sim.read::<ParCommandBuffer<VehicleEnt>>().kill(tram);
        crate::utils::scheduler::drain_commands(&mut sim);
        assert!(sim.read::<TramTransit>().grants.is_empty());
        assert!(pedestrian_placement_clear(&sim.resources, path));
        assert_eq!(sim.read::<TransportGrid>().len(), 0);
    }
    fn spawn_road_movement(
        sim: &mut Simulation,
        turn: TurnID,
        kind: VehicleKind,
        distance: f32,
    ) -> Option<VehicleID> {
        let (pose, itinerary) = {
            let map = sim.map();
            let start = map.lanes()[turn.src].points.length() - distance;
            let it = Itinerary::route_between_lanes(
                prototypes::Tick(sim.get_tick()),
                &map,
                (turn.src, start),
                (turn.dst, 50.0),
            )?;
            (on_lane(&map, turn.src, start), it)
        };
        super::super::vehicle::spawn_on_route(sim, kind, pose, itinerary)
    }

    fn walking_movement(sim: &Simulation, turn: TurnID) -> (Vec3, Itinerary) {
        use crate::map::{PathKind, TraverseDirection};
        let map = sim.map();
        let approach = 12.0;
        let outside = |lane: LaneID| {
            let lane = &map.lanes()[lane];
            let offset = if lane.dir_from(turn.parent) == TraverseDirection::Forward {
                approach
            } else {
                lane.points.length() - approach
            };
            lane.points.point_along(offset)
        };
        let from = outside(turn.src);
        let to = outside(turn.dst);
        let route = Itinerary::route(
            prototypes::Tick(sim.get_tick()),
            from,
            to,
            &map,
            PathKind::Pedestrian,
        )
        .expect("crosswalk route");
        assert!(route
            .get_route()
            .unwrap()
            .reversed_route
            .iter()
            .any(|step| step.kind == TraverseKind::Turn(turn)));
        (from, route)
    }

    #[test]
    fn p8_tram_spine_motion_sustained_freight_with_lights_and_merge() {
        const TICKS: u64 = 20_000;
        let layouts = [
            (true, false, true),
            (true, false, false),
            (false, false, false),
            (false, true, false),
        ];
        let cases = [8.0, 11.0].into_iter().flat_map(|half| {
            [6042, 6043].into_iter().flat_map(move |seed| {
                layouts.into_iter().map(move |layout| (half, seed, layout))
            })
        });
        for (half, seed, (lights, configured, freight_only)) in cases {
            let (mut sim, track) = crossing_with_seed(lights, seed);
            if configured {
                use crate::map::{ApproachRole, JunctionRules};
                let mut map = sim.map_mut();
                let source = map.lanes()[track.src].parent;
                let exit = map.lanes()[track.dst].parent;
                map.install_junction_rules(
                    track.parent,
                    JunctionRules::new(
                        vec![
                            (source, ApproachRole::Priority),
                            (exit, ApproachRole::Yield),
                        ],
                        Vec::new(),
                    )
                    .unwrap(),
                );
            }
            let (sweep, movements, crossing) = {
                let map = sim.map();
                let sweep = Sweep::new(&map, track, 2.0 * half).unwrap();
                let source = map.lanes()[track.src].parent;
                let exit = map.lanes()[track.dst].parent;
                let road = |lane| map.lanes()[lane].parent;
                let mut conflicts = map.intersections()[track.parent]
                    .turns()
                    .filter(|turn| {
                        turn.kind == TurnKind::Driving && sweep.meets_turn(&map, turn.id)
                    })
                    .map(|turn| turn.id)
                    .collect::<Vec<_>>();
                let first_conflict = conflicts[0];
                conflicts.sort_unstable_by_key(|turn| {
                    (road(turn.src) == source, road(turn.src) == exit, *turn)
                });
                let freight = conflicts[0];
                assert_eq!(map.lanes()[track.src].control.is_light(), lights);
                let right_turn = conflicts.iter().copied().find(|turn| {
                    let before = map.lanes()[turn.src].points.last_dir().unwrap().xy();
                    let after = map.lanes()[turn.dst].points.first_dir().unwrap().xy();
                    road(turn.src) == source && before.cross(after) < -0.3
                });
                let opposing = conflicts
                    .iter()
                    .copied()
                    .find(|turn| road(turn.src) == exit);
                let crossing = map.intersections()[track.parent]
                    .crosswalks()
                    .find(|turn| sweep.meets_turn(&map, turn.id))
                    .map(|turn| turn.id);
                if lights {
                    assert!(crossing.is_some());
                }
                let traffic = if freight_only {
                    [Some(first_conflict), None, None, None]
                } else {
                    [Some(freight), Some(freight), right_turn, opposing]
                };
                (sweep, traffic, crossing.filter(|_| !freight_only))
            };
            let mut walkers = Vec::new();
            if crossing.is_some() {
                let lot = sim.map().lots().keys().next().unwrap();
                let home = sim.map_mut().build_house(lot).unwrap();
                sim.write::<crate::map_dynamic::BuildingInfos>()
                    .insert(home);
                crate::souls::residence::on_house_built(&sim, home);
                sim.write::<crate::souls::residence::Residences>()
                    .by_building
                    .get_mut(&home)
                    .unwrap()
                    .capacity = 6;
                for i in 0..6 {
                    let human = crate::souls::human::spawn_human(&mut sim, home).unwrap();
                    walkers.push((human, false, 1 + i * 19));
                }
            }
            let mut schedule = schedule();
            let mut tram = None;
            let mut traffic = [None; 4];
            let mut exits = [0; 5];
            let mut longest_pending = 0;
            let mut walker_exits = 0;
            for now in 0..TICKS {
                if tram.is_none() {
                    let approach = if freight_only { 40.0 } else { 46.0 };
                    tram = try_place_tram(&mut sim, track, approach, half);
                }
                for (((slot, turn), kind), distance) in traffic
                    .iter_mut()
                    .zip(movements)
                    .zip([
                        VehicleKind::Truck,
                        VehicleKind::Truck,
                        VehicleKind::Car,
                        VehicleKind::Bus,
                    ])
                    .zip([if freight_only { 25.0 } else { 24.0 }, 48.0, 28.0, 32.0])
                {
                    if slot.is_none() {
                        *slot = turn
                            .and_then(|turn| spawn_road_movement(&mut sim, turn, kind, distance));
                    }
                }
                for (id, moving, next) in &mut walkers {
                    if !*moving && now >= *next {
                        use crate::transportation::{put_pedestrian_in_transport_grid, Location};

                        let (pos, route) = walking_movement(&sim, crossing.unwrap());
                        if !pedestrian_placement_clear(&sim.resources, pos) {
                            continue;
                        }
                        let collider = put_pedestrian_in_transport_grid(
                            &mut sim.write::<TransportGrid>(),
                            pos,
                        );
                        sim.world.edit_human(*id, |human| {
                            human.trans.pos = pos;
                            human.location = Location::Outside;
                            human.collider = Some(collider);
                            human.it = route;
                        });
                        *moving = true;
                    }
                }
                sim.tick(&mut schedule, &[]);
                let tick = elapsed_ticks(&sim.resources).0;
                let claim = tram.and_then(|tram| sim.read::<TramTransit>().grants.claim(tram));
                if let Some(claim) = claim {
                    assert_ne!(
                        claim.state,
                        ClaimState::Cooldown,
                        "pending expiry at tick {tick}, lights={lights}, configured={configured}, freight_only={freight_only}"
                    );
                    if claim.state == ClaimState::Pending {
                        longest_pending = longest_pending.max(tick - claim.since);
                    } else {
                        for &(id, moving, _) in &walkers {
                            let human = sim.get(id).unwrap();
                            assert!(
                                !moving || !sweep.overlaps(human.trans.pos, pedestrian_body()),
                                "active pedestrian overlap at tick {tick}, lights={lights}, configured={configured}, freight_only={freight_only}"
                            );
                        }
                        for mover in traffic.iter().flatten().map(|&id| &sim.world.vehicles[id]) {
                            let radius = mover.vehicle.kind.width() * 0.5;
                            assert!(
                                !sweep.overlaps(mover.trans.pos, Footprint::Disc(radius)),
                                "active overlap at tick {tick}, lights={lights}, configured={configured}, freight_only={freight_only}"
                            );
                        }
                    }
                }
                let seconds = f64::from(sim.read::<GameTime>().seconds);
                for (i, slot) in std::iter::once(&mut tram)
                    .chain(traffic.iter_mut())
                    .enumerate()
                {
                    if let Some(id) = *slot {
                        let vehicle = sim.world.vehicles.get(id).unwrap_or_else(|| {
                            panic!("movement {i} stalled at tick {tick}, lights={lights}, configured={configured}, freight_only={freight_only}")
                        });
                        if vehicle.it.has_ended(seconds) {
                            sim.read::<ParCommandBuffer<VehicleEnt>>().kill(id);
                            crate::utils::scheduler::drain_commands(&mut sim);
                            *slot = None;
                            exits[i] += 1;
                        }
                    }
                }
                for (id, moving, next) in &mut walkers {
                    if *moving && sim.get(*id).unwrap().it.has_ended(seconds) {
                        if let Some(handle) = sim.world.humans[*id].collider.take() {
                            sim.write::<TransportGrid>().remove_maintain(handle.0);
                        }
                        *moving = false;
                        *next = now + 20;
                        walker_exits += 1;
                    }
                }
            }
            eprintln!("body={} seed={seed} lights={lights} configured={configured}, freight_only={freight_only} exits={exits:?} walker_exits={walker_exits} longest_pending={longest_pending}", half * 2.0);
            assert!(longest_pending <= PENDING_DRAIN_TICKS, "pending for {longest_pending} ticks");
            if crossing.is_some() {
                assert!(walker_exits >= TICKS / (2 * PENDING_DRAIN_TICKS));
            }
            // Allow two maximum wait windows per completed movement.
            assert!(exits[0] >= TICKS / (2 * PENDING_DRAIN_TICKS), "{exits:?}");
            assert!(
                exits[1] + exits[2] >= TICKS / (2 * PENDING_DRAIN_TICKS),
                "{exits:?}"
            );
        }
    }

    #[test]
    fn p8_tram_spine_two_trams_contend_and_clear_without_overlapping() {
        use common::saveload::SnapshotRevision;
        use slotmapd::KeyData;

        let reused = VehicleID::from(KeyData::from_ffi((3 << 32) | 1));
        let fresh = VehicleID::from(KeyData::from_ffi((1 << 32) | 2));
        assert!(tram_request_rank(0, fresh) < tram_request_rank(0, reused));
        for (half, seed) in [(8.0, 6042), (11.0, 6043)] {
            let (mut sim, turn) = crossing_with_seed(false, seed);
            let lead = place_tram(&mut sim, turn, 12.0, half);
            let following = place_tram(&mut sim, turn, half + 24.0, half);
            let mut running = schedule();
            let mut activated = BTreeSet::new();
            let mut reopened = false;
            for _ in 0..(2 * PENDING_MAX_TICKS) {
                sim.tick(&mut running, &[]);
                let tram = sim.read::<TramTransit>();
                let active: Vec<_> = [lead, following].into_iter().filter(|&id| {
                    tram.grants.claim(id).is_some_and(|claim| claim.state == ClaimState::Active)
                }).collect();
                assert!(active.len() <= 1);
                for id in active {
                    activated.insert(id);
                    let map = sim.map();
                    let grid = sim.read::<TransportGrid>();
                    let other = if id == lead { following } else { lead };
                    let other = &sim.world.vehicles[other];
                    let handle = other.collider.unwrap().0;
                    let (_, state) = grid.get(handle).unwrap();
                    let sweep = Sweep::for_claim(&map, &tram.grants.claim(id).unwrap());
                    assert!(!sweep.overlaps(other.trans.pos, grid.body(handle, state)));
                    if !reopened && tram.grants.claim(id).unwrap().active_start.is_some() {
                        let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
                        let restored = TEST_TRAM_MOTION_LOAD.with(|flag| {
                            flag.set(true);
                            let restored = Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES);
                            flag.set(false);
                            restored.unwrap()
                        });
                        assert_eq!(restored.hashes(), sim.hashes());
                        reopened = true;
                    }
                }
                if activated.len() == 2 && tram.grants.is_empty() {
                    break;
                }
            }
            assert_eq!(activated.len(), 2, "body length {}", 2.0 * half);
            assert!(reopened, "the trimmed claim must round-trip");
            assert!(sim.read::<TramTransit>().grants.is_empty());
        }
    }

    #[test]
    fn p8_tram_spine_disjoint_reservations_stay_out_of_local_queries() {
        use slotmapd::KeyData;

        let (sim, turn) = crossing(true);
        let map = sim.map();
        let center = map.intersections()[turn.parent].pos;
        const CLAIMS: usize = 64;
        let mut dispersed = SweepIndex::default();
        let mut clustered = SweepIndex::default();
        for i in 0..CLAIMS {
            let owner = VehicleID::from(KeyData::from_ffi((1 << 32) | (i as u64 + 1)));
            let sweep = || Sweep::new(&map, turn, 22.0).unwrap();
            let mut distant = sweep();
            let offset = Vec3::Y * (300.0 * i as f32);
            distant.min += offset.xy();
            distant.max += offset.xy();
            for (position, _) in &mut distant.poses {
                *position += offset;
            }
            dispersed.insert(owner, ClaimState::Active, distant);
            clustered.insert(owner, ClaimState::Active, sweep());
        }
        assert_eq!(dispersed.near(center, 1.0).count(), 1);
        assert_eq!(clustered.near(center, 1.0).count(), CLAIMS);

        #[cfg(feature = "junction-work")]
        {
            use crate::transportation::junction_work;

            let id = VehicleID::from(KeyData::from_ffi((1 << 32) | (CLAIMS as u64 + 1)));
            let mut disjoint = Sweep::new(&map, turn, 22.0).unwrap();
            let center_xy = center.xy();
            let point = [center_xy + Vec2::X * 4.0, center_xy - Vec2::X * 4.0]
                .into_iter()
                .find(|&point| SweepIndex::cell(point) == SweepIndex::cell(center_xy))
                .unwrap();
            disjoint.min = point;
            disjoint.max = point;
            dispersed.insert(id, ClaimState::Active, disjoint);

            junction_work::begin(&[turn.parent]);
            let matches = dispersed.body_step(center, center, Footprint::Disc(1.0)).count();
            let work = junction_work::finish().unwrap();
            assert_eq!(matches, 1);
            assert_eq!(work.grant_probes, 2);

            junction_work::begin(&[turn.parent]);
            let matches = dispersed.along(center, center + Vec3::Z, 1.0).count();
            let work = junction_work::finish().unwrap();
            assert_eq!(matches, 1);
            assert_eq!(work.grant_probes, 2, "along");

            junction_work::begin(&[turn.parent]);
            let matches = dispersed.near(center, 1.0).count();
            let work = junction_work::finish().unwrap();
            assert_eq!(matches, 1);
            assert_eq!(work.grant_probes, 2, "near");
        }
    }

    #[cfg(feature = "junction-work")]
    #[test]
    fn p8_tram_spine_grant_acquisition_counts_disjoint_candidates() {
        use crate::transportation::junction_work;
        use slotmapd::KeyData;

        let (mut sim, turn) = crossing(true);
        let id = place_tram(&mut sim, turn, 20.0, 11.0);
        let measure = |sim: &mut Simulation| {
            junction_work::begin(&[turn.parent]);
            let (world, resources) = sim.world_res();
            tram_grant_update(world, resources);
            let work = junction_work::finish().unwrap();
            assert!(sim.read::<TramTransit>().grants.claim(id).is_some());
            work.grant_probes
        };
        let baseline = measure(&mut sim);
        {
            let map = sim.map();
            let mut tram = sim.write::<TramTransit>();
            tram.grants.release_all(id);
            let mut disjoint = Sweep::new(&map, turn, 22.0).unwrap();
            let point = [
                (disjoint.min, disjoint.min - Vec2::X),
                (disjoint.max, disjoint.max + Vec2::X),
                (disjoint.min, disjoint.min - Vec2::Y),
                (disjoint.max, disjoint.max + Vec2::Y),
            ]
            .into_iter()
            .find_map(|(edge, point)| {
                (SweepIndex::cell(edge) == SweepIndex::cell(point)).then_some(point)
            })
            .unwrap();
            assert!(disjoint.disjoint(point, point));
            disjoint.min = point;
            disjoint.max = point;
            // Acquisition charges the requesting junction, even for a claim from another junction.
            disjoint.turn = Some(TurnID { parent: map.lanes()[turn.src].src, ..turn });
            let other = VehicleID::from(KeyData::from_ffi((1 << 32) | 100));
            tram.grants.sweep_cache.insert(other, ClaimState::Active, disjoint);
        }
        assert_eq!(measure(&mut sim), baseline + 1);
    }

    #[test]
    fn p8_tram_spine_runtime_sweep_covers_the_same_braking_approach_as_the_map() {
        let (sim, track) = crossing(true);
        let map = sim.map();
        let turn = map.intersections()[track.parent].find_turn(track).unwrap();
        let points = &map.lanes()[track.src].points;
        let position = points.point_along(points.length() - 35.0);
        let path = geom::PolyLine3::new(vec![position - Vec3::Y, position + Vec3::Y]);
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        let projected = crate::map::TramSweep::new(turn, map.lanes(), 22.0, &mut work).unwrap();
        let live = Sweep::new(&map, track, 22.0).unwrap();
        assert!(live.overlaps(position, pedestrian_body()));
        assert!(projected.intersects_path(&path, 0.3, 3.0, &mut work).unwrap());
    }

    #[test]
    fn p8_tram_spine_conflicts_use_the_final_junction_movement_mask() {
        let (sim, tram_turn) = crossing(true);
        let mut map = sim.map_mut();
        let joint = &map.intersections()[tram_turn.parent];
        let movement = *joint.tram_conflicts(tram_turn).iter().find(|&&id| {
            joint.find_turn(id).is_some_and(|turn| turn.kind == TurnKind::Driving)
        }).unwrap();
        let rules = crate::map::JunctionRules::new(vec![], vec![movement]).unwrap();
        map.install_junction_rules(tram_turn.parent, rules);
        let joint = &map.intersections()[tram_turn.parent];
        assert!(joint.find_turn(movement).is_none());
        assert!(!joint.tram_conflicts(tram_turn).contains(&movement));
    }

    #[test]
    fn p8_tram_spine_authoritative_edit_preserves_adjacent_track_and_claims() {
        use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp, RoadUpgrade};
        use crate::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};

        let (mut sim, turn) = crossing(true);
        let road = {
            let map = sim.map();
            map.intersections()[turn.parent].roads.iter().copied()
                .find(|&road| !map.roads()[road].pattern(map.lanes()).has_tram()).unwrap()
        };
        let pattern = sim.map().roads()[road].pattern(sim.map().lanes());
        let mut budget = PrepareBudget::for_preview(crate::map::MAX_WATER_BATCH_WORK);
        let stamp = road_edit_stamp(&sim, road, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(pattern);
        let quote = preview_road_upgrade(&sim, road, stamp, &change, &mut budget).unwrap().quote;
        let before = sim.hashes();
        WorldCommand::MapUpgradeRoad {
            road,
            expected: stamp,
            change,
            quote,
        }.apply(&mut sim);
        assert!(sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
        let after = sim.hashes();
        assert_eq!(after["map"], before["map"]);
        assert_eq!(after["budget"], before["budget"]);

        let id = place_tram(&mut sim, turn, 42.0, 11.0);
        sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), id, turn, 0);
        let opposite = sim.map().lanes()[turn.src].src;
        let before = sim.hashes();
        WorldCommand::MapRemoveIntersection(opposite).apply(&mut sim);
        assert!(sim.read::<CommandOutcomes>().rejections_for(0).iter().any(|(_, reason)| matches!(reason, Rejection::TramOccupied)));
        assert_eq!(sim.hashes(), before);

        let (approach, split) = {
            let map = sim.map();
            let road = &map.roads()[map.lanes()[turn.src].parent];
            (road.id, road.points().point_along(road.length() * 0.5))
        };
        WorldCommand::MapMakeConnection {
            from: crate::map::MapProject { kind: crate::map::ProjectKind::Road(approach), pos: split },
            to: crate::map::MapProject::ground(split + Vec3::Y * 150.0),
            inter: None,
            pat: LanePatternBuilder::new().parking(false).build(),
        }.apply(&mut sim);
        assert!(sim.read::<CommandOutcomes>().rejections_for(0).iter().any(|(_, reason)| matches!(reason, Rejection::TramOccupied)));
        assert_eq!(sim.hashes(), before);

        sim.write::<TramTransit>().grants.release_all(id);
        let before = sim.hashes();
        WorldCommand::MapRemoveRoad(approach).apply(&mut sim);
        assert!(!sim.read::<CommandOutcomes>().rejections_for(0).is_empty());
        assert_eq!(sim.hashes(), before);
    }

    #[test]
    fn p8_tram_fix_bulk_link_preserves_far_end_turnout() {
        use crate::map::{MapProject, ProjectKind};
        use crate::world_command::{CommandOutcomes, WorldCommand};

        let (mut sim, turn) = crossing(true);
        let (arm, far, pattern) = {
            let map = sim.map();
            let junction = &map.intersections()[turn.parent];
            let road = junction.roads.iter().map(|&id| &map.roads()[id])
                .find(|road| !road.pattern(map.lanes()).has_tram()).unwrap();
            let far = &map.intersections()[road.other_end(junction.id).unwrap()];
            (road.id, MapProject { pos: far.pos, kind: ProjectKind::Intersection(far.id) },
                road.pattern(map.lanes()))
        };
        let tram = place_tram(&mut sim, turn, 42.0, 11.0);
        sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), tram, turn, 0);
        let direction = (far.pos - sim.map().intersections()[turn.parent].pos).normalize();
        let end = MapProject::ground(far.pos + direction * 80.0);
        let count = sim.map().roads().len();
        WorldCommand::MapMakeMultipleConnections(vec![far, end], vec![(0, 1, None, pattern)])
            .apply(&mut sim);
        let outcomes = sim.read::<CommandOutcomes>();
        assert!(outcomes.rejections_for(0).is_empty(), "{:?}", outcomes.rejections_for(0));
        drop(outcomes);
        assert_eq!(sim.map().roads().len(), count + 1);
        assert!(sim.map().get(arm).is_some());
        assert!(sim.read::<TramTransit>().grants.validate(
            &sim.map(), sim.world(), &sim.read::<TransportGrid>(), 0,
        ));
        let snapshot = sim.encode_slot(crate::SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
        let reopened = TEST_TRAM_MOTION_LOAD.with(|flag| {
            flag.set(true);
            let result = Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES);
            flag.set(false);
            result.unwrap()
        });
        assert_eq!(reopened.hashes(), sim.hashes());
    }

    #[test]
    fn int_b_f_tram_cooldown_holds_at_stock_green_approach() {
        for (workers, half) in [(1, 11.0), (1, 8.0), (4, 11.0), (4, 8.0)] {
            let (mut sim, turn) = crossing(false);
            let tram = place_tram(&mut sim, turn, 11.1, half);
            {
                let map = sim.map();
                assert!(!map.needs_junction_entry_checks());
                assert!(matches!(
                    map.lanes()[turn.src]
                        .control
                        .get_behavior(sim.read::<GameTime>().seconds),
                    TrafficBehavior::GREEN
                ));
                assert!(!sim.read::<QueueDiagnostics>().observing());
                let mut overlay = sim.write::<TramTransit>();
                let grants = &mut overlay.grants;
                grants.reserve_fixture(&map, tram, turn, 0);
                grants.cool_fixture(tram);
                grants.claims.get_mut(&tram).unwrap().half_length = half;
                assert!(grants.sweeps(&map).is_empty());
            }
            let mut schedule =
                Simulation::schedule_with_workers(workers.try_into().unwrap()).unwrap();
            schedule.set_policy(crate::utils::par::ParPolicy::Always);
            schedule.retain_systems(|name| name == "itinerary_update");
            for _ in 0..10 {
                sim.world.vehicles[tram].speed.0 = 0.4 / DELTA;
                sim.tick(&mut schedule, &[]);
            }

            let map = sim.map();
            let lane = &map.lanes()[turn.src].points;
            let distance_to_mouth =
                lane.length() - distance_on_path(lane, sim.world.vehicles[tram].trans.pos);
            assert!(
                (distance_to_mouth - half).abs() <= 0.02,
                "distance to mouth: {distance_to_mouth}, expected {half}"
            );
            drop(map);
            let bytes = sim
                .encode_slot(crate::SnapshotRevision::new(1))
                .unwrap()
                .into_snapshot_bytes();
            let loaded = TEST_TRAM_MOTION_LOAD.with(|flag| {
                flag.set(true);
                let result = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES);
                flag.set(false);
                result.unwrap()
            });
            assert_eq!(loaded.hashes(), sim.hashes());
        }
    }

    #[test]
    fn int_b_f_tram_empty_sweep_braking_matches_across_worker_counts() {
        use crate::utils::par::ParPolicy;
        use std::num::NonZeroUsize;

        let run = |workers| {
            let (mut sim, turn) = crossing(false);
            let tram = place_tram(&mut sim, turn, 11.1, 11.0);
            assert!(sim.read::<TramTransit>().grants.is_empty());
            assert!(!sim.read::<QueueDiagnostics>().observing());
            sim.world.vehicles[tram].speed.0 = 8.0;
            let handle = sim.world.vehicles[tram].collider.unwrap().0;
            sim.write::<TransportGrid>()
                .get_mut(handle)
                .unwrap()
                .1
                .speed = 8.0;
            let mut schedule =
                Simulation::schedule_with_workers(NonZeroUsize::new(workers).unwrap()).unwrap();
            schedule.set_policy(ParPolicy::Always);
            schedule.retain_systems(|name| {
                matches!(name, "vehicle_decision_system" | "itinerary_update")
            });
            sim.tick(&mut schedule, &[]);
            let vehicle = &sim.world.vehicles[tram];
            (vehicle.speed.0, vehicle.trans.pos)
        };
        let serial = run(1);
        assert!(serial.0 < 1.0, "serial approach speed: {}", serial.0);
        assert_eq!(run(4), serial);
    }

    #[test]
    fn p8_tram_fix_pending_claim_holds_new_car_at_entry() {
        let (mut sim, turn) = crossing(true);
        let tram = place_tram(&mut sim, turn, 65.0, 11.0);
        let (pose, it) = {
            let map = sim.map();
            let joint = &map.intersections()[turn.parent];
            let sweep = Sweep::new(&map, turn, 22.0).unwrap();
            let half = VehicleKind::Car.width() * 0.5;
            joint.tram_conflicts(turn).iter().filter_map(|&id| {
                let movement = joint.find_turn(id)?;
                if movement.kind != TurnKind::Driving {
                    return None;
                }
                let start = map.lanes()[id.src].points.length() - half - 0.05;
                let pose = on_lane(&map, id.src, start);
                let next = pose.pos + pose.dir * 0.4;
                if sweep.overlaps(pose.pos, Footprint::Disc(half))
                    || sweep.blocks_step(ClaimState::Active, pose.pos, next, half)
                {
                    return None;
                }
                let it = Itinerary::route_between_lanes(
                    prototypes::Tick(0), &map, (id.src, start), (id.dst, 40.0),
                )?;
                (it.get_route()?.reversed_route.last()?.kind == TraverseKind::Turn(id)).then_some((pose, it))
            }).next().expect("a conflicting entry upstream of the sweep")
        };
        let car = spawn_driving_vehicle(&mut sim, VehicleKind::Car, pose).unwrap();
        sim.world.vehicles[car].it = it;
        sim.world.vehicles[car].speed.0 = 0.4 / DELTA;
        {
            let map = sim.map();
            let mut overlay = sim.write::<TramTransit>();
            overlay.grants.reserve_fixture(&map, tram, turn, 0);
            let grants = &mut overlay.grants;
            grants.claims.get_mut(&tram).unwrap().state = ClaimState::Pending;
            grants.sweep_cache.entries.get_mut(&tram).unwrap().1 = ClaimState::Pending;
        }
        let mut schedule = Simulation::schedule();
        schedule.retain_systems(|name| name == "itinerary_update");
        sim.tick(&mut schedule, &[]);
        assert!(sim.world.vehicles[car].trans.pos.distance(pose.pos) < 0.12);
    }

    #[test]
    fn p8_tram_spine_load_refuses_conflicting_active_reservations() {
        use common::saveload::SnapshotRevision;

        let (mut sim, turn) = crossing(false);
        let lead = place_tram(&mut sim, turn, 15.0, 11.0);
        let following = place_tram(&mut sim, turn, 42.0, 11.0);
        let snapshot = |sim: &Simulation| {
            let bytes = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
            TEST_TRAM_MOTION_LOAD.with(|flag| {
                flag.set(true);
                let result = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES);
                flag.set(false);
                result
            })
        };
        sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), lead, turn, 0);
        assert_eq!(snapshot(&sim).unwrap().hashes(), sim.hashes());
        sim.write::<TramTransit>().grants.reserve_fixture(&sim.map(), following, turn, 0);
        let error = snapshot(&sim).err().expect("two active claims cannot reserve the same turnout");
        assert!(error.to_string().contains("junction reservations"), "{error}");
    }

    #[test]
    fn p8_tram_spine_load_requires_a_claim_for_an_occupied_turnout() {
        use common::saveload::SnapshotRevision;

        let (mut sim, turn) = crossing(true);
        let id = place_tram(&mut sim, turn, 42.0, 11.0);
        let mut running = schedule();
        for _ in 0..(2 * PENDING_MAX_TICKS) {
            sim.tick(&mut running, &[]);
            if sim.world.vehicles[id].it.get_travers().is_some_and(|step| step.kind == TraverseKind::Turn(turn)) {
                break;
            }
        }
        assert_eq!(sim.world.vehicles[id].it.get_travers().unwrap().kind, TraverseKind::Turn(turn));
        let load = |sim: &Simulation| {
            let snapshot = sim.encode_slot(SnapshotRevision::new(1)).unwrap().into_snapshot_bytes();
            TEST_TRAM_MOTION_LOAD.with(|flag| {
                flag.set(true);
                let result = Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES);
                flag.set(false);
                result
            })
        };
        assert_eq!(load(&sim).unwrap().hashes(), sim.hashes());
        let grants = sim.read::<TramTransit>().grants.clone();
        sim.write::<TramTransit>().grants.release_all(id);
        let error = load(&sim).err().expect("occupied turnout must have a claim");
        assert!(error.to_string().contains("junction reservations"), "{error}");

        sim.write::<TramTransit>().grants = grants;
        for _ in 0..PENDING_MAX_TICKS {
            sim.tick(&mut running, &[]);
            if sim.world.vehicles[id].it.get_travers().unwrap().kind == TraverseKind::Lane(turn.dst) {
                break;
            }
        }
        let vehicle = &sim.world.vehicles[id];
        assert_eq!(vehicle.it.get_travers().unwrap().kind, TraverseKind::Lane(turn.dst));
        assert!(!tail_clear(&sim.map(), turn, vehicle.trans.pos, VehicleKind::Tram.body_length()));
        assert_eq!(load(&sim).unwrap().hashes(), sim.hashes());
        sim.write::<TramTransit>().grants.release_all(id);
        assert!(load(&sim).is_err(), "an exit lane with a tail in the turnout needs its claim");
    }

    #[test]
    fn p8_tram_motion_stationary_claim_resumes_and_recovers() {
        use common::saveload::SnapshotRevision;
        use prototypes::Tick;

        let (mut original, turn) = crossing(true);
        let id = place_tram(&mut original, turn, 42.0, 11.0);
        let mut running = schedule();
        let other_turn = {
            let map = original.map();
            let sweep = Sweep::new(&map, turn, VehicleKind::Tram.body_length()).unwrap();
            let other = map.intersections()[turn.parent]
                .turns()
                .find(|candidate| {
                    candidate.kind == TurnKind::Driving
                        && map.lanes()[candidate.id.src].parent != map.lanes()[turn.src].parent
                        && sweep.meets_turn(&map, candidate.id)
                })
                .unwrap()
                .id;
            other
        };
        let mut entered = false;
        for _ in 0..(2 * PENDING_MAX_TICKS) {
            original.tick(&mut running, &[]);
            if original.world.vehicles[id]
                .it
                .get_travers()
                .is_some_and(|step| step.kind == TraverseKind::Turn(turn))
            {
                entered = true;
                break;
            }
        }
        assert!(entered);
        original.world.vehicles[id].vehicle.wait_time = 100_000.0;
        original.world.vehicles[id].speed.0 = 0.0;
        let (pose, itinerary) = {
            let map = original.map();
            let start = map.lanes()[other_turn.src].points.length() - 34.0;
            let it = Itinerary::route_between_lanes(
                Tick(original.get_tick()),
                &map,
                (other_turn.src, start),
                (other_turn.dst, 50.0),
            )
            .unwrap();
            (on_lane(&map, other_turn.src, start), it)
        };
        let bus =
            super::super::vehicle::spawn_on_route(&mut original, VehicleKind::Bus, pose, itinerary)
                .unwrap();
        let following = place_tram(&mut original, turn, 84.0, 11.0);
        let snapshot = original
            .encode_slot(SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let mut resumed = TEST_TRAM_MOTION_LOAD.with(|flag| {
            flag.set(true);
            let restored =
                Simulation::load_compressed_snapshot(&snapshot, crate::MAX_SNAPSHOT_BYTES);
            flag.set(false);
            restored.unwrap()
        });
        let mut resumed_schedule = schedule();
        let sweep = Sweep::new(&original.map(), turn, VehicleKind::Tram.body_length()).unwrap();
        let mut observed_green = false;
        for _ in 0..PENDING_MAX_TICKS {
            original.tick(&mut running, &[]);
            resumed.tick(&mut resumed_schedule, &[]);
            let clock = original.read::<GameTime>().seconds;
            observed_green |= matches!(
                original.map().lanes()[other_turn.src]
                    .control
                    .get_behavior(clock),
                TrafficBehavior::GREEN
            );
            for sim in [&original, &resumed] {
                assert_eq!(
                    sim.read::<TramTransit>().grants.claim(id).unwrap().state,
                    ClaimState::Active
                );
                assert!(!sweep.overlaps(sim.world.vehicles[bus].trans.pos, Footprint::Disc(4.5)));
                assert!(!sim
                    .read::<TramTransit>()
                    .grants
                    .claim(following)
                    .is_some_and(|claim| claim.state == ClaimState::Active));
            }
        }
        assert!(observed_green);
        assert_eq!(original.hashes(), resumed.hashes());

        for _ in PENDING_MAX_TICKS..=STALL_RECOVER_TICKS + 3 {
            resumed.tick(&mut resumed_schedule, &[]);
            if !resumed.world.vehicles.contains_key(id) {
                break;
            }
        }
        assert!(!resumed.world.vehicles.contains_key(id));
        assert!(resumed.read::<TramTransit>().grants.claim(id).is_none());
        assert_eq!(resumed.read::<TransportGrid>().len(), 2);
    }
}
