use std::collections::BTreeMap;

use geom::{Intersect, Segment, Vec2, Vec3};
use serde::{Deserialize, Serialize};

use crate::map::{Map, TrafficBehavior, TraverseKind, TurnID, TurnKind};
use crate::map_dynamic::distance_on_path;
use crate::map_dynamic::transit::{elapsed_ticks, TramTransit};
use crate::utils::resources::Resources;
use crate::world::VehicleID;
use crate::World;
use prototypes::GameTime;

use super::tram_footprint::{Footprint, TurnPath, TRAM_HALF_WIDTH};
use super::{footprints_overlap, TransportGrid, Transporter, VehicleKind};

pub(crate) const PENDING_MAX_TICKS: u64 = 1_500;
const COOLDOWN_TICKS: u64 = 100;
pub(crate) const CLEAR_MARGIN: f32 = 0.5;
const MAX_SWEEP_CANDIDATES: usize = 256;
const MAX_SWEEP_SAMPLES: usize = 2_048;
const SAMPLE_STEP: f32 = 0.25;
const MIN_SECTION_CHORD: f32 = 4.0;
const SWEEP_PADDING: f32 = 0.25;
const DECK_REACH: f32 = 5.0 + SAMPLE_STEP * 0.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum ClaimState {
    Pending,
    Active,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub(crate) struct Claim {
    pub(crate) turn: TurnID,
    pub(crate) state: ClaimState,
    pub(crate) since: u64,
}

#[derive(Default, Serialize, Deserialize)]
pub(crate) struct TramGrants {
    claims: BTreeMap<VehicleID, Claim>,
    cooldown: BTreeMap<VehicleID, u64>,
}

impl TramGrants {
    pub(crate) fn is_empty(&self) -> bool {
        self.claims.is_empty()
    }

    pub(crate) fn claim(&self, tram: VehicleID) -> Option<Claim> {
        self.claims.get(&tram).copied()
    }

    pub(crate) fn release(&mut self, tram: VehicleID) {
        self.claims.remove(&tram);
        self.cooldown.remove(&tram);
    }

    #[cfg(test)]
    pub(crate) fn blocks(&self, map: &Map, owner: Option<VehicleID>, turn: TurnID) -> bool {
        self.sweeps(map)
            .any(|(id, _, sweep)| Some(id) != owner && sweep.meets_turn(map, turn))
    }

    pub(crate) fn admits_tram(&self, tram: Option<VehicleID>, turn: TurnID) -> bool {
        tram.and_then(|id| self.claim(id))
            .is_some_and(|claim| claim.turn == turn && claim.state == ClaimState::Active)
    }

    pub(crate) fn sweeps<'a>(
        &'a self,
        map: &'a Map,
    ) -> impl Iterator<Item = (VehicleID, ClaimState, Sweep)> + 'a {
        self.claims.iter().map(|(&id, claim)| {
            (
                id,
                claim.state,
                Sweep::new(map, claim.turn, VehicleKind::Tram.width())
                    .unwrap_or_else(Sweep::unavailable),
            )
        })
    }

    pub(crate) fn request(
        &mut self,
        map: &Map,
        tram: VehicleID,
        turn: TurnID,
        tick: u64,
        ready: impl FnOnce() -> bool,
    ) {
        if self.cooldown.get(&tram).is_some_and(|&until| tick < until) {
            return;
        }
        self.cooldown.remove(&tram);
        if self.claim(tram).is_none() {
            if self
                .claims
                .values()
                .any(|claim| tram_movements_conflict(map, claim.turn, turn))
            {
                return;
            }
            self.claims.insert(
                tram,
                Claim {
                    turn,
                    state: ClaimState::Pending,
                    since: tick,
                },
            );
        }
        let claim = self.claims.get_mut(&tram).unwrap();
        if claim.state == ClaimState::Pending {
            if ready() {
                claim.state = ClaimState::Active;
            } else if tick - claim.since >= PENDING_MAX_TICKS {
                self.claims.remove(&tram);
                self.cooldown.insert(tram, tick + COOLDOWN_TICKS);
            }
        }
    }

    pub(crate) fn validate(&self, map: &Map, world: &World, now: u64) -> bool {
        self.claims.len() <= 1_280
            && self.cooldown.len() <= 640
            && self.claims.iter().all(|(id, claim)| {
                claim.since <= now
                    && world.vehicles.get(*id).is_some_and(|vehicle| {
                        matches!(vehicle.vehicle.kind, VehicleKind::Tram)
                            && map
                                .get(claim.turn.parent)
                                .and_then(|i| i.find_turn(claim.turn))
                                .is_some_and(|turn| turn.kind == TurnKind::Tram)
                    })
            })
    }
}

/// The area occupied from the head reaching the junction through measured tail clearance.
pub(crate) struct Sweep {
    poses: Vec<(Vec3, Footprint)>,
    min: Vec2,
    max: Vec2,
    reach: f32,
}

impl Sweep {
    pub(crate) fn new(map: &Map, id: TurnID, length: f32) -> Option<Self> {
        let path = TurnPath::new(map, id)?;
        let half = length * 0.5;
        let start = -half;
        let end = path.turn_length() + half + super::junction_admission::GAP;
        let steps = ((end - start) / SAMPLE_STEP).ceil() as usize;
        if steps >= MAX_SWEEP_SAMPLES {
            return None;
        }
        let mut poses = Vec::with_capacity(steps + 1);
        for step in 0..=steps {
            let progress = (start + step as f32 * SAMPLE_STEP).min(end);
            let sections = path.body(progress, half).sections(Vec2::ZERO)?;
            if sections
                .iter()
                .any(|section| section.axis()[1].mag2() < MIN_SECTION_CHORD.powi(2))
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
            poses,
            min,
            max,
            reach,
        })
    }

    fn unavailable() -> Self {
        Self {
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
            if point.z + DECK_REACH < from.z.min(to.z)
                || point.z - DECK_REACH > from.z.max(to.z)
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

    pub(crate) fn occupied(&self, grid: &TransportGrid, ignore: Option<Transporter>) -> bool {
        let reach = Vec2::splat(grid.max_radius());
        for (index, (handle, xy)) in grid
            .query_aabb(self.min - reach, self.max + reach)
            .enumerate()
        {
            if index >= MAX_SWEEP_CANDIDATES {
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

    #[cfg(test)]
    fn meets_turn(&self, map: &Map, id: TurnID) -> bool {
        let Some(turn) = map.get(id.parent).and_then(|joint| joint.find_turn(id)) else {
            return true;
        };
        let steps = (turn.points.length() / SAMPLE_STEP).ceil() as usize;
        let radius = if matches!(turn.kind, TurnKind::Crosswalk | TurnKind::WalkingCorner) {
            0.3
        } else {
            VehicleKind::Car.width() * 0.5
        };
        steps >= MAX_SWEEP_SAMPLES
            || (0..=steps).any(|i| {
                self.overlaps(
                    turn.points.point_along(i as f32 * SAMPLE_STEP),
                    Footprint::Disc(radius),
                )
            })
    }
}

fn tram_movements_conflict(map: &Map, a: TurnID, b: TurnID) -> bool {
    if a == b || a.dst == b.dst {
        return true;
    }
    let length = VehicleKind::Tram.width();
    let (Some(a), Some(b)) = (Sweep::new(map, a, length), Sweep::new(map, b, length)) else {
        return true;
    };
    !a.disjoint(b.min, b.max) && b.poses.iter().any(|&(pos, body)| a.overlaps(pos, body))
}

pub(crate) fn pedestrian_body() -> Footprint {
    Footprint::Disc(0.3)
}

pub(super) fn placement_clear(resources: &Resources, position: Vec3, body: Footprint) -> bool {
    let tram = resources.read::<TramTransit>();
    if tram.grants.is_empty() {
        return true;
    }
    let map = resources.read::<Map>();
    let blocked = tram
        .grants
        .sweeps(&map)
        .any(|(_, _, sweep)| sweep.overlaps(position, body));
    !blocked
}

pub(crate) fn approaching_turn(it: &crate::map_dynamic::Itinerary) -> Option<TurnID> {
    match it.get_route()?.reversed_route.last()?.kind {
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

pub(crate) fn tram_grant_update(world: &mut World, resources: &mut Resources) {
    let grid = resources.read::<TransportGrid>();
    if grid.max_radius() <= 4.5 {
        return;
    }
    let map = resources.read::<Map>();
    let tick = elapsed_ticks(resources).0;
    let time = resources.read::<GameTime>().seconds;
    let mut overlay = resources.write::<TramTransit>();
    let grants = &mut overlay.grants;
    let mut requests = Vec::new();

    for (id, tram) in world.vehicles.iter() {
        if !matches!(tram.vehicle.kind, VehicleKind::Tram) {
            continue;
        }
        let length = tram.vehicle.kind.width();
        let current = tram.it.get_travers().map(|step| step.kind);
        if let Some(claim) = grants.claim(id) {
            if claim.state == ClaimState::Active {
                if current == Some(TraverseKind::Lane(claim.turn.dst))
                    && tail_clear(&map, claim.turn, tram.trans.pos, length)
                {
                    grants.release(id);
                } else {
                    continue;
                }
            } else if approaching_turn(&tram.it) != Some(claim.turn) {
                grants.release(id);
            }
        }

        let Some(turn) = approaching_turn(&tram.it) else {
            continue;
        };
        let Some(lane) = map.get(turn.src) else {
            continue;
        };
        let distance = lane.points.last().distance(tram.trans.pos) - length * 0.5;
        let gate = lane.speed_limit.powi(2) / (2.0 * tram.vehicle.kind.deceleration()) + 4.0;
        if distance <= gate {
            let eta = (distance.max(0.0) / lane.speed_limit / prototypes::DELTA).ceil() as u64;
            requests.push((eta, id, turn));
        }
    }

    requests.sort_unstable();
    for (_, id, turn) in requests {
        let tram = &world.vehicles[id];
        let length = tram.vehicle.kind.width();
        grants.request(&map, id, turn, tick, || {
            map.get(turn.src).is_some_and(|lane| {
                matches!(lane.control.get_behavior(time), TrafficBehavior::GREEN)
            }) && super::junction_admission::tram_receiving_room(
                world,
                &map,
                &grid,
                id,
                turn,
                length * 0.5,
            ) && Sweep::new(&map, turn, length)
                .is_some_and(|sweep| !sweep.occupied(&grid, tram.collider))
        });
    }
}
