use std::collections::BTreeMap;

use geom::{Vec2, Vec3};
use serde::{Deserialize, Serialize};

use crate::map::{Map, TrafficBehavior, TraverseKind, TurnID, TurnKind};
use crate::map_dynamic::transit::{elapsed_ticks, TramTransit};
use crate::utils::resources::Resources;
use crate::world::VehicleID;
use crate::World;
use prototypes::GameTime;

use super::tram_footprint::Footprint;
use super::{
    footprint, footprints_overlap, TransportGrid, TransportState, Transporter, VehicleKind,
};

pub(crate) const PENDING_MAX_TICKS: u64 = 1_500;
const COOLDOWN_TICKS: u64 = 100;
pub(crate) const CLEAR_MARGIN: f32 = 0.5;
const MAX_SWEEP_CANDIDATES: usize = 256;
const MAX_SWEEP_SAMPLES: usize = 2_048;
const SAMPLE_STEP: f32 = 0.5;
const ENTRY_ZONE: f32 = 12.0;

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

    pub(crate) fn blocks(&self, map: &Map, owner: Option<VehicleID>, turn: TurnID) -> bool {
        self.claims
            .iter()
            .any(|(&id, claim)| Some(id) != owner && movements_conflict(map, claim.turn, turn))
    }

    pub(crate) fn hold_entry(
        &self,
        map: &Map,
        owner: Option<VehicleID>,
        tram: bool,
        turn: TurnID,
    ) -> bool {
        if tram {
            return owner
                .and_then(|id| self.claim(id))
                .is_none_or(|claim| claim.turn != turn || claim.state != ClaimState::Active);
        }
        self.blocks(map, owner, turn)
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
            if self.blocks(map, Some(tram), turn) {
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
            if tick - claim.since >= PENDING_MAX_TICKS {
                self.claims.remove(&tram);
                self.cooldown.insert(tram, tick + COOLDOWN_TICKS);
            } else if ready() {
                claim.state = ClaimState::Active;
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

/// Body poses sampled from the approach mouth, through the turn and into the exit.
pub(crate) struct Sweep {
    poses: Vec<(Vec3, Footprint)>,
    min: Vec2,
    max: Vec2,
    entry_z: f32,
}

impl Sweep {
    pub(crate) fn new(map: &Map, id: TurnID, length: f32) -> Option<Self> {
        let turn = map.get(id.parent)?.find_turn(id)?;
        let approach = &map.get(id.src)?.points;
        let exit = &map.get(id.dst)?.points;
        let half = length * 0.5;
        let mut poses = Vec::new();
        for (path, start, end) in [
            (
                approach,
                (approach.length() - half).max(0.0),
                approach.length(),
            ),
            (&turn.points, 0.0, turn.points.length()),
            (exit, 0.0, (half + CLEAR_MARGIN).min(exit.length())),
        ] {
            let steps = ((end - start) / SAMPLE_STEP).ceil() as usize;
            if steps > MAX_SWEEP_SAMPLES.saturating_sub(poses.len()) {
                return None;
            }
            for step in 0..=steps {
                let (point, dir) =
                    path.point_dir_along((start + step as f32 * SAMPLE_STEP).min(end));
                let body = footprint(&TransportState {
                    dir: dir.xy(),
                    radius: half,
                    ..Default::default()
                });
                poses.push((point, body));
            }
        }
        let reach = poses.first()?.1.bound();
        let entry_z = approach.last().z;
        let min = poses.iter().map(|(pos, _)| pos.xy()).reduce(Vec2::min)? - Vec2::splat(reach);
        let max = poses.iter().map(|(pos, _)| pos.xy()).reduce(Vec2::max)? + Vec2::splat(reach);
        Some(Self {
            poses,
            min,
            max,
            entry_z,
        })
    }

    pub(crate) fn overlaps(&self, pos: Vec3, body: Footprint) -> bool {
        self.poses.iter().any(|&(point, tram)| {
            (pos.z - point.z).abs() <= 5.0
                && footprints_overlap((pos.xy(), body), (point.xy(), tram))
        })
    }

    fn meets_turn(&self, map: &Map, id: TurnID) -> bool {
        let Some(turn) = map
            .get(id.parent)
            .and_then(|junction| junction.find_turn(id))
        else {
            return true;
        };
        let steps = (turn.points.length() / SAMPLE_STEP).ceil() as usize;
        if steps > MAX_SWEEP_SAMPLES {
            return true;
        }
        let half = if matches!(turn.kind, TurnKind::Crosswalk | TurnKind::WalkingCorner) {
            0.3
        } else {
            2.25
        };
        (0..=steps).any(|i| {
            self.overlaps(
                turn.points.point_along(i as f32 * SAMPLE_STEP),
                Footprint::Disc(half),
            )
        })
    }

    pub(crate) fn occupied(
        &self,
        map: &Map,
        id: TurnID,
        grid: &TransportGrid,
        ignore: Option<Transporter>,
        zone: f32,
    ) -> bool {
        let candidate_reach = Vec2::splat(grid.max_radius() + zone);
        let entries = map.intersections()[id.parent]
            .turns()
            .filter(|turn| turn.id != id && self.meets_turn(map, turn.id))
            .filter_map(|turn| map.get(turn.id.src))
            .map(|lane| {
                let end = lane.points.last();
                let start = lane
                    .points
                    .point_along((lane.points.length() - zone).max(0.0));
                geom::Segment::new(start.xy(), end.xy())
            })
            .collect::<Vec<_>>();
        let mut candidates = 0;
        for (handle, xy) in grid.query_aabb(self.min - candidate_reach, self.max + candidate_reach)
        {
            if ignore.is_some_and(|own| handle == own.0) {
                continue;
            }
            candidates += 1;
            if candidates > MAX_SWEEP_CANDIDATES {
                return true;
            }
            let Some((_, state)) = grid.get(handle) else {
                continue;
            };
            let pos = xy.z(state.height);
            let body = footprint(state);
            if self.overlaps(pos, body) {
                return true;
            }
            if zone > 0.0
                && (state.height - self.entry_z).abs() <= 5.0
                && entries
                    .iter()
                    .any(|entry| entry.project(xy).is_close(xy, body.bound()))
            {
                return true;
            }
        }
        false
    }
}

fn movements_conflict(map: &Map, a: TurnID, b: TurnID) -> bool {
    if a.parent != b.parent {
        return false;
    }
    if a == b || a.dst == b.dst {
        return true;
    }
    let length = VehicleKind::Tram.width();
    Sweep::new(map, a, length).is_none_or(|sweep| sweep.meets_turn(map, b))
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
    let (point, segment) = lane.points.project_segment(center);
    lane.points
        .segments()
        .take(segment.saturating_sub(1))
        .map(|segment| segment.vec().mag())
        .sum::<f32>()
        + lane.points[segment.saturating_sub(1)].distance(point)
        - length * 0.5
        >= CLEAR_MARGIN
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
                .is_some_and(|sweep| !sweep.occupied(&map, turn, &grid, tram.collider, ENTRY_ZONE))
        });
    }
}
