use super::indexed_astar;
use crate::map::{
    IntersectionID, Lane, LaneID, LaneKind, LanePatternBuilder, Map, Traversable,
    TraverseDirection, TraverseKind, TurnID,
};
use common::{hash_u64, FastMap};
use geom::{PolyLine3, Vec3};
use ordered_float::OrderedFloat;
use prototypes::Tick;
use serde::{Deserialize, Serialize};
use slotmapd::Key;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};

#[path = "../map_dynamic/route_cache.rs"]
mod route_cache;
use route_cache::{walk_state, WalkRouteCache, WalkState};

pub trait Pathfinder {
    fn path(
        &self,
        map: &Map,
        tick: Tick,
        start: Traversable,
        end: LaneID,
    ) -> Option<Vec<Traversable>>;
    fn nearest_lane(&self, map: &Map, pos: Vec3) -> Option<LaneID>;
    fn local_route(&self, map: &Map, lane: LaneID, start: Vec3, end: Vec3) -> Option<PolyLine3>;
    fn authorized_lane(&self, kind: LaneKind) -> bool;
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum PathKind {
    Pedestrian,
    Vehicle,
    Rail,
    Tram,
}

/// Route selection for a road-going vehicle.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PathMode {
    Vehicle,
    Tram,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TramRouteError {
    EndpointNotTram,
    NoRoute,
    Budget,
}

impl Pathfinder for PathKind {
    fn path(
        &self,
        map: &Map,
        tick: Tick,
        start: Traversable,
        end: LaneID,
    ) -> Option<Vec<Traversable>> {
        match self {
            PathKind::Pedestrian => PedestrianPath.path(map, tick, start, end),
            PathKind::Vehicle => CarPath.path(map, tick, start, end),
            PathKind::Rail => RailPath.path(map, tick, start, end),
            PathKind::Tram => TramPath.path(map, tick, start, end),
        }
    }

    fn nearest_lane(&self, map: &Map, pos: Vec3) -> Option<LaneID> {
        match self {
            PathKind::Pedestrian => PedestrianPath.nearest_lane(map, pos),
            PathKind::Vehicle => CarPath.nearest_lane(map, pos),
            PathKind::Rail => RailPath.nearest_lane(map, pos),
            PathKind::Tram => TramPath.nearest_lane(map, pos),
        }
    }

    fn local_route(&self, map: &Map, lane: LaneID, start: Vec3, end: Vec3) -> Option<PolyLine3> {
        match self {
            PathKind::Pedestrian => PedestrianPath.local_route(map, lane, start, end),
            PathKind::Vehicle => CarPath.local_route(map, lane, start, end),
            PathKind::Rail => RailPath.local_route(map, lane, start, end),
            PathKind::Tram => TramPath.local_route(map, lane, start, end),
        }
    }

    fn authorized_lane(&self, kind: LaneKind) -> bool {
        match self {
            PathKind::Pedestrian => PedestrianPath.authorized_lane(kind),
            PathKind::Vehicle => CarPath.authorized_lane(kind),
            PathKind::Rail => RailPath.authorized_lane(kind),
            PathKind::Tram => kind.is_tram(),
        }
    }
}

struct PedestrianPath;

#[derive(Default)]
pub(super) struct WalkingRoutes {
    searched: AtomicBool,
    graph: OnceLock<Option<WalkGraph>>,
    builder: Mutex<Option<WalkGraphBuilder>>,
    cache: Mutex<WalkRouteCache>,
    solved: Mutex<SolvedSearches>,
}

/// A pedestrian search carried to its end: the units `advance` charged for it
/// and the path it found. A walking search is a function of its endpoints and
/// the walking graph, so whoever asks next for the same one is handed this.
#[derive(Clone)]
struct SolvedSearch {
    units: usize,
    path: Option<Box<[Traversable]>>,
}

/// A search that takes more units than this is not worth running to its end
/// in one go, and stays incremental.
const MAX_SOLVED_UNITS: usize = 32_768;
/// What the solved searches may hold before they are dropped and found again.
const MAX_SOLVED_BYTES: usize = 8 * 1024 * 1024;

#[derive(Default)]
struct SolvedSearches {
    searches: std::collections::BTreeMap<(WalkState, LaneID), Option<SolvedSearch>>,
    bytes: usize,
}

impl SolvedSearches {
    fn entry_bytes(solved: &Option<SolvedSearch>) -> usize {
        std::mem::size_of::<((WalkState, LaneID), Option<SolvedSearch>)>()
            + solved
                .as_ref()
                .and_then(|solved| solved.path.as_deref())
                .map_or(0, std::mem::size_of_val)
    }
}

impl WalkingRoutes {
    fn path(&self, map: &Map, start: Traversable, end: LaneID) -> Option<Vec<Traversable>> {
        let key = (walk_state(start), end);
        if let Some(route) = self.cache.lock().unwrap().get(key) {
            return route;
        }

        // An isolated first request after edit/load can use the live search.
        // Later misses each advance the index by one slice.
        let graph = if self.searched.swap(true, Ordering::Relaxed) {
            self.advance_graph(map)
        } else {
            None
        };
        let route = search_walk(map, start, end, graph);
        let mut cache = self.cache.lock().unwrap();
        cache.fit(map.lanes.len());
        cache.insert(key, route.as_deref());
        route
    }

    fn advance_graph(&self, map: &Map) -> Option<&WalkGraph> {
        if let Some(graph) = self.graph.get() {
            return graph.as_ref();
        }
        let mut builder = self.builder.lock().unwrap();
        if let Some(graph) = self.graph.get() {
            return graph.as_ref();
        }
        // A driving edit can remove lanes or replace turn lists in a snapshot
        // still being scanned. Walking topology edits replace WalkingRoutes.
        if builder
            .as_ref()
            .is_some_and(|job| job.revision != map.directed_route_revision())
        {
            *builder = None;
        }
        let result = builder
            .get_or_insert_with(|| WalkGraphBuilder::new(map))
            .advance(map, WALK_INDEX_WORK_PER_MISS);
        if result == Ok(false) {
            return None;
        }
        let graph = builder
            .take()
            .filter(|_| result.is_ok())
            .map(|job| job.graph);
        self.graph.get_or_init(|| graph).as_ref()
    }

    /// What a pedestrian search from `start` to `end` ends with. `None` when it
    /// is too long to run in one go; the answer is the same whoever asks and
    /// whenever, so it only decides how the caller spends its work.
    fn solved(
        &self,
        key: (WalkState, LaneID),
        solve: impl FnOnce() -> Option<SolvedSearch>,
    ) -> Option<SolvedSearch> {
        if let Some(solved) = self.solved.lock().unwrap().searches.get(&key) {
            return solved.clone();
        }
        let solved = solve();
        let mut cache = self.solved.lock().unwrap();
        let bytes = SolvedSearches::entry_bytes(&solved);
        if cache.bytes + bytes > MAX_SOLVED_BYTES {
            *cache = SolvedSearches::default();
        }
        if cache.searches.insert(key, solved.clone()).is_none() {
            cache.bytes += bytes;
        }
        solved
    }

    fn clear_costs(&mut self) {
        *self.solved.get_mut().unwrap() = SolvedSearches::default();
        *self.cache.get_mut().unwrap() = WalkRouteCache::default();
    }
}

#[cfg(test)]
thread_local! {
    static WALK_SEARCHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static LIVE_WALK_SEARCHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static LIVE_DRIVING_SEARCHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static SOLVED_SEARCHES: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

impl Pathfinder for PedestrianPath {
    fn path(
        &self,
        map: &Map,
        _tick: Tick,
        start: Traversable,
        end: LaneID,
    ) -> Option<Vec<Traversable>> {
        let target = map.lanes.get(end)?;
        map.intersections.get(target.dst)?;
        if start.kind == TraverseKind::Lane(end) {
            return Some(vec![start]);
        }
        map.intersections
            .get(start.destination_intersection(&map.lanes)?)?;
        if target.kind != LaneKind::Walking
            || !map
                .lanes
                .get(start.destination_lane())
                .is_some_and(|lane| lane.kind == LaneKind::Walking)
        {
            return search_walk(map, start, end, None);
        }
        map.walking_routes
            .get_or_init(WalkingRoutes::default)
            .path(map, start, end)
    }

    fn nearest_lane(&self, map: &Map, pos: Vec3) -> Option<LaneID> {
        map.nearest_lane(pos, LaneKind::Walking, None)
    }

    fn local_route(&self, map: &Map, lane: LaneID, start: Vec3, end: Vec3) -> Option<PolyLine3> {
        let lane = map.lanes.get(lane)?;
        let (p_start, seg_start) = lane.points.project_segment(start);
        let (p_end, seg_end) = lane.points.project_segment(end);

        let segs = lane
            .points
            .get(seg_start.min(seg_end)..seg_start.max(seg_end))?;
        let mut v = Vec::with_capacity(3 + segs.len());
        v.push(p_start);
        v.extend_from_slice(segs);
        v.push(p_end);
        v.push(end);
        Some(PolyLine3::new(v))
    }

    fn authorized_lane(&self, kind: LaneKind) -> bool {
        matches!(kind, LaneKind::Walking)
    }
}

/// Junctions and turns processed per miss while warming the index. Each turn
/// can introduce up to two walking lanes.
// TODO-M: Measure cold slices on a generated city with 130k+ lanes.
const WALK_INDEX_WORK_PER_MISS: usize = 16 * 1024;

#[derive(Default)]
struct WalkGraph {
    indices: FastMap<WalkState, usize>,
    nodes: Vec<WalkNode>,
    edges: Vec<WalkEdges>,
}

struct WalkNode {
    traversable: Traversable,
    edges: Option<usize>,
}

/// Every state arriving at the same junction and lane shares these successors.
struct WalkEdges {
    turns: Vec<usize>,
    exit: usize,
}

struct WalkGraphBuilder {
    revision: (u64, u64),
    junction: Option<IntersectionID>,
    junction_count: usize,
    after: Option<TurnID>,
    groups: FastMap<(IntersectionID, LaneID), usize>,
    graph: WalkGraph,
}

impl WalkGraphBuilder {
    fn new(map: &Map) -> Self {
        Self {
            revision: map.directed_route_revision(),
            junction: None,
            junction_count: 0,
            after: None,
            groups: FastMap::default(),
            graph: WalkGraph::default(),
        }
    }

    /// `Ok(true)` when complete, or `Err(())` for maps requiring the live search.
    fn advance(&mut self, map: &Map, budget: usize) -> Result<bool, ()> {
        for _ in 0..budget {
            if let Some(junction) = self.junction {
                let intersection = map.intersections.get(junction).ok_or(())?;
                if let Some(turn) = intersection.next_turn(self.after) {
                    self.after = Some(turn.id);
                    self.add_turn(map, junction, turn.id)?;
                    continue;
                }
            }
            let Some(junction) = map.spatial_map.next_intersection(self.junction) else {
                // Incomplete spatial membership requires the live search.
                return (self.junction_count == map.intersections.len())
                    .then_some(true)
                    .ok_or(());
            };
            self.junction = Some(junction);
            self.junction_count += 1;
            self.after = None;
        }
        Ok(false)
    }

    fn add_turn(&mut self, map: &Map, junction: IntersectionID, turn: TurnID) -> Result<(), ()> {
        let walking = |lane| {
            map.lanes
                .get(lane)
                .is_some_and(|l| l.kind == LaneKind::Walking)
        };
        match (walking(turn.src), walking(turn.dst)) {
            (false, false) => return Ok(()),
            (true, true) => {}
            // A mixed or dangling turn can lead outside the indexed states.
            _ => return Err(()),
        }
        if turn.parent != junction {
            return Err(());
        }
        // Every route between distinct walking lanes uses a turn. Add its
        // lanes on first encounter, including both directions of each lane.
        for lane in [turn.src, turn.dst] {
            let kind = TraverseKind::Lane(lane);
            if !self.graph.indices.contains_key(&(kind, true)) {
                self.add_nodes(map, kind)?;
            }
        }
        let forward = self.add_nodes(map, TraverseKind::Turn(turn))?;
        // Match turns_from: a self-turn is emitted only in the forward direction.
        let group = self.group(map, junction, turn.src);
        self.graph.edges[group].turns.push(forward);
        if turn.bidirectional && turn.src != turn.dst {
            let group = self.group(map, junction, turn.dst);
            self.graph.edges[group].turns.push(forward + 1);
        }
        Ok(())
    }

    fn add_nodes(&mut self, map: &Map, kind: TraverseKind) -> Result<usize, ()> {
        let first = self.graph.nodes.len();
        let dirs = [TraverseDirection::Forward, TraverseDirection::Backward];
        for (i, dir) in dirs.into_iter().enumerate() {
            if self
                .graph
                .indices
                .insert(walk_state(Traversable::new(kind, dir)), first + i)
                .is_some()
            {
                return Err(());
            }
        }
        for dir in dirs {
            let traversable = Traversable::new(kind, dir);
            let edges = traversable
                .destination_intersection(&map.lanes)
                .filter(|&junction| map.intersections.contains_key(junction))
                .map(|junction| self.group(map, junction, traversable.destination_lane()));
            self.graph.nodes.push(WalkNode { traversable, edges });
        }
        Ok(first)
    }

    fn group(&mut self, map: &Map, junction: IntersectionID, lane: LaneID) -> usize {
        *self.groups.entry((junction, lane)).or_insert_with(|| {
            let dir = map.lanes[lane].dir_from(map.intersections[junction].id);
            let exit =
                self.graph.indices[&walk_state(Traversable::new(TraverseKind::Lane(lane), dir))];
            let group = self.graph.edges.len();
            self.graph.edges.push(WalkEdges {
                turns: Vec::new(),
                exit,
            });
            group
        })
    }
}

impl WalkGraph {
    #[cfg(test)]
    fn build(map: &Map) -> Option<Self> {
        let mut builder = WalkGraphBuilder::new(map);
        while !builder.advance(map, WALK_INDEX_WORK_PER_MISS).ok()? {}
        Some(builder.graph)
    }

    fn successors(&self, node: usize) -> impl Iterator<Item = usize> + '_ {
        self.nodes[node].edges.into_iter().flat_map(|group| {
            let edges = &self.edges[group];
            edges
                .turns
                .iter()
                .copied()
                .chain(std::iter::once(edges.exit))
        })
    }

    fn path(
        &self,
        map: &Map,
        start: usize,
        end: LaneID,
        end_pos: Vec3,
    ) -> Option<Vec<Traversable>> {
        let end = TraverseKind::Lane(end);
        let forward = *self.indices.get(&(end, true))?;
        let backward = *self.indices.get(&(end, false))?;
        let path = indexed_astar::astar(
            indexed_astar::Graph::Walking,
            self.nodes.len(),
            start,
            |node| {
                self.successors(node).map(|next| {
                    let length = match self.nodes[next].traversable.kind {
                        TraverseKind::Lane(lane) => map.lanes[lane].points.length(),
                        TraverseKind::Turn(_) => WALK_TURN_COST,
                    };
                    (next, length)
                })
            },
            |node| walk_heuristic(walk_position(map, self.nodes[node].traversable), end_pos),
            |node| node == forward || node == backward,
        )?;
        Some(
            path.into_iter()
                .map(|node| self.nodes[node].traversable)
                .collect(),
        )
    }
}

fn walk_position(map: &Map, t: Traversable) -> Option<Vec3> {
    Some(
        map.intersections
            .get(t.destination_intersection(&map.lanes)?)?
            .pos,
    )
}

fn walk_heuristic(pos: Option<Vec3>, end_pos: Vec3) -> f32 {
    pos.map_or(f32::INFINITY, |pos| pos.distance(end_pos) * 1.3)
}

const WALK_TURN_COST: f32 = 0.001;

fn walk_successors(map: &Map, t: Traversable) -> impl Iterator<Item = (Traversable, f32)> + '_ {
    let inter = t
        .destination_intersection(&map.lanes)
        .and_then(|x| map.intersections.get(x));
    let lane_from_id = t.destination_lane();
    let lane_from = map.lanes.get(lane_from_id);
    let lane_travers = inter.zip(lane_from).map(|(inter, lane_from)| {
        (
            Traversable::new(
                TraverseKind::Lane(lane_from_id),
                lane_from.dir_from(inter.id),
            ),
            lane_from.points.length(),
        )
    });
    inter
        .into_iter()
        .flat_map(move |inter| {
            inter.turns_from(lane_from_id).map(|(turn, dir)| {
                (
                    Traversable::new(TraverseKind::Turn(turn), dir),
                    WALK_TURN_COST,
                )
            })
        })
        .chain(lane_travers)
}

fn search_walk(
    map: &Map,
    start: Traversable,
    end: LaneID,
    graph: Option<&WalkGraph>,
) -> Option<Vec<Traversable>> {
    let lane = map.lanes.get(end)?;
    let end_pos = map.intersections.get(lane.dst)?.pos;
    #[cfg(test)]
    WALK_SEARCHES.with(|n| n.set(n.get() + 1));
    if let Some((graph, start)) = graph
        .filter(|_| lane.kind == LaneKind::Walking)
        .and_then(|graph| Some((graph, *graph.indices.get(&walk_state(start))?)))
    {
        return graph.path(map, start, end, end_pos);
    }
    #[cfg(test)]
    LIVE_WALK_SEARCHES.with(|n| n.set(n.get() + 1));
    pathfinding::directed::astar::astar(
        &start,
        |&t| walk_successors(map, t).map(|(next, cost)| (next, OrderedFloat(cost))),
        |&t| OrderedFloat(walk_heuristic(walk_position(map, t), end_pos)),
        |t| t.kind == TraverseKind::Lane(end),
    )
    .map(|(path, _)| path)
}

struct RailPath;

impl Pathfinder for RailPath {
    fn path(
        &self,
        map: &Map,
        tick: Tick,
        start: Traversable,
        end: LaneID,
    ) -> Option<Vec<Traversable>> {
        CarPath.path(map, tick, start, end)
    }

    fn nearest_lane(&self, map: &Map, pos: Vec3) -> Option<LaneID> {
        map.nearest_lane(pos, LaneKind::Rail, None)
    }

    fn local_route(&self, map: &Map, lane: LaneID, start: Vec3, end: Vec3) -> Option<PolyLine3> {
        CarPath.local_route(map, lane, start, end)
    }

    fn authorized_lane(&self, kind: LaneKind) -> bool {
        matches!(kind, LaneKind::Rail)
    }
}

struct TramPath;

pub fn tram_path(
    map: &Map,
    start: Traversable,
    end: LaneID,
    budget: &mut usize,
) -> Result<Vec<Traversable>, TramRouteError> {
    tram_path_with_graph(map, start, end, budget, &mut None)
}

pub(crate) fn tram_path_with_graph<'a>(
    map: &'a Map,
    start: Traversable,
    end: LaneID,
    budget: &mut usize,
    graph: &mut Option<&'a super::tram_routes::TramRoutes>,
) -> Result<Vec<Traversable>, TramRouteError> {
    let source = start.destination_lane();
    if ![source, end].into_iter().all(|id| map.get(id).is_some_and(|lane| lane.kind.is_tram())) {
        return Err(TramRouteError::EndpointNotTram);
    }
    if start.dir != TraverseDirection::Forward
        || matches!(start.kind, TraverseKind::Turn(id)
            if !map.get(id.parent).and_then(|joint| joint.find_turn(id))
                .is_some_and(|turn| turn.kind == crate::map::TurnKind::Tram))
    {
        return Err(TramRouteError::NoRoute);
    }
    let graph = match *graph {
        Some(graph) => graph,
        None => *graph.insert(map.tram_routes_for_work(budget)?),
    };
    let path = graph.path(map, source, end, budget)?;
    build_driving_traversals(map, start, path.into_iter()).ok_or(TramRouteError::NoRoute)
}

impl Pathfinder for TramPath {
    fn path(&self, map: &Map, _: Tick, start: Traversable, end: LaneID) -> Option<Vec<Traversable>> {
        let mut work = super::MAX_WATER_BATCH_WORK;
        tram_path(map, start, end, &mut work).ok()
    }

    fn nearest_lane(&self, map: &Map, pos: Vec3) -> Option<LaneID> {
        map.nearest_lane(pos, LaneKind::Tram, None)
    }

    fn local_route(&self, map: &Map, lane: LaneID, start: Vec3, end: Vec3) -> Option<PolyLine3> {
        map.get(lane).filter(|lane| lane.kind.is_tram())?;
        CarPath.local_route(map, lane, start, end)
    }

    fn authorized_lane(&self, kind: LaneKind) -> bool {
        kind.is_tram()
    }
}

struct CarPath;

// TRAM-AUDIT: tram routing and edit proofs need their own kind-filtered successors.
pub(super) fn lane_turn_successors(map: &Map, lane: LaneID) -> impl Iterator<Item = LaneID> + '_ {
    map.lanes
        .get(lane)
        .and_then(|l| map.intersections.get(l.dst))
        .into_iter()
        .flat_map(move |inter| inter.turns_from(lane).map(|(turn, _)| turn.dst))
}

pub(super) fn driving_lane_cost(map: &Map, lane: &Lane, seed: u32) -> f32 {
    let bias = map
        .lane_scoring_pilot()
        .and_then(|pilot| pilot.wait_real_seconds(lane.id))
        .unwrap_or_else(|| common::rand::randu(lane.dist_from_bottom.to_bits() ^ seed));
    lane.points.length() / lane.speed_limit + bias
}

pub(super) fn driving_heuristic(pos: Option<Vec3>, end_pos: Vec3) -> f32 {
    const HEURISTIC_SPEED: f32 = LanePatternBuilder::new().speed_limit;
    pos.map_or(f32::INFINITY, |position| {
        position.distance(end_pos) * 1.2 / HEURISTIC_SPEED
    })
}

pub(super) fn search_driving(
    map: &Map,
    start: LaneID,
    end: LaneID,
    seed: u32,
) -> Option<Vec<LaneID>> {
    search_driving_where(map, start, end, seed, |_, _| true)
}

// Keep rejected turns out of the shared reachability index and route caches.
// Ordinary searches use the unfiltered specialization above.
pub(crate) fn driving_detour(
    map: &Map,
    tick: Tick,
    start: Traversable,
    rejected: TurnID,
    end: LaneID,
    offset: f32,
    length: f32,
) -> Option<Vec<Traversable>> {
    use crate::transportation::junction_admission::feasible_exit;
    let src = start.destination_lane();
    let seed = hash_u64((src.data().as_ffi(), tick.0)) as u32;
    let lanes = search_driving_where(map, src, end, seed, |from, next| {
        if from == rejected.src && next == rejected.dst {
            return false;
        }
        let Some(lane) = map.get(next) else {
            return false;
        };
        let distance = if next == end {
            offset
        } else {
            lane.points.length()
        };
        feasible_exit(map, lane, distance, next == end, length)
    })?;
    build_driving_traversals(map, start, lanes.into_iter())
}

fn search_driving_where(
    map: &Map,
    start: LaneID,
    end: LaneID,
    seed: u32,
    allowed: impl Fn(LaneID, LaneID) -> bool + Copy,
) -> Option<Vec<LaneID>> {
    let end_pos = map.intersections.get(map.lanes.get(end)?.dst)?.pos;
    #[cfg(test)]
    LIVE_DRIVING_SEARCHES.with(|n| n.set(n.get() + 1));
    let root = LaneID::null();
    pathfinding::directed::astar::astar(
        &root,
        |&lane| {
            let lane = if lane == root { start } else { lane };
            lane_turn_successors(map, lane)
                .filter(move |&next| allowed(lane, next))
                .map(|next| {
                    let cost = map
                        .lanes
                        .get(next)
                        .map_or(f32::INFINITY, |lane| driving_lane_cost(map, lane, seed));
                    (next, OrderedFloat(cost))
                })
        },
        |&lane| {
            let pos = map
                .lanes
                .get(lane)
                .and_then(|lane| map.intersections.get(lane.dst))
                .map(|junction| junction.pos);
            OrderedFloat(driving_heuristic(pos, end_pos))
        },
        |&lane| lane == end,
    )
    .map(|(path, _)| path.into_iter().skip(1).collect())
}

/// The same directed successor and cost rules as ordinary routing, with an
/// owned frontier so passenger work can yield between graph expansions.
pub(crate) struct RouteSearch {
    kind: PathKind,
    start: Traversable,
    end: LaneID,
    end_pos: Vec3,
    seed: u32,
    open: std::collections::BinaryHeap<SearchCandidate>,
    visits: std::collections::BTreeMap<(TraverseKind, bool), (f32, Option<Traversable>)>,
    /// Successor enumeration of the last expansion that the allowance has not
    /// paid for yet. It is paid before the next node is expanded.
    debt: usize,
}

/// More turns than any junction has; a larger scan is charged this much.
const MAX_SEARCH_DEBT: usize = 4_096;
/// What a saved search may still owe: a replayed one owes all its units at once.
const MAX_SAVED_DEBT: usize = MAX_SOLVED_UNITS;

struct SearchCandidate {
    step: Traversable,
    cost: OrderedFloat<f32>,
    estimate: OrderedFloat<f32>,
}

impl PartialEq for SearchCandidate {
    fn eq(&self, other: &Self) -> bool {
        (self.estimate, self.cost) == (other.estimate, other.cost)
    }
}

impl Eq for SearchCandidate {}

impl PartialOrd for SearchCandidate {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for SearchCandidate {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        other
            .estimate
            .cmp(&self.estimate)
            .then_with(|| self.cost.cmp(&other.cost))
    }
}

impl RouteSearch {
    pub(crate) fn start_lane(&self) -> LaneID {
        self.start.destination_lane()
    }

    pub(crate) fn end_lane(&self) -> LaneID {
        self.end
    }

    pub(crate) fn new(
        map: &Map,
        tick: Tick,
        kind: PathKind,
        start: Traversable,
        end: LaneID,
    ) -> Option<Self> {
        let end_pos = map.intersections.get(map.lanes.get(end)?.dst)?.pos;
        let root = if kind == PathKind::Pedestrian {
            start
        } else {
            Traversable::new(
                TraverseKind::Lane(LaneID::null()),
                TraverseDirection::Forward,
            )
        };
        let key = walk_state(root);
        Some(Self {
            kind,
            start,
            end,
            end_pos,
            seed: hash_u64((start.destination_lane().data().as_ffi(), tick.0)) as u32,
            open: std::collections::BinaryHeap::from([SearchCandidate {
                step: root,
                cost: OrderedFloat(0.0),
                estimate: OrderedFloat(0.0),
            }]),
            visits: std::collections::BTreeMap::from([(key, (0.0, None))]),
            debt: 0,
        })
    }

    /// A search for the caller to advance with metered work. A walking search
    /// somebody has already carried to its end is not expanded again: it is
    /// begun as the frontier that owes the same units and then finishes with
    /// the same path, one unit at a time exactly like the expansion would.
    /// What is saved is such an ordinary frontier, so it does not matter
    /// whether the walk was known when the game was saved.
    pub(crate) fn start(
        map: &Map,
        tick: Tick,
        kind: PathKind,
        start: Traversable,
        end: LaneID,
    ) -> Option<Self> {
        let search = Self::new(map, tick, kind, start, end)?;
        if kind != PathKind::Pedestrian {
            return Some(search);
        }
        let routes = map.walking_routes.get_or_init(WalkingRoutes::default);
        let solved = routes.solved((walk_state(start), end), || {
            #[cfg(test)]
            SOLVED_SEARCHES.with(|solved| solved.set(solved.get() + 1));
            let mut run = Self::new(map, tick, kind, start, end)?;
            let mut work = MAX_SOLVED_UNITS;
            match run.advance(map, &mut work) {
                std::task::Poll::Ready(path) => Some(SolvedSearch {
                    units: MAX_SOLVED_UNITS - work,
                    path: path.map(Vec::into_boxed_slice),
                }),
                std::task::Poll::Pending => None,
            }
        });
        Some(match solved {
            Some(solved) => search.replaying(&solved),
            None => search,
        })
    }

    /// The frontier that is one pop away from the goal once `solved.units - 1`
    /// units are paid, or one away from an empty frontier when there is no path.
    fn replaying(mut self, solved: &SolvedSearch) -> Self {
        match solved.path.as_deref().and_then(|path| path.last().map(|&goal| (path, goal))) {
            Some((path, goal)) => {
                let mut parent = None;
                for (index, &step) in path.iter().enumerate() {
                    self.visits.insert(walk_state(step), (index as f32, parent));
                    parent = Some(step);
                }
                let cost = OrderedFloat((path.len() - 1) as f32);
                self.open = std::collections::BinaryHeap::from([SearchCandidate {
                    step: goal,
                    cost,
                    estimate: cost,
                }]);
                self.debt = solved.units - 1;
            }
            None => {
                self.open.clear();
                self.debt = solved.units;
            }
        }
        self
    }

    /// Spends all of `remaining` on what the search owes, if that is not paid
    /// off by it. This is all that advancing the search would do.
    pub(crate) fn pay_debt(&mut self, remaining: &mut usize) -> bool {
        if self.debt <= *remaining {
            return false;
        }
        self.debt -= *remaining;
        *remaining = 0;
        true
    }

    pub(crate) fn advance(
        &mut self,
        map: &Map,
        remaining: &mut usize,
    ) -> std::task::Poll<Option<Vec<Traversable>>> {
        use std::task::Poll;

        loop {
            let paid = self.debt.min(*remaining);
            self.debt -= paid;
            *remaining -= paid;
            // The last expansion's successors are paid for before the search can
            // end, however the frontier emptied.
            if self.debt != 0 {
                return Poll::Pending;
            }
            if self.open.is_empty() {
                return Poll::Ready(None);
            }
            if *remaining == 0 {
                return Poll::Pending;
            }
            *remaining -= 1;
            let SearchCandidate { step, cost, .. } = self.open.pop().unwrap();
            if step.kind == TraverseKind::Lane(self.end) {
                return Poll::Ready(self.finish(map, step));
            }
            if cost.0 > self.visits[&walk_state(step)].0 {
                continue;
            }
            let mut taken = 0;
            let scanned = if self.kind == PathKind::Pedestrian {
                for (next, length) in walk_successors(map, step) {
                    taken += 1;
                    let estimate = walk_heuristic(walk_position(map, next), self.end_pos);
                    self.visit(step, next, cost.0 + length, estimate);
                }
                step.destination_intersection(&map.lanes)
                    .and_then(|junction| map.intersections.get(junction))
                    .map_or(0, |junction| junction.turns().len())
            } else {
                let lane = step.destination_lane();
                let lane = if lane.is_null() {
                    self.start.destination_lane()
                } else {
                    lane
                };
                for next in lane_turn_successors(map, lane).filter_map(|id| map.lanes.get(id)) {
                    taken += 1;
                    let next_step =
                        Traversable::new(TraverseKind::Lane(next.id), TraverseDirection::Forward);
                    let pos = map.intersections.get(next.dst).map(|junction| junction.pos);
                    let estimate = driving_heuristic(pos, self.end_pos);
                    self.visit(
                        step,
                        next_step,
                        cost.0 + driving_lane_cost(map, next, self.seed),
                        estimate,
                    );
                }
                map.lanes
                    .get(lane)
                    .and_then(|lane| map.intersections.get(lane.dst))
                    .map_or(0, |junction| junction.turns().len())
            };
            // Finding the successors read the junction's whole turn list, not only
            // the turns taken. Both are owed before the next node is expanded.
            self.debt = scanned.max(taken).min(MAX_SEARCH_DEBT);
        }
    }

    fn visit(&mut self, step: Traversable, next: Traversable, cost: f32, estimate: f32) {
        let key = walk_state(next);
        if self
            .visits
            .get(&key)
            .is_some_and(|&(previous, _)| previous <= cost)
        {
            return;
        }
        self.visits.insert(key, (cost, Some(step)));
        self.open.push(SearchCandidate {
            step: next,
            cost: OrderedFloat(cost),
            estimate: OrderedFloat(cost + estimate),
        });
    }

    fn finish(&self, map: &Map, mut step: Traversable) -> Option<Vec<Traversable>> {
        let mut path = vec![step];
        while let Some(parent) = self.visits[&walk_state(step)].1 {
            step = parent;
            path.push(step);
        }
        path.reverse();
        if self.kind == PathKind::Pedestrian {
            return Some(path);
        }
        build_driving_traversals(
            map,
            self.start,
            path.into_iter().skip(1).map(|step| step.destination_lane()),
        )
    }
}

#[cfg(test)]
impl RouteSearch {
    pub(crate) fn visited(&self) -> usize {
        self.visits.len()
    }

    pub(crate) fn pending_debt(&self) -> usize {
        self.debt
    }

    /// Hangs a visited step off one that is no ancestor of it and cannot expand
    /// to it, which decoding alone cannot tell apart from a real frontier.
    pub(crate) fn reparent_illegally(&mut self, map: &Map) -> bool {
        let step = |(kind, forward): WalkState| {
            let dir = if forward { TraverseDirection::Forward } else { TraverseDirection::Backward };
            Traversable::new(kind, dir)
        };
        let keys: Vec<_> = self.visits.keys().copied().collect();
        for &child in &keys {
            let Some(parent) = self.visits[&child].1 else {
                continue;
            };
            for &other in &keys {
                if other == child
                    || other == walk_state(parent)
                    || self.expands_to(map, step(other), child)
                {
                    continue;
                }
                let mut at = other;
                let mut below_child = false;
                while let Some(up) = self.visits[&at].1.map(walk_state) {
                    if up == child {
                        below_child = true;
                        break;
                    }
                    at = up;
                }
                if !below_child {
                    self.visits.get_mut(&child).unwrap().1 = Some(step(other));
                    return true;
                }
            }
        }
        false
    }
}

const MAX_SAVED_SEARCH_NODES: usize = 1 << 21;

/// The heap keeps its in-memory order so equal-priority candidates pop the
/// same way after a reload.
#[derive(Clone, Serialize, Deserialize)]
struct SavedRouteSearch {
    kind: PathKind,
    start: Traversable,
    end: LaneID,
    end_pos: Vec3,
    seed: u32,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_SAVED_SEARCH_NODES>"
    )]
    open: Vec<(Traversable, f32, f32)>,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, MAX_SAVED_SEARCH_NODES>"
    )]
    visits: Vec<(WalkState, (f32, Option<Traversable>))>,
    debt: usize,
}

impl Serialize for RouteSearch {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        SavedRouteSearch {
            kind: self.kind,
            start: self.start,
            end: self.end,
            end_pos: self.end_pos,
            seed: self.seed,
            open: self
                .open
                .as_slice()
                .iter()
                .map(|candidate| (candidate.step, candidate.cost.0, candidate.estimate.0))
                .collect(),
            visits: self.visits.iter().map(|(&key, &visit)| (key, visit)).collect(),
            debt: self.debt,
        }
        .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for RouteSearch {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        use serde::de::Error;

        let saved = SavedRouteSearch::deserialize(deserializer)?;
        let visits: std::collections::BTreeMap<_, _> = saved.visits.into_iter().collect();
        let costs_are_sound = visits.values().all(|(cost, _)| cost.is_finite() && *cost >= 0.0)
            && saved
                .open
                .iter()
                .all(|(_, cost, estimate)| cost.is_finite() && estimate.is_finite());
        // Advancing and finishing index `visits` by the keys below, and `finish`
        // follows parents until it reaches a root.
        let linked = saved
            .open
            .iter()
            .all(|(step, ..)| visits.contains_key(&walk_state(*step)))
            && visits.values().all(|(_, parent)| {
                parent.is_none_or(|parent| visits.contains_key(&walk_state(parent)))
            });
        if !costs_are_sound || !linked || has_parent_cycle(&visits) || saved.debt > MAX_SAVED_DEBT {
            return Err(D::Error::custom("saved route search is inconsistent"));
        }
        Ok(Self {
            kind: saved.kind,
            start: saved.start,
            end: saved.end,
            end_pos: saved.end_pos,
            seed: saved.seed,
            open: saved
                .open
                .into_iter()
                .map(|(step, cost, estimate)| SearchCandidate {
                    step,
                    cost: OrderedFloat(cost),
                    estimate: OrderedFloat(estimate),
                })
                .collect::<Vec<_>>()
                .into(),
            visits,
            debt: saved.debt,
        })
    }
}

fn has_parent_cycle(visits: &std::collections::BTreeMap<WalkState, (f32, Option<Traversable>)>) -> bool {
    let mut rooted = std::collections::BTreeSet::new();
    for &first in visits.keys() {
        let mut chain = std::collections::BTreeSet::new();
        let mut key = first;
        while !rooted.contains(&key) {
            if !chain.insert(key) {
                return true;
            }
            match visits.get(&key).and_then(|(_, parent)| *parent) {
                Some(parent) => key = walk_state(parent),
                None => break,
            }
        }
        rooted.extend(chain);
    }
    false
}

impl RouteSearch {
    /// Whether this frontier was built on `map`, so that expanding it only
    /// reads lanes that still exist.
    pub(crate) fn belongs_to(&self, map: &Map) -> bool {
        let junction = map
            .lanes
            .get(self.end)
            .and_then(|lane| map.intersections.get(lane.dst))
            .map(|junction| junction.pos);
        junction == Some(self.end_pos)
            && map.lanes.get(self.start.destination_lane()).is_some()
            && self.frontier_fits(map)
    }

    /// The step the search began from: a pedestrian's own, or the null lane
    /// every driving expansion starts from.
    fn root(&self) -> Traversable {
        if self.kind == PathKind::Pedestrian {
            self.start
        } else {
            Traversable::new(
                TraverseKind::Lane(LaneID::null()),
                TraverseDirection::Forward,
            )
        }
    }

    /// Whether expanding `parent` visits `child` on `map`, as `advance` does.
    fn expands_to(&self, map: &Map, parent: Traversable, child: WalkState) -> bool {
        if self.kind == PathKind::Pedestrian {
            return walk_successors(map, parent).any(|(next, _)| walk_state(next) == child);
        }
        let lane = parent.destination_lane();
        let lane = if lane.is_null() {
            self.start.destination_lane()
        } else {
            lane
        };
        matches!(child, (TraverseKind::Lane(next), true)
            if map.lanes.get(next).is_some() && lane_turn_successors(map, lane).any(|id| id == next))
    }

    /// Every visited step hangs off a root through steps `advance` could have
    /// taken on `map`, so that finishing the route never invents a turn.
    fn frontier_fits(&self, map: &Map) -> bool {
        let root = walk_state(self.root());
        self.visits.contains_key(&root)
            && self.visits.iter().all(|(&key, &(_, parent))| match parent {
                None => key == root,
                Some(parent) => self.expands_to(map, parent, key),
            })
    }

    pub(crate) fn kind(&self) -> PathKind {
        self.kind
    }
}

pub(crate) fn live_pedestrian_step(map: &Map, from: Traversable, to: Traversable) -> bool {
    map.get(to.destination_lane())
        .is_some_and(|lane| lane.kind == LaneKind::Walking)
        && to
            .raw_points(map)
            .is_some_and(|points| points.iter().all(|p| p.is_finite()))
        && walk_successors(map, from).any(|(step, _)| step == to)
}

fn build_driving_traversals(
    map: &Map,
    start: Traversable,
    lanes: impl ExactSizeIterator<Item = LaneID>,
) -> Option<Vec<Traversable>> {
    let mut path = Vec::with_capacity(lanes.len() * 2 + 1);
    path.push(start);
    let mut last_id = start.destination_lane();
    for lane in lanes {
        let inter_end = map.intersections.get(map.lanes.get(lane)?.src)?;
        let id = TurnID::new(inter_end.id, last_id, lane, false);
        path.push(Traversable::new(
            TraverseKind::Turn(id),
            TraverseDirection::Forward,
        ));
        path.push(Traversable::new(
            TraverseKind::Lane(lane),
            TraverseDirection::Forward,
        ));
        last_id = lane;
    }
    Some(path)
}

impl Pathfinder for CarPath {
    fn path(
        &self,
        map: &Map,
        tick: Tick,
        start: Traversable,
        end: LaneID,
    ) -> Option<Vec<Traversable>> {
        let inters = &map.intersections;
        let lanes = &map.lanes;

        let start_lane = start.destination_lane();

        inters.get(lanes.get(end)?.dst)?;
        // Avoid building the reachability index when a cold query has no successors.
        if map.driving_reachability.get().is_none()
            && lane_turn_successors(map, start_lane).next().is_none()
        {
            return None;
        }
        let reachability = map.driving_reachability();
        let can_drive = reachability.can_reach(start_lane, end);
        #[cfg(not(debug_assertions))]
        if !can_drive {
            return None;
        }

        let base_random = hash_u64((start_lane.data().as_ffi(), tick.0)) as u32;
        let route = reachability.path(map, start_lane, end, base_random);
        #[cfg(debug_assertions)]
        if !can_drive {
            assert!(
                route.is_none(),
                "reachability rejected a route from {start_lane:?} to {end:?}",
            );
        }
        build_driving_traversals(map, start, route?.into_iter())
    }

    fn nearest_lane(&self, map: &Map, pos: Vec3) -> Option<LaneID> {
        map.nearest_lane(pos, LaneKind::Driving, None)
    }

    fn local_route(&self, map: &Map, lane: LaneID, start: Vec3, end: Vec3) -> Option<PolyLine3> {
        let lane = &map.lanes.get(lane)?;
        let (p_start, seg_start) = lane.points.project_segment(start);
        let (p_end, seg_end) = lane.points.project_segment(end);

        if seg_end < seg_start
            || (seg_end == seg_start
                && lane.points.get(seg_end)?.distance2(p_start)
                    < lane.points.get(seg_end)?.distance2(p_end))
        {
            return None;
        }

        let segs = &lane.points.get(seg_start..seg_end)?;
        let mut v = Vec::with_capacity(3 + segs.len());
        v.push(p_start);
        v.extend_from_slice(segs);
        v.push(p_end);
        Some(PolyLine3::new(v))
    }

    fn authorized_lane(&self, kind: LaneKind) -> bool {
        // TRAM-AUDIT: ordinary car routes exclude reserved tram tracks.
        matches!(kind, LaneKind::Driving | LaneKind::Bus)
    }
}

impl Map {
    #[allow(dead_code, reason = "wired by the map edit handoff")]
    pub(super) fn lane_costs_changed(&mut self) {
        if let Some(routes) = self.walking_routes.get_mut() {
            routes.clear_costs();
        }
    }

    pub(crate) fn prime_driving_reachability(&self) -> Option<Duration> {
        if self.driving_reachability.get().is_some() {
            return None;
        }
        let start = Instant::now();
        self.driving_reachability
            .get_or_init(|| super::reachability::DrivingReachability::build(self));
        Some(start.elapsed())
    }

    fn driving_reachability(&self) -> &super::reachability::DrivingReachability {
        self.driving_reachability
            .get_or_init(|| super::reachability::DrivingReachability::build(self))
    }

    pub(crate) fn can_drive_between(&self, start: LaneID, end: LaneID) -> bool {
        self.driving_reachability().can_reach(start, end)
    }

    /// Labels the driving component of a lane. Lanes with the same label reach
    /// each other both ways. Labels last until the lane topology changes.
    pub(crate) fn driving_component(&self, lane: LaneID) -> Option<usize> {
        self.driving_reachability().cyclic_component(lane)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{
        procgen, LanePatternBuilder, MapProject, ProjectKind, RoadID, RoadSegmentKind, Turn,
        TurnKind,
    };
    use common::saveload::{Bincode, Encoder};
    use geom::vec3;
    use std::collections::{BTreeSet, VecDeque};

    fn reachable_lanes(map: &Map, start: LaneID) -> BTreeSet<LaneID> {
        let mut reached = BTreeSet::new();
        let mut pending = VecDeque::from([start]);
        while let Some(lane) = pending.pop_front() {
            if let Some(intersection) = map
                .lanes
                .get(lane)
                .and_then(|l| map.intersections.get(l.dst))
            {
                for (turn, _) in intersection.turns_from(lane) {
                    if reached.insert(turn.dst) {
                        pending.push_back(turn.dst);
                    }
                }
            }
        }
        reached
    }

    fn check_random_pairs(map: &Map, kind: LaneKind) {
        let lanes: Vec<_> = map
            .lanes()
            .values()
            .filter(|lane| lane.kind == kind)
            .map(|lane| lane.id)
            .collect();
        let path_kind = if kind == LaneKind::Rail {
            PathKind::Rail
        } else {
            PathKind::Vehicle
        };
        let mut rng = common::rand::gen(42);
        let mut sample = || lanes[(rng.next_f32() * lanes.len() as f32) as usize];
        for _ in 0..32 {
            let start = sample();
            let reachable = reachable_lanes(map, start);
            for end in std::iter::once(start).chain((0..32).map(|_| sample())) {
                let expected = reachable.contains(&end);
                let may_reach = map.can_drive_between(start, end);
                assert!(
                    may_reach || !expected,
                    "{kind:?}: precheck rejected {start:?} -> {end:?}",
                );
                if kind != LaneKind::Driving || may_reach != expected {
                    assert_eq!(
                        path_kind
                            .path(map, Tick(0), forward_lane(start), end)
                            .is_some(),
                        expected,
                        "{kind:?}: {start:?} -> {end:?}",
                    );
                }
            }
        }
    }

    fn forward_lane(lane: LaneID) -> Traversable {
        Traversable::new(TraverseKind::Lane(lane), TraverseDirection::Forward)
    }

    #[test]
    fn route_perf_reuses_walk_searches_and_invalidates_on_edit() {
        let mut map = Map::empty();
        let a = map.add_intersection(geom::vec3(0.0, 0.0, 0.3));
        let b = map.add_intersection(geom::vec3(100.0, 0.0, 0.3));
        let c = map.add_intersection(geom::vec3(200.0, 0.0, 0.3));
        let d = map.add_intersection(geom::vec3(300.0, 0.0, 0.3));
        let pattern = LanePatternBuilder::new().build();
        let mut connect = |a, b| {
            map.connect(a, b, &pattern, RoadSegmentKind::Straight)
                .unwrap()
        };
        let (ab, bc, cd) = (connect(a, b), connect(b, c), connect(c, d));
        for intersection in [a, b, c, d] {
            map.update_intersection(intersection, |_| {});
        }
        let sidewalk = |road| {
            map.roads[road]
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Walking)
                .unwrap()
                .0
        };
        let (start, end) = (forward_lane(sidewalk(ab)), sidewalk(cd));
        let before = Bincode::encode(&map).unwrap();
        WALK_SEARCHES.with(|n| n.set(0));
        let route = PathKind::Pedestrian
            .path(&map, Tick(0), start, end)
            .unwrap();
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(500), start, end),
            Some(route)
        );
        assert_eq!(WALK_SEARCHES.with(|n| n.get()), 1);
        assert_eq!(before, Bincode::encode(&map).unwrap());

        map.remove_road(bc).unwrap();
        assert_eq!(PathKind::Pedestrian.path(&map, Tick(501), start, end), None);
        let searches = WALK_SEARCHES.with(|n| n.get());
        assert_eq!(PathKind::Pedestrian.path(&map, Tick(502), start, end), None);
        assert_eq!(WALK_SEARCHES.with(|n| n.get()), searches);

        map.connect(b, c, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        for id in [b, c] {
            map.update_intersection(id, |_| {});
        }
        let expected = search_walk(&map, start, end, None);
        assert!(expected.is_some(), "reconnected route must exist");
        let loaded = Bincode::decode::<Map>(&Bincode::encode(&map).unwrap()).unwrap();
        for map in [&map, &loaded] {
            assert_eq!(
                PathKind::Pedestrian.path(map, Tick(503), start, end),
                expected
            );
            assert_eq!(
                PathKind::Pedestrian.path(map, Tick(504), start, end),
                expected
            );
        }
    }

    #[test]
    fn route_perf_indexed_routes_match_the_reference_search() {
        let mut map = Map::empty();
        procgen::load_parismap(&mut map).unwrap();
        let walking = WalkGraph::build(&map).unwrap();
        let driving = map.driving_reachability();
        let mut rng = common::rand::gen(42);

        for kind in [LaneKind::Walking, LaneKind::Driving] {
            let lanes: Vec<_> = map
                .lanes
                .values()
                .filter(|lane| lane.kind == kind)
                .map(|lane| lane.id)
                .collect();
            let mut sample = || lanes[(rng.next_f32() * lanes.len() as f32) as usize];
            for tick in 0..256 {
                let start = sample();
                let end = if tick % 8 == 0 { start } else { sample() };
                if kind == LaneKind::Walking {
                    for dir in [TraverseDirection::Forward, TraverseDirection::Backward] {
                        let start = Traversable::new(TraverseKind::Lane(start), dir);
                        assert_eq!(
                            search_walk(&map, start, end, Some(&walking)),
                            search_walk(&map, start, end, None)
                        );
                    }
                } else {
                    let seed = hash_u64((start.data().as_ffi(), tick as u64)) as u32;
                    assert_eq!(
                        driving.path(&map, start, end, seed),
                        search_driving(&map, start, end, seed),
                        "{start:?} -> {end:?}, tick {tick}"
                    );
                }
            }
        }

        let walks = map
            .lanes
            .iter()
            .filter(|(_, l)| l.kind == LaneKind::Walking)
            .map(|(id, _)| id)
            .collect::<Vec<_>>();
        let turns = map
            .intersections
            .values()
            .flat_map(|i| i.turns())
            .filter(|turn| map.lanes[turn.id.src].kind == LaneKind::Walking)
            .take(128);
        for (i, turn) in turns.enumerate() {
            let end = walks[i * 13 % walks.len()];
            for dir in [TraverseDirection::Forward, TraverseDirection::Backward] {
                let start = Traversable::new(TraverseKind::Turn(turn.id), dir);
                assert_eq!(
                    search_walk(&map, start, end, Some(&walking)),
                    search_walk(&map, start, end, None),
                    "ordered traversal from {start:?} to {end:?}",
                );
            }
        }
    }

    // Construct exact ties without relying on turn generation or road geometry.
    // The map codec permits orphan lanes and turns pointing to a removed lane.
    fn tied_driving_map(stale_turn: bool, kind: LaneKind) -> (Map, LaneID, LaneID) {
        let mut map = Map::empty();
        let junction = map.add_intersection(Vec3::ZERO);
        let mut insert = || {
            map.lanes.insert_with_key(|id| crate::map::Lane {
                id,
                parent: RoadID::null(),
                src: junction,
                dst: junction,
                kind,
                control: crate::map::TrafficControl::Always,
                speed_limit: 10.0,
                points: PolyLine3::new(vec![Vec3::ZERO, Vec3::X * 100.0]),
                dist_from_bottom: 0.0,
            })
        };
        let [start, dead_end, first, second, removed, end] = std::array::from_fn(|_| insert());
        let mut connections = vec![
            (start, dead_end),
            (start, first),
            (start, second),
            (first, end),
            (second, end),
        ];
        if stale_turn {
            connections.push((start, removed));
        }
        map.lanes.remove(removed);
        let turns: BTreeSet<_> = connections
            .into_iter()
            .map(|(from, to)| Turn::new(TurnID::new(junction, from, to, false), TurnKind::Driving))
            .collect();
        set_fixture_turns(&mut map, junction, turns);
        (map, start, end)
    }

    fn set_fixture_turns(map: &mut Map, junction: IntersectionID, turns: BTreeSet<Turn>) {
        let intersection = &map.intersections[junction];
        let wire = Bincode::encode(&(
            intersection.id,
            intersection.pos,
            intersection.radius,
            turns,
            &intersection.roads,
            intersection.turn_policy,
            intersection.light_policy,
        ))
        .unwrap();
        map.intersections[junction] = Bincode::decode(&wire).unwrap();
    }

    fn assert_driving_route(
        map: &Map,
        kind: PathKind,
        tick: Tick,
        start: Traversable,
        end: LaneID,
    ) {
        let origin = start.destination_lane();
        let seed = hash_u64((origin.data().as_ffi(), tick.0)) as u32;
        let expected = search_driving(map, origin, end, seed).map(|lanes| {
            let mut steps = vec![start];
            let mut previous = origin;
            for lane in lanes {
                let turn = TurnID::new(map.lanes[lane].src, previous, lane, false);
                steps.push(Traversable::new(
                    TraverseKind::Turn(turn),
                    TraverseDirection::Forward,
                ));
                steps.push(forward_lane(lane));
                previous = lane;
            }
            steps
        });
        assert_eq!(kind.path(map, tick, start, end), expected);
    }

    #[test]
    fn route_perf_loaded_dangling_turn_preserves_tied_route() {
        let (map, start, end) = tied_driving_map(true, LaneKind::Driving);
        let bytes = Bincode::encode(&map).unwrap();
        let loaded: Map = Bincode::decode(&bytes).unwrap();
        assert_eq!(Bincode::encode(&loaded).unwrap(), bytes);
        assert_driving_route(
            &loaded,
            PathKind::Vehicle,
            Tick(0),
            forward_lane(start),
            end,
        );
    }

    #[test]
    fn route_perf_same_lane_ids_use_current_costs() {
        for (kind, path_kind) in [
            (LaneKind::Bus, PathKind::Vehicle),
            (LaneKind::Rail, PathKind::Rail),
        ] {
            let (mut map, start, end) = tied_driving_map(false, kind);
            let start = Traversable::new(TraverseKind::Lane(start), TraverseDirection::Backward);
            let tick = Tick(42);
            let original = path_kind.path(&map, tick, start, end).unwrap();
            assert_driving_route(&map, path_kind, tick, start, end);
            let TraverseKind::Lane(winner) = original[2].kind else {
                panic!("expected the first branch lane");
            };
            map.lanes[winner].speed_limit *= 0.01;
            assert_driving_route(&map, path_kind, tick, start, end);
            assert_ne!(path_kind.path(&map, tick, start, end), Some(original));

            map.lanes[winner].speed_limit *= 100.0;
            map.lanes[winner].points = PolyLine3::new(vec![Vec3::ZERO, Vec3::Z * 2000.0]);
            assert_driving_route(&map, path_kind, tick, start, end);
        }
    }

    #[test]
    fn route_perf_walk_cost_edit_keeps_adjacency_and_refreshes_weights() {
        let (mut map, start, end) = tied_driving_map(false, LaneKind::Walking);
        let start = forward_lane(start);
        let reverse_start = Traversable::new(start.kind, TraverseDirection::Backward);
        let junction = start.destination_intersection(&map.lanes).unwrap();

        let expected = search_walk(&map, start, end, None);
        assert!(expected.is_some());
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(0), start, end),
            expected
        );
        assert!(map.walking_routes.get().unwrap().graph.get().is_none());
        PathKind::Pedestrian
            .path(&map, Tick(1), reverse_start, end)
            .unwrap();
        let graph = || {
            map.walking_routes
                .get()
                .unwrap()
                .graph
                .get()
                .unwrap()
                .as_ref()
                .unwrap()
        };
        let edges = graph().edges.as_ptr();

        map.intersections[junction].pos.z += 8.0;
        map.lanes[end].points = PolyLine3::new(vec![Vec3::ZERO, Vec3::Z * 1000.0]);
        map.lane_costs_changed();
        let routes = map.walking_routes.get().unwrap();
        let graph = routes.graph.get().unwrap().as_ref().unwrap();
        assert_eq!(graph.edges.as_ptr(), edges);
        assert!(routes
            .cache
            .lock()
            .unwrap()
            .get((walk_state(start), end))
            .is_none());
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(2), start, end),
            search_walk(&map, start, end, None),
        );
    }

    #[test]
    fn route_perf_invalid_walk_skips_cold_graph_and_cache() {
        let (map, start, _) = tied_driving_map(false, LaneKind::Walking);
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(0), forward_lane(start), LaneID::null()),
            None
        );
        assert!(map.walking_routes.get().is_none());
    }

    #[test]
    fn scale_s5c_cold_walk_skips_lanes_without_turns() {
        let (mut map, start, end) = tied_driving_map(false, LaneKind::Walking);
        let lane = map.lanes[start].clone();
        for _ in 0..2 * WALK_INDEX_WORK_PER_MISS {
            map.lanes.insert_with_key(|id| Lane { id, ..lane.clone() });
        }

        let start = forward_lane(start);
        let backward = Traversable::new(start.kind, TraverseDirection::Backward);
        let expected = search_walk(&map, backward, end, None).unwrap();
        PathKind::Pedestrian.path(&map, Tick(0), start, end).unwrap();
        LIVE_WALK_SEARCHES.with(|n| n.set(0));
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(0), backward, end),
            Some(expected)
        );
        assert_eq!(
            LIVE_WALK_SEARCHES.with(|n| n.get()),
            0,
            "lanes without turns delayed the index for a small connected component"
        );
    }

    #[test]
    fn scale_s5_walk_index_is_not_capped_by_lane_count() {
        // A separate synthetic hub takes the map past the old directional
        // node limit. Requests in the small component stay cheap while warming.
        let (mut map, start, end) = tied_driving_map(false, LaneKind::Walking);
        let template = map.lanes[start].clone();
        let hub = map.add_intersection(Vec3::Y * 100.0);
        let arms: Vec<_> = (0..448)
            .map(|_| {
                map.lanes.insert_with_key(|id| Lane {
                    id,
                    src: hub,
                    dst: hub,
                    ..template.clone()
                })
            })
            .collect();
        let turns = arms
            .iter()
            .enumerate()
            .flat_map(|(i, &from)| {
                arms[i + 1..].iter().map(move |&to| {
                    Turn::new(TurnID::new(hub, from, to, true), TurnKind::WalkingCorner)
                })
            })
            .collect();
        set_fixture_turns(&mut map, hub, turns);

        let mut warm = Vec::new();
        while map.lanes.len() <= 192 * 1024 {
            let lane = map.lanes.insert_with_key(|id| Lane {
                id,
                ..template.clone()
            });
            if warm.len() < 32 {
                warm.push(lane);
            }
        }
        let start = forward_lane(start);
        let expected = search_walk(&map, start, end, None).unwrap();
        for &lane in &warm[..2] {
            assert!(PathKind::Pedestrian
                .path(&map, Tick(0), forward_lane(lane), end)
                .is_none());
        }
        let routes = map.walking_routes.get().unwrap();
        assert!(
            routes.graph.get().is_none(),
            "a cold miss built the entire index"
        );
        for &lane in warm
            .iter()
            .skip(2)
            .take_while(|_| routes.graph.get().is_none())
        {
            assert!(PathKind::Pedestrian
                .path(&map, Tick(0), forward_lane(lane), end)
                .is_none());
        }
        let graph = routes.graph.get().unwrap().as_ref().unwrap();
        assert!(graph.nodes.len() > 192 * 1024);
        LIVE_WALK_SEARCHES.with(|n| n.set(0));
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(0), start, end),
            Some(expected)
        );
        assert_eq!(LIVE_WALK_SEARCHES.with(|n| n.get()), 0);
    }

    #[test]
    fn scale_s5b_walk_dense_turns_share_ordered_successors() {
        let mut map = Map::empty();
        let junction = map.add_intersection(Vec3::ZERO);
        let pattern = crate::map::SmallRoadPreset::WalkingPath.lane_pattern();
        let lanes: Vec<_> = (0..104)
            .map(|arm| {
                let angle = arm as f32 * std::f32::consts::TAU / 104.0;
                let outer =
                    map.add_intersection(vec3(800.0 * angle.cos(), 800.0 * angle.sin(), 0.0));
                let road = map
                    .connect(outer, junction, &pattern, RoadSegmentKind::Straight)
                    .unwrap();
                map.roads[road].lanes_iter().next().unwrap().0
            })
            .collect();
        map.update_intersection(junction, |_| {});
        let turn_count = map.intersections[junction].turns().len();
        assert_eq!(turn_count, lanes.len() * (lanes.len() - 1) / 2);
        let start = forward_lane(lanes[0]);
        let end = lanes[1];
        let expected = search_walk(&map, start, end, None).unwrap();
        // Force the resumable cursor to stop inside the hub's turn set.
        let mut builder = WalkGraphBuilder::new(&map);
        assert_eq!(builder.advance(&map, 997), Ok(false));
        assert!(builder.after.is_some());
        while !builder.advance(&map, 997).unwrap() {}
        let graph = builder.graph;
        // The former per-state adjacency would duplicate more than 512k edges
        // and make more than 4M turn checks at this junction.
        assert_eq!(
            graph
                .edges
                .iter()
                .map(|group| group.turns.len())
                .sum::<usize>(),
            2 * turn_count
        );
        let start_index = graph.indices[&walk_state(start)];
        assert!(graph
            .successors(start_index)
            .map(|next| graph.nodes[next].traversable)
            .eq(walk_successors(&map, start).map(|(next, _)| next)));
        PathKind::Pedestrian
            .path(&map, Tick(0), forward_lane(lanes[2]), end)
            .unwrap();
        LIVE_WALK_SEARCHES.with(|n| n.set(0));
        assert_eq!(
            PathKind::Pedestrian.path(&map, Tick(0), start, end),
            Some(expected)
        );
        assert_eq!(LIVE_WALK_SEARCHES.with(|n| n.get()), 0);
    }

    #[test]
    fn scale_s5b_driving_routes_above_the_old_lane_and_turn_limits() {
        let (mut map, start, end) = tied_driving_map(false, LaneKind::Driving);
        let template = map.lanes[start].clone();
        // Small junctions keep adjacency enumeration cheap even at this edge count.
        let junctions = 128 * 1024 / 5 + 1;
        for _ in 0..junctions {
            let junction = map.add_intersection(Vec3::ZERO);
            let lanes: [LaneID; 5] = std::array::from_fn(|_| {
                map.lanes.insert_with_key(|id| Lane {
                    id,
                    src: junction,
                    dst: junction,
                    ..template.clone()
                })
            });
            let turns = lanes
                .into_iter()
                .flat_map(|from| {
                    lanes
                        .into_iter()
                        .filter(move |&to| to != from)
                        .map(move |to| {
                            Turn::new(TurnID::new(junction, from, to, false), TurnKind::Driving)
                        })
                })
                .collect();
            set_fixture_turns(&mut map, junction, turns);
        }
        let start = forward_lane(start);
        LIVE_DRIVING_SEARCHES.with(|n| n.set(0));
        let actual = PathKind::Vehicle.path(&map, Tick(0), start, end).unwrap();
        assert_eq!(LIVE_DRIVING_SEARCHES.with(|n| n.get()), 0);
        assert_driving_route(&map, PathKind::Vehicle, Tick(0), start, end);
        assert_eq!(actual.last().unwrap().destination_lane(), end);
    }

    #[test]
    fn driving_reachability_matches_bfs_on_paris() {
        let mut map = Map::empty();
        procgen::load_parismap(&mut map);
        check_random_pairs(&map, LaneKind::Driving);
    }

    #[test]
    fn driving_reachability_matches_bfs_on_directed_grid() {
        let mut map = Map::empty();
        let grid: Vec<_> = (0..4)
            .flat_map(|y| (0..4).map(move |x| geom::vec3(100.0 * x as f32, 100.0 * y as f32, 0.3)))
            .map(|pos| map.add_intersection(pos))
            .collect();
        let pattern = LanePatternBuilder::new().one_way(true).build();
        for y in 0..4 {
            for x in 0..4 {
                let i = 4 * y + x;
                if x < 3 {
                    let (a, b) = if y % 2 == 0 { (i, i + 1) } else { (i + 1, i) };
                    map.connect(grid[a], grid[b], &pattern, RoadSegmentKind::Straight)
                        .unwrap();
                }
                if y < 3 {
                    let (a, b) = if y == 0 || x % 2 == 0 {
                        (i + 4, i)
                    } else {
                        (i, i + 4)
                    };
                    map.connect(grid[a], grid[b], &pattern, RoadSegmentKind::Straight)
                        .unwrap();
                }
            }
        }
        for id in grid {
            map.update_intersection(id, |_| {});
        }
        check_random_pairs(&map, LaneKind::Driving);
    }

    #[test]
    fn pfb2a3_reachability_samples_bus_and_rail_lanes() {
        for kind in [LaneKind::Bus, LaneKind::Rail] {
            let mut map = Map::empty();
            let intersections: Vec<_> = (0..6)
                .map(|x| map.add_intersection(geom::vec3(100.0 * x as f32, 0.0, 0.3)))
                .collect();
            let mut pattern = LanePatternBuilder::new()
                .one_way(true)
                .sidewalks(false)
                .parking(false)
                .build();
            pattern.lanes_forward[0].0 = kind;
            for pair in intersections.windows(2) {
                map.connect(pair[0], pair[1], &pattern, RoadSegmentKind::Straight)
                    .unwrap();
            }
            for id in intersections {
                map.update_intersection(id, |_| {});
            }
            check_random_pairs(&map, kind);
            let path_kind = if kind == LaneKind::Rail {
                PathKind::Rail
            } else {
                PathKind::Vehicle
            };
            let lanes = map.lanes.keys().collect::<Vec<_>>();
            for tick in [0, 1, 31, 255] {
                for pair in lanes.windows(2) {
                    assert_driving_route(
                        &map,
                        path_kind,
                        Tick(tick),
                        forward_lane(pair[0]),
                        pair[1],
                    );
                    assert_driving_route(
                        &map,
                        path_kind,
                        Tick(tick),
                        forward_lane(pair[1]),
                        pair[0],
                    );
                }
            }
        }
    }

    #[test]
    fn pfb2a3_same_lane_loop_tracks_turn_policy() {
        let mut map = Map::empty();
        let a = map.add_intersection(geom::vec3(0.0, 0.0, 0.3));
        let b = map.add_intersection(geom::vec3(100.0, 0.0, 0.3));
        let c = map.add_intersection(geom::vec3(200.0, 0.0, 0.3));
        let ab = map
            .connect(
                a,
                b,
                &LanePatternBuilder::new().build(),
                RoadSegmentKind::Straight,
            )
            .unwrap();
        connect_one_way(&mut map, b, c);
        map.update_intersection(a, |_| {});
        let lane = map.roads[ab]
            .outgoing_lanes_from(a)
            .iter()
            .find(|&&(_, kind)| kind == LaneKind::Driving)
            .unwrap()
            .0;
        let start = forward_lane(lane);
        assert_driving_route(&map, PathKind::Vehicle, Tick(0), start, lane);
        assert!(PathKind::Vehicle.path(&map, Tick(0), start, lane).is_none());

        map.update_intersection(b, |junction| junction.turn_policy.back_turns = true);
        assert_driving_route(&map, PathKind::Vehicle, Tick(0), start, lane);
        let path = PathKind::Vehicle.path(&map, Tick(0), start, lane).unwrap();
        assert!(path.len() > 1);
        assert_eq!(path.first(), Some(&start));
        assert_eq!(path.last(), Some(&start));
        let loaded: Map = Bincode::decode(&Bincode::encode(&map).unwrap()).unwrap();
        assert_driving_route(&loaded, PathKind::Vehicle, Tick(0), start, lane);
        assert_eq!(
            PathKind::Vehicle.path(&loaded, Tick(0), start, lane),
            Some(path)
        );

        map.update_intersection(b, |junction| junction.turn_policy.back_turns = false);
        assert_driving_route(&map, PathKind::Vehicle, Tick(0), start, lane);
        assert!(PathKind::Vehicle.path(&map, Tick(0), start, lane).is_none());
    }

    fn connect_one_way(map: &mut Map, src: IntersectionID, dst: IntersectionID) -> RoadID {
        let project = |id| MapProject {
            pos: map.intersections[id].pos,
            kind: ProjectKind::Intersection(id),
        };
        map.make_connection(
            project(src),
            project(dst),
            None,
            &LanePatternBuilder::new().one_way(true).build(),
        )
        .unwrap()
        .1
    }

    #[test]
    fn driving_reachability_tracks_edits_and_load() {
        let mut map = Map::empty();
        let a = map.add_intersection(geom::vec3(0.0, 0.0, 0.3));
        let b = map.add_intersection(geom::vec3(100.0, 0.0, 0.3));
        let ab = connect_one_way(&mut map, a, b);
        let c = map.add_intersection(geom::vec3(100.0, 100.0, 0.3));
        let d = map.add_intersection(geom::vec3(200.0, 100.0, 0.3));
        let cd = connect_one_way(&mut map, c, d);
        let driving_lane = |road: RoadID| {
            map.roads[road]
                .lanes_iter()
                .find(|&(_, kind)| kind == LaneKind::Driving)
                .unwrap()
                .0
        };
        let (start, end) = (driving_lane(ab), driving_lane(cd));
        assert!(!map.can_drive_between(start, end));
        assert!(!map.can_drive_between(start, start));

        let bridge = connect_one_way(&mut map, b, c);
        let bytes = Bincode::encode(&map).unwrap();
        assert!(map.can_drive_between(start, end));
        assert!(!map.can_drive_between(end, start));
        assert_eq!(bytes, Bincode::encode(&map).unwrap());
        let cloned = map.clone();
        assert_ne!(map.identity(), cloned.identity());
        assert_eq!(bytes, Bincode::encode(&cloned).unwrap());
        assert!(cloned.can_drive_between(start, end));
        let loaded = Bincode::decode::<Map>(&bytes).unwrap();
        assert_ne!(map.identity(), loaded.identity());
        assert_ne!(cloned.identity(), loaded.identity());
        assert!(loaded.can_drive_between(start, end));
        assert!(!loaded.can_drive_between(end, start));

        map.remove_road(bridge).unwrap();
        assert!(!map.can_drive_between(start, end));
        assert!(!map.can_drive_between(start, start));
    }
    fn walking_search(map: &Map) -> RouteSearch {
        let walking = |x: f32| {
            map.nearest_lane(vec3(x, 510.0, 0.3), LaneKind::Walking, None).unwrap()
        };
        let (start, end) = (walking(250.0), walking(850.0));
        assert_ne!(start, end);
        RouteSearch::new(
            map,
            Tick(0),
            PathKind::Pedestrian,
            Traversable::new(TraverseKind::Lane(start), TraverseDirection::Forward),
            end,
        )
        .unwrap()
    }

    fn three_road_map() -> Map {
        let mut map = Map::empty();
        let junctions = [100.0, 400.0, 700.0, 1_000.0]
            .map(|x| map.add_intersection(vec3(x, 500.0, 0.3)));
        let pattern = LanePatternBuilder::new().build();
        for pair in junctions.windows(2) {
            map.connect(pair[0], pair[1], &pattern, RoadSegmentKind::Straight).unwrap();
        }
        for id in junctions {
            map.update_intersection(id, |_| {});
        }
        map
    }

    #[test]
    fn p8_w2_saved_route_search_resumes_with_the_same_frontier() {
        let map = three_road_map();
        let mut live = walking_search(&map);
        let mut work = 5;
        assert!(live.advance(&map, &mut work).is_pending());
        let mut resumed: RouteSearch = Bincode::decode(&Bincode::encode(&live).unwrap()).unwrap();
        assert!(resumed.belongs_to(&map));
        for _ in 0..1_000 {
            assert_eq!(Bincode::encode(&live).unwrap(), Bincode::encode(&resumed).unwrap());
            let (mut a, mut b) = (1, 1);
            let (live_poll, resumed_poll) = (live.advance(&map, &mut a), resumed.advance(&map, &mut b));
            assert_eq!(live_poll.is_pending(), resumed_poll.is_pending());
            if let (std::task::Poll::Ready(live), std::task::Poll::Ready(resumed)) =
                (live_poll, resumed_poll)
            {
                assert_eq!(live, resumed);
                assert!(live.is_some());
                return;
            }
        }
        panic!("the search never finished");
    }

    #[test]
    fn p8_w2_saved_route_search_rejects_inconsistent_frontiers() {
        let map = three_road_map();
        let mut search = walking_search(&map);
        let mut work = 5;
        assert!(search.advance(&map, &mut work).is_pending());
        let saved: SavedRouteSearch =
            Bincode::decode(&Bincode::encode(&search).unwrap()).unwrap();
        assert!(saved.visits.len() >= 2);
        let traversable = |(kind, forward): WalkState| {
            Traversable::new(
                kind,
                if forward { TraverseDirection::Forward } else { TraverseDirection::Backward },
            )
        };
        let decode = |saved: &SavedRouteSearch| {
            Bincode::decode::<RouteSearch>(&Bincode::encode(saved).unwrap())
        };
        assert!(decode(&saved).is_ok());

        let mut cyclic = saved.clone();
        let (first, second) = (cyclic.visits[0].0, cyclic.visits[1].0);
        cyclic.visits[0].1 .1 = Some(traversable(second));
        cyclic.visits[1].1 .1 = Some(traversable(first));
        assert!(decode(&cyclic).is_err());

        let mut dangling = saved.clone();
        dangling.visits.clear();
        assert!(decode(&dangling).is_err());

        let mut unsound = saved;
        unsound.open.clear();
        unsound.visits = vec![((TraverseKind::Lane(LaneID::null()), true), (f32::NAN, None))];
        assert!(decode(&unsound).is_err());
    }
    #[test]
    fn p8_resume_exhausted_search_pays_for_its_last_expansion() {
        // Two roads no walk connects: every reachable step is expanded, and the
        // last one's successors still have to be paid before the search can end.
        let mut map = Map::empty();
        let pattern = LanePatternBuilder::new().build();
        for (from, to) in [(100.0, 400.0), (700.0, 1_000.0)] {
            let [a, b] = [from, to].map(|x| map.add_intersection(vec3(x, 500.0, 0.3)));
            map.connect(a, b, &pattern, RoadSegmentKind::Straight).unwrap();
            for id in [a, b] {
                map.update_intersection(id, |_| {});
            }
        }
        let walking = |x: f32| map.nearest_lane(vec3(x, 510.0, 0.3), LaneKind::Walking, None).unwrap();
        let mut search = RouteSearch::new(
            &map,
            Tick(0),
            PathKind::Pedestrian,
            Traversable::new(TraverseKind::Lane(walking(250.0)), TraverseDirection::Forward),
            walking(850.0),
        )
        .unwrap();
        let mut spent = 0;
        let found = loop {
            let mut work = 1;
            let poll = search.advance(&map, &mut work);
            spent += 1 - work;
            if let std::task::Poll::Ready(found) = poll {
                break found;
            }
            assert!(spent < 10_000, "the search never ended");
        };
        assert!(found.is_none());
        assert_eq!(search.pending_debt(), 0, "the last expansion's successors were never paid");
        assert!(spent >= search.visited(), "{spent} units for {} steps", search.visited());
    }

    #[test]
    fn p8_resume_a_search_pays_for_the_turns_it_scans_not_only_the_ones_it_takes() {
        let (map, start, end) = tied_driving_map(false, LaneKind::Driving);
        let junction = &map.intersections[map.lanes[start].dst];
        let scanned = junction.turns().len();
        let taken = lane_turn_successors(&map, start).count();
        assert!(scanned > taken, "the junction has no turn the lane cannot take");
        let mut search =
            RouteSearch::new(&map, Tick(0), PathKind::Vehicle, forward_lane(start), end).unwrap();
        // One unit pops the first node. The junction's whole turn list was read
        // to find its successors, and that is owed before the next node.
        let mut work = 1;
        assert!(search.advance(&map, &mut work).is_pending());
        assert_eq!(
            search.pending_debt(),
            scanned,
            "the unrelated turns of the junction were scanned for free"
        );
    }

    fn walking_endpoints(map: &Map, from: f32, to: f32) -> (Traversable, LaneID) {
        let walking = |x: f32| {
            map.nearest_lane(vec3(x, 510.0, 0.3), LaneKind::Walking, None).unwrap()
        };
        let (start, end) = (walking(from), walking(to));
        assert_ne!(start, end);
        (Traversable::new(TraverseKind::Lane(start), TraverseDirection::Forward), end)
    }

    /// What a caller pays and gets for a search it advances `step` units at a time.
    fn run_to_the_end(
        map: &Map,
        mut search: RouteSearch,
        step: usize,
    ) -> (usize, Option<Vec<Traversable>>) {
        let mut spent = 0;
        for _ in 0..1_000_000 {
            let mut work = step;
            let poll = search.advance(map, &mut work);
            spent += step - work;
            if let std::task::Poll::Ready(path) = poll {
                return (spent, path);
            }
        }
        panic!("the search never finished");
    }

    fn solved_searches() -> usize {
        SOLVED_SEARCHES.with(std::cell::Cell::get)
    }

    #[test]
    fn p8perf_a_walk_somebody_found_is_not_expanded_again_and_costs_the_same() {
        let map = three_road_map();
        let (start, end) = walking_endpoints(&map, 250.0, 850.0);
        let begin = || RouteSearch::start(&map, Tick(0), PathKind::Pedestrian, start, end).unwrap();
        let expanded = |step| {
            run_to_the_end(
                &map,
                RouteSearch::new(&map, Tick(0), PathKind::Pedestrian, start, end).unwrap(),
                step,
            )
        };
        let before = solved_searches();
        for step in [1, 7, 64, 1_000_000] {
            let (cost, path) = expanded(step);
            assert!(path.is_some() && cost > 3, "the walk is too short to tell: {cost}");
            // The first to ask finds it, the rest are handed it; all pay for it
            // the way the expansion would, a slice at a time or in one go.
            assert_eq!(run_to_the_end(&map, begin(), step), (cost, path.clone()), "step {step}");
            assert_eq!(run_to_the_end(&map, begin(), step), (cost, path), "step {step}");
        }
        assert_eq!(solved_searches() - before, 1, "the walk was expanded more than once");
    }

    #[test]
    fn p8perf_a_walk_nobody_can_make_is_replayed_as_a_dead_end() {
        let mut map = Map::empty();
        let pattern = LanePatternBuilder::new().build();
        for (from, to) in [(100.0, 400.0), (700.0, 1_000.0)] {
            let [a, b] = [from, to].map(|x| map.add_intersection(vec3(x, 500.0, 0.3)));
            map.connect(a, b, &pattern, RoadSegmentKind::Straight).unwrap();
            for id in [a, b] {
                map.update_intersection(id, |_| {});
            }
        }
        let (start, end) = walking_endpoints(&map, 250.0, 850.0);
        let (cost, path) = run_to_the_end(
            &map,
            RouteSearch::new(&map, Tick(0), PathKind::Pedestrian, start, end).unwrap(),
            3,
        );
        assert!(path.is_none() && cost > 0);
        for _ in 0..2 {
            let search = RouteSearch::start(&map, Tick(0), PathKind::Pedestrian, start, end).unwrap();
            assert_eq!(run_to_the_end(&map, search, 3), (cost, None));
        }
    }

    #[test]
    fn p8perf_a_replayed_search_saves_and_resumes_like_the_one_it_replays() {
        let map = three_road_map();
        let (start, end) = walking_endpoints(&map, 250.0, 850.0);
        let begin = || RouteSearch::start(&map, Tick(0), PathKind::Pedestrian, start, end).unwrap();
        let (cost, path) = run_to_the_end(&map, begin(), 1_000_000);
        let mut live = begin();
        let mut work = 5;
        assert!(live.advance(&map, &mut work).is_pending());
        let mut resumed: RouteSearch = Bincode::decode(&Bincode::encode(&live).unwrap()).unwrap();
        assert!(resumed.belongs_to(&map));
        for _ in 0..=cost {
            assert_eq!(Bincode::encode(&live).unwrap(), Bincode::encode(&resumed).unwrap());
            let (mut a, mut b) = (1, 1);
            let (live_poll, resumed_poll) = (live.advance(&map, &mut a), resumed.advance(&map, &mut b));
            assert_eq!(live_poll.is_pending(), resumed_poll.is_pending());
            if let (std::task::Poll::Ready(live), std::task::Poll::Ready(resumed)) = (live_poll, resumed_poll) {
                assert_eq!(live, path);
                assert_eq!(resumed, path);
                return;
            }
        }
        panic!("the search never finished");
    }

    #[test]
    fn p8perf_a_search_that_owes_more_than_it_is_given_is_only_paid() {
        let map = three_road_map();
        let (start, end) = walking_endpoints(&map, 250.0, 850.0);
        let mut search = RouteSearch::start(&map, Tick(0), PathKind::Pedestrian, start, end).unwrap();
        let owed = search.pending_debt();
        assert!(owed > 4);
        let mut work = 3;
        assert!(search.pay_debt(&mut work));
        assert_eq!((work, search.pending_debt()), (0, owed - 3));
        let mut work = owed;
        assert!(!search.pay_debt(&mut work), "what is left is within the allowance");
        assert_eq!((work, search.pending_debt()), (owed, owed - 3));
    }

    #[test]
    fn p8perf_a_walk_found_before_a_road_was_removed_is_not_replayed_after() {
        let mut map = three_road_map();
        let (start, end) = walking_endpoints(&map, 250.0, 850.0);
        let begin = |map: &Map| RouteSearch::start(map, Tick(0), PathKind::Pedestrian, start, end).unwrap();
        assert!(run_to_the_end(&map, begin(&map), 1_000_000).1.is_some());
        let middle = map.roads().keys().nth(1).unwrap();
        map.remove_road(middle).unwrap();
        let (start, end) = (start, end);
        let after = RouteSearch::start(&map, Tick(0), PathKind::Pedestrian, start, end);
        // The lanes it ran over are gone: no search begins, or none finds a way.
        assert!(after.is_none_or(|search| run_to_the_end(&map, search, 1_000_000).1.is_none()));
    }

    #[test]
    fn p8_resume_saved_route_search_interior_must_be_legal_on_the_map() {
        let map = three_road_map();
        let mut search = walking_search(&map);
        let mut work = 40;
        assert!(search.advance(&map, &mut work).is_pending());
        let mut resumed: RouteSearch = Bincode::decode(&Bincode::encode(&search).unwrap()).unwrap();
        assert!(resumed.belongs_to(&map));
        assert!(resumed.visited() >= 3, "too small a frontier to tamper with");

        // Keys and parents still link up and nothing cycles, so decoding accepts it.
        assert!(resumed.reparent_illegally(&map));
        let tampered: RouteSearch = Bincode::decode(&Bincode::encode(&resumed).unwrap()).unwrap();
        assert!(!tampered.belongs_to(&map));
    }
}
