use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

use ordered_float::OrderedFloat;

use crate::map::{LaneID, Map, TramRouteError, TurnKind};
use crate::world_command::{PrepareBudget, Rejection};

pub(crate) const MAX_TRAM_EXPANSIONS: usize = 50_000;

pub(crate) fn tram_successors(map: &Map, lane: LaneID) -> impl Iterator<Item = LaneID> + '_ {
    let source = map.get(lane).filter(|lane| lane.kind.is_tram());
    source
        .into_iter()
        .filter_map(|lane| map.get(lane.dst))
        .flat_map(move |junction| {
            junction
                .turns()
                .filter_map(move |turn| is_tram_successor(map, lane, turn).then_some(turn.id.dst))
        })
}

fn is_tram_successor(map: &Map, source: LaneID, turn: &crate::map::Turn) -> bool {
    turn.kind == TurnKind::Tram
        && turn.id.src == source
        && !turn.id.bidirectional
        && map
            .get(turn.id.dst)
            .is_some_and(|lane| lane.kind.is_tram() && lane.src == turn.id.parent)
}

/// Adjacency retained across preview legs for one topology revision. Populate
/// only the lanes a preview visits, and count each inspected turn once.
#[derive(Default)]
pub struct TramPreviewGraph {
    edges: BTreeMap<LaneID, PreviewEdges>,
}

#[derive(Default)]
struct PreviewEdges {
    after: Option<crate::map::TurnID>,
    next: Vec<LaneID>,
    complete: bool,
}

impl TramPreviewGraph {
    fn successors(&mut self, map: &Map, lane: LaneID, work: &mut usize) -> Option<&[LaneID]> {
        let edges = self.edges.entry(lane).or_default();
        let junction = map.get(lane).and_then(|lane| map.get(lane.dst));
        while !edges.complete {
            *work = work.checked_sub(1)?;
            if let Some(turn) = junction.and_then(|junction| junction.next_turn(edges.after)) {
                edges.after = Some(turn.id);
                if is_tram_successor(map, lane, turn) {
                    edges.next.push(turn.id.dst);
                }
            } else {
                edges.complete = true;
            }
        }
        Some(&edges.next)
    }
}

/// The same directed lane costs and tie ordering as the live tram router.
/// The result contains the lanes after `from`, with the first lane at the end
/// so geometry can consume them one at a time.
pub struct TramPreviewSearch {
    to: LaneID,
    remaining: usize,
    queue: BinaryHeap<Reverse<(OrderedFloat<f32>, LaneID)>>,
    visited: BTreeMap<LaneID, (OrderedFloat<f32>, Option<LaneID>)>,
    expanding: Option<(LaneID, usize, f32, Option<LaneID>)>,
    result: Vec<LaneID>,
}

impl TramPreviewSearch {
    pub fn new(from: LaneID, to: LaneID) -> Self {
        Self {
            to,
            remaining: MAX_TRAM_EXPANSIONS,
            queue: BinaryHeap::new(),
            visited: BTreeMap::new(),
            expanding: Some((from, 0, 0.0, None)),
            result: Vec::new(),
        }
    }

    pub fn advance(
        &mut self,
        map: &Map,
        graph: &mut TramPreviewGraph,
        work: &mut usize,
    ) -> Option<Result<Vec<LaneID>, TramRouteError>> {
        while *work > 0 {
            if let Some(&lane) = self.result.last() {
                *work -= 1;
                if let Some(parent) = self.visited[&lane].1 {
                    self.result.push(parent);
                    continue;
                }
                return Some(Ok(std::mem::take(&mut self.result)));
            }
            if let Some((lane, index, distance, parent)) = &mut self.expanding {
                let edges = graph.successors(map, *lane, work)?;
                if let Some(&next) = edges.get(*index) {
                    if *work == 0 {
                        return None;
                    }
                    if self.remaining == 0 {
                        return Some(Err(TramRouteError::Budget));
                    }
                    *work -= 1;
                    self.remaining -= 1;
                    *index += 1;
                    let next_lane = &map.lanes()[next];
                    let score =
                        OrderedFloat(*distance + next_lane.points.length() / next_lane.speed_limit);
                    let entry = self
                        .visited
                        .entry(next)
                        .or_insert((OrderedFloat(f32::INFINITY), None));
                    if score < entry.0 {
                        *entry = (score, *parent);
                        self.queue.push(Reverse((score, next)));
                    }
                    continue;
                }
                self.expanding = None;
            }
            if *work == 0 {
                return None;
            }
            let Some(Reverse((distance, lane))) = self.queue.pop() else {
                return Some(Err(TramRouteError::NoRoute));
            };
            if self.remaining == 0 {
                return Some(Err(TramRouteError::Budget));
            }
            *work -= 1;
            self.remaining -= 1;
            if distance != self.visited[&lane].0 {
                continue;
            }
            if lane == self.to {
                self.result.push(lane);
            } else {
                self.expanding = Some((lane, 0, distance.0, Some(lane)));
            }
        }
        None
    }
}

pub(crate) struct TramRoutes {
    edges: BTreeMap<LaneID, Vec<LaneID>>,
    components: BTreeMap<LaneID, usize>,
    cycles: Vec<bool>,
    build_work: usize,
    #[cfg(test)]
    pub(crate) lane_visits: usize,
}

impl TramRoutes {
    pub(super) fn build(
        map: &Map,
        removed: &[LaneID],
        work: &mut usize,
    ) -> Result<Self, TramRouteError> {
        let initial_work = *work;
        Self::charge(work, removed.len())?;
        let removed: std::collections::BTreeSet<_> = removed.iter().copied().collect();
        let mut edges = BTreeMap::new();
        let mut turn_count = 0;
        #[cfg(test)]
        let mut lane_visits = 0;
        for &lane in &map.tram_lanes {
            #[cfg(test)]
            {
                lane_visits += 1;
            }
            if removed.contains(&lane) {
                continue;
            }
            Self::charge(work, 1)?;
            let record = &map.lanes()[lane];
            if let Some(junction) = map.get(record.dst) {
                Self::charge(work, junction.turns().len())?;
            }
            let mut successors = Vec::new();
            for next in tram_successors(map, lane).filter(|next| !removed.contains(next)) {
                successors.push(next);
                turn_count += 1;
            }
            edges.insert(lane, successors);
        }
        Self::charge(work, (edges.len() + turn_count).saturating_mul(4))?;
        let indices: BTreeMap<_, _> = edges
            .keys()
            .copied()
            .enumerate()
            .map(|(index, id)| (id, index))
            .collect();
        let mut forward = vec![Vec::new(); edges.len()];
        let mut reverse = vec![Vec::new(); edges.len()];
        for (&lane, successors) in &edges {
            let from = indices[&lane];
            for &lane in successors {
                let into = indices[&lane];
                forward[from].push(into);
                reverse[into].push(from);
            }
        }
        let (labels, cycles) = super::reachability::track_components(&forward, &reverse);
        let components = indices
            .into_iter()
            .map(|(lane, index)| (lane, labels[index]))
            .collect();
        Ok(Self {
            edges,
            components,
            cycles,
            build_work: initial_work - *work,
            #[cfg(test)]
            lane_visits,
        })
    }

    /// The caller supplies the fully staged map, including the added arms.
    /// Removed IDs are excluded from both endpoints and successor enumeration.
    pub(crate) fn projected(
        map: &Map,
        removed: &[LaneID],
        budget: &mut PrepareBudget,
    ) -> Result<Self, Rejection> {
        Self::build(map, removed, budget.road_work_remaining())
            .map_err(|_| Rejection::TransitWorkLimit)
    }

    pub(crate) fn can_reach(&self, from: LaneID, to: LaneID) -> Result<bool, TramRouteError> {
        let source = self
            .components
            .get(&from)
            .ok_or(TramRouteError::EndpointNotTram)?;
        let destination = self
            .components
            .get(&to)
            .ok_or(TramRouteError::EndpointNotTram)?;
        if source == destination {
            return Ok(from != to || self.cycles[*source]);
        }
        let mut work = MAX_TRAM_EXPANSIONS;
        match self.search(from, to, &mut work, |_| 1.0) {
            Ok(_) => Ok(true),
            Err(TramRouteError::NoRoute) => Ok(false),
            Err(error) => Err(error),
        }
    }

    /// Return the lane IDs following `from`, including `to`. When the two
    /// IDs match the route includes a real cycle back to the starting lane.
    pub(crate) fn path(
        &self,
        map: &Map,
        from: LaneID,
        to: LaneID,
        budget: &mut usize,
    ) -> Result<Vec<LaneID>, TramRouteError> {
        let mut allowance = (*budget).min(MAX_TRAM_EXPANSIONS);
        let original = allowance;
        let result = self.search(from, to, &mut allowance, |id| {
            let lane = &map.lanes()[id];
            lane.points.length() / lane.speed_limit
        });
        #[cfg(feature = "junction-work")]
        crate::transportation::junction_work::query(matches!(result, Err(TramRouteError::Budget)));
        *budget -= original - allowance;
        result
    }

    fn charge(work: &mut usize, amount: usize) -> Result<(), TramRouteError> {
        if amount > *work {
            *work = 0;
            return Err(TramRouteError::Budget);
        }
        *work -= amount;
        Ok(())
    }

    fn search(
        &self,
        from: LaneID,
        to: LaneID,
        work: &mut usize,
        cost: impl Fn(LaneID) -> f32,
    ) -> Result<Vec<LaneID>, TramRouteError> {
        let first = self
            .edges
            .get(&from)
            .ok_or(TramRouteError::EndpointNotTram)?;
        if !self.edges.contains_key(&to) {
            return Err(TramRouteError::EndpointNotTram);
        }
        let mut queue = BinaryHeap::new();
        let mut visited = BTreeMap::new();
        let relax = |successors: &[LaneID],
                     distance: f32,
                     parent: Option<LaneID>,
                     work: &mut usize,
                     queue: &mut BinaryHeap<_>,
                     visited: &mut BTreeMap<_, _>| {
            Self::charge(work, successors.len())?;
            for &next in successors {
                let score = OrderedFloat(distance + cost(next));
                let entry = visited
                    .entry(next)
                    .or_insert((OrderedFloat(f32::INFINITY), None));
                if score < entry.0 {
                    *entry = (score, parent);
                    queue.push(Reverse((score, next)));
                }
            }
            Ok(())
        };
        relax(first, 0.0, None, work, &mut queue, &mut visited)?;
        while let Some(Reverse((distance, lane))) = queue.pop() {
            Self::charge(work, 1)?;
            if distance != visited[&lane].0 {
                continue;
            }
            if lane == to {
                let mut path = vec![lane];
                let mut current = lane;
                while let Some(parent) = visited[&current].1 {
                    path.push(parent);
                    current = parent;
                }
                path.reverse();
                return Ok(path);
            }
            relax(
                &self.edges[&lane],
                distance.0,
                Some(lane),
                work,
                &mut queue,
                &mut visited,
            )?;
        }
        Err(TramRouteError::NoRoute)
    }
}

impl Map {
    pub(crate) fn tram_routes_for_work(
        &self,
        work: &mut usize,
    ) -> Result<&TramRoutes, TramRouteError> {
        let result = if let Some(graph) = self.tram_routes.get() {
            TramRoutes::charge(work, graph.build_work).map(|()| graph)
        } else {
            // A failed build leaves later requests free to try with more work.
            // Racing builds pay the same work and publish identical graphs.
            TramRoutes::build(self, &[], work).map(|graph| self.tram_routes.get_or_init(|| graph))
        };
        #[cfg(feature = "junction-work")]
        crate::transportation::junction_work::query(matches!(result, Err(TramRouteError::Budget)));
        result
    }

    #[cfg(test)]
    pub(crate) fn tram_routes(&self) -> Result<&TramRoutes, TramRouteError> {
        let mut work = super::MAX_WATER_BATCH_WORK;
        self.tram_routes_for_work(&mut work)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{
        LaneKind, LanePatternBuilder, MapProject, PathKind, Pathfinder, Traversable,
        TraverseDirection, TraverseKind,
    };
    use crate::Simulation;
    use geom::vec3;

    #[test]
    fn p8_tram_spine_route_index_charges_cache_hits_and_reload_equally() {
        use common::saveload::{Bincode, Encoder};

        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 55).unwrap();
        let pattern = LanePatternBuilder::tram(1).unwrap();
        let mut map = sim.map_mut();
        let a = map.add_intersection(vec3(100.0, 100.0, 10.0));
        let b = map.add_intersection(vec3(250.0, 100.0, 10.0));
        let road = map.connect(a, b, &pattern, crate::map::RoadSegmentKind::Straight).unwrap();
        map.finalize_import(&[a, b], &[road]);
        let saved = Bincode::encode(&*map).unwrap();
        let resumed: Map = Bincode::decode(&saved).unwrap();

        let mut cold = 1_000;
        map.tram_routes_for_work(&mut cold).unwrap();
        let index_cost = 1_000 - cold;
        assert!(index_cost > 0);

        for copy in [&*map, &resumed] {
            let mut short = index_cost - 1;
            assert!(matches!(copy.tram_routes_for_work(&mut short), Err(TramRouteError::Budget)));
            let mut exact = index_cost;
            copy.tram_routes_for_work(&mut exact).unwrap();
            assert_eq!(exact, 0);
            assert_eq!(Bincode::encode(copy).unwrap(), saved);
        }
    }

    #[test]
    fn p8_tram_map_routes_remain_independent_of_stock_index_and_projected_removal() {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 55).unwrap();
        let pattern = LanePatternBuilder::tram(1).unwrap();
        let mut map = sim.map_mut();
        let a = map.add_intersection(vec3(100.0, 100.0, 10.0));
        let b = map.add_intersection(vec3(250.0, 100.0, 10.0));
        let c = map.add_intersection(vec3(400.0, 100.0, 10.0));
        // Assemble the fixture directly so routing can be tested in both build modes.
        let first = map
            .connect(a, b, &pattern, crate::map::RoadSegmentKind::Straight)
            .unwrap();
        let second = map
            .connect(b, c, &pattern, crate::map::RoadSegmentKind::Straight)
            .unwrap();
        map.finalize_import(&[a, b, c], &[first, second]);

        let lane = |road, from| {
            map.roads()[road]
                .outgoing_lanes_from(from)
                .iter()
                .find_map(|&(id, kind)| kind.is_tram().then_some(id))
                .unwrap()
        };
        let from = lane(first, a);
        let to = lane(second, b);
        let driving = map.roads()[first]
            .lanes_iter()
            .find_map(|(id, kind)| (kind == LaneKind::Driving).then_some(id))
            .unwrap();
        let start = Traversable::new(TraverseKind::Lane(from), TraverseDirection::Forward);
        assert!(map.driving_reachability.get().is_none());
        let cold = PathKind::Tram
            .path(&map, prototypes::Tick(0), start, to)
            .unwrap();
        assert_eq!(cold.len(), 3);
        assert!(map.driving_reachability.get().is_none());
        assert!(!map.can_drive_between(from, to));
        assert_eq!(
            PathKind::Tram
                .path(&map, prototypes::Tick(0), start, to)
                .unwrap(),
            cold
        );

        let graph = map.tram_routes().unwrap();
        assert_eq!(
            graph.can_reach(driving, to),
            Err(TramRouteError::EndpointNotTram)
        );
        assert_eq!(
            graph.can_reach(LaneID::default(), to),
            Err(TramRouteError::EndpointNotTram)
        );
        assert_eq!(
            graph.path(&map, from, to, &mut 1),
            Err(TramRouteError::Budget)
        );
        assert_eq!(tram_successors(&map, from).collect::<Vec<_>>(), [to]);
        let projected =
            TramRoutes::projected(&map, &[to], &mut PrepareBudget::for_preview(8192)).unwrap();
        assert_eq!(
            projected.can_reach(from, to),
            Err(TramRouteError::EndpointNotTram)
        );
        let built = map
            .make_connection(
                MapProject::ground(vec3(100.0, 300.0, 10.0)),
                MapProject::ground(vec3(400.0, 300.0, 10.0)),
                None,
                &pattern
            )
            .is_some();
        assert_eq!(built, crate::map_dynamic::transit::tram_enabled());
    }
}
