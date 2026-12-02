use std::collections::BTreeMap;

use ordered_float::OrderedFloat;

use super::{LaneID, LaneKind, Map, Traversable, TurnKind};

const MAX_TRAM_LANES: usize = 8_192;
const MAX_TRAM_TURNS: usize = 32_768;
pub(crate) const MAX_TRAM_EXPANSIONS: usize = 50_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TramRouteError {
    EndpointNotTram,
    NoRoute,
    Budget,
}

pub(crate) fn tram_successors(map: &Map, lane: LaneID) -> impl Iterator<Item = LaneID> + '_ {
    map.lanes()
        .get(lane)
        .filter(|lane| lane.kind == LaneKind::Tram)
        .and_then(|lane| map.intersections().get(lane.dst))
        .into_iter()
        .flat_map(move |junction| {
            junction.turns().filter_map(move |turn| {
                (turn.kind == TurnKind::Tram
                    && turn.id.src == lane
                    && !turn.id.bidirectional
                    && map
                        .lanes()
                        .get(turn.id.dst)
                        .is_some_and(|dst| dst.kind == LaneKind::Tram))
                .then_some(turn.id.dst)
            })
        })
}

type Edges = BTreeMap<LaneID, Vec<(LaneID, OrderedFloat<f32>)>>;

pub(crate) struct TramRoutes(Result<Edges, TramRouteError>);

impl TramRoutes {
    fn build(map: &Map) -> Self {
        let mut edges = BTreeMap::new();
        let mut turns = 0;
        for (id, lane) in map.lanes() {
            if lane.kind != LaneKind::Tram {
                continue;
            }
            if edges.len() == MAX_TRAM_LANES {
                return Self(Err(TramRouteError::Budget));
            }
            let mut successors = Vec::new();
            for dst in tram_successors(map, id) {
                if turns == MAX_TRAM_TURNS {
                    return Self(Err(TramRouteError::Budget));
                }
                let lane = &map.lanes()[dst];
                successors.push((dst, OrderedFloat(lane.points.length() / lane.speed_limit)));
                turns += 1;
            }
            edges.insert(id, successors);
        }
        Self(Ok(edges))
    }

    pub(crate) fn path(
        &self,
        map: &Map,
        from: LaneID,
        to: LaneID,
        budget: &mut usize,
    ) -> Result<Vec<LaneID>, TramRouteError> {
        if [from, to].iter().any(|id| {
            map.lanes()
                .get(*id)
                .is_none_or(|lane| lane.kind != LaneKind::Tram)
        }) {
            return Err(TramRouteError::EndpointNotTram);
        }
        let edges = self.0.as_ref().map_err(|error| *error)?;
        let mut exhausted = false;
        let route = pathfinding::directed::dijkstra::dijkstra(
            &from,
            |lane| {
                let neighbours = &edges[lane];
                if exhausted {
                    return [].iter().copied();
                }
                if let Some(left) = budget.checked_sub(neighbours.len() + 1) {
                    *budget = left;
                    neighbours.iter().copied()
                } else {
                    exhausted = true;
                    [].iter().copied()
                }
            },
            |lane| *lane == to,
        );
        if exhausted {
            return Err(TramRouteError::Budget);
        }
        route.map(|(lanes, _)| lanes).ok_or(TramRouteError::NoRoute)
    }
}

impl Map {
    pub(crate) fn tram_routes(&self) -> &TramRoutes {
        self.tram_routes.get_or_init(|| TramRoutes::build(self))
    }

    #[cfg(test)]
    pub(crate) fn stock_route_index_is_warm(&self) -> bool {
        self.driving_reachability.get().is_some()
    }
}

pub(crate) fn tram_path(
    map: &Map,
    start: Traversable,
    end: LaneID,
) -> Result<Vec<Traversable>, TramRouteError> {
    let mut budget = MAX_TRAM_EXPANSIONS;
    let path = map
        .tram_routes()
        .path(map, start.destination_lane(), end, &mut budget)?;
    let mut lanes = path.into_iter();
    lanes.next();
    super::pathfinding::build_driving_traversals(map, start, lanes).ok_or(TramRouteError::NoRoute)
}
