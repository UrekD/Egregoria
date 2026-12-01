use ordered_float::OrderedFloat;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// What scratch is kept regardless of the graph: small maps never reallocate.
const MIN_RETAINED_SCRATCH_BYTES: usize = 4 * 1024 * 1024;

/// Which graph a search runs on. Each has its own scratch, so alternating
/// between walking and driving searches never resizes the other's.
#[derive(Clone, Copy)]
pub(super) enum Graph {
    Walking = 0,
    Driving = 1,
}

thread_local! {
    static SEARCH: RefCell<[Search; 2]> = RefCell::default();
}

// Keep the priority and tie behavior of pathfinding 4.10's A* so equally
// ranked routes still follow the same successor insertion order.
struct Pending {
    node: usize,
    cost: OrderedFloat<f32>,
    estimate: OrderedFloat<f32>,
}

impl PartialEq for Pending {
    fn eq(&self, other: &Self) -> bool {
        self.estimate == other.estimate && self.cost == other.cost
    }
}

impl Eq for Pending {}

impl PartialOrd for Pending {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Pending {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .estimate
            .cmp(&self.estimate)
            .then_with(|| self.cost.cmp(&other.cost))
    }
}

#[derive(Clone, Default)]
struct Visit {
    generation: u32,
    cost: OrderedFloat<f32>,
    parent: usize,
}

#[derive(Default)]
struct Search {
    generation: u32,
    visited: Vec<Visit>,
    pending: BinaryHeap<Pending>,
}

pub(super) fn astar<T>(
    graph: Graph,
    node_count: usize,
    start: usize,
    mut successors: impl FnMut(usize) -> T,
    mut heuristic: impl FnMut(usize) -> f32,
    mut arrived: impl FnMut(usize) -> bool,
) -> Option<Vec<usize>>
where
    T: IntoIterator<Item = (usize, f32)>,
{
    SEARCH.with_borrow_mut(|searches| {
        let search = &mut searches[graph as usize];
        search.pending.clear();
        // Visits left by a graph much larger than this one (the map shrank or
        // was replaced) are not needed again.
        let visit_bytes = std::mem::size_of::<Visit>();
        if search.visited.capacity() * visit_bytes
            > MIN_RETAINED_SCRATCH_BYTES.max(node_count.saturating_mul(2 * visit_bytes))
        {
            search.visited = Vec::new();
        }
        if search.visited.len() < node_count {
            search.visited.resize(node_count, Visit::default());
        }
        // A new generation makes previous visits invisible without clearing
        // every lane on each query.
        if search.generation == u32::MAX {
            search.visited.fill(Visit::default());
            search.generation = 0;
        }
        search.generation += 1;
        let generation = search.generation;
        search.visited[start] = Visit {
            generation,
            cost: OrderedFloat(0.0),
            parent: usize::MAX,
        };
        search.pending.push(Pending {
            node: start,
            cost: OrderedFloat(0.0),
            estimate: OrderedFloat(0.0),
        });

        let path = loop {
            let Some(Pending { node, cost, .. }) = search.pending.pop() else {
                break None;
            };
            if arrived(node) {
                let mut path = vec![node];
                let mut parent = search.visited[node].parent;
                while parent != usize::MAX {
                    path.push(parent);
                    parent = search.visited[parent].parent;
                }
                path.reverse();
                break Some(path);
            }
            if cost > search.visited[node].cost {
                continue;
            }
            for (next, edge_cost) in successors(node) {
                let next_cost = OrderedFloat(cost.0 + edge_cost);
                let visit = &mut search.visited[next];
                if visit.generation == generation && visit.cost <= next_cost {
                    continue;
                }
                *visit = Visit {
                    generation,
                    cost: next_cost,
                    parent: node,
                };
                search.pending.push(Pending {
                    node: next,
                    cost: next_cost,
                    estimate: OrderedFloat(next_cost.0 + heuristic(next)),
                });
            }
        };
        // The visits scale with the graph and every search on it needs them
        // again; zeroing them per search would cost the size of the map. Only
        // the frontier, which a long search can inflate, is released.
        if search.pending.capacity() * std::mem::size_of::<Pending>() > MIN_RETAINED_SCRATCH_BYTES {
            search.pending = BinaryHeap::new();
        }
        path
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn visited_capacity(graph: Graph) -> usize {
        SEARCH.with_borrow(|searches| searches[graph as usize].visited.capacity())
    }

    #[test]
    fn route_perf_releases_oversized_scratch() {
        // The frontier holds about 4.69 MiB of entries in an 8 MiB allocation.
        let count = 300 * 1024;
        assert_eq!(
            astar(
                Graph::Walking,
                count,
                0,
                |_| (1..count).map(|i| (i, 1.0)),
                |_| 0.0,
                |i| i != 0
            ),
            Some(vec![0, 1]),
        );
        SEARCH.with_borrow(|searches| {
            let bytes = searches[Graph::Walking as usize].pending.capacity()
                * std::mem::size_of::<Pending>();
            assert!(bytes <= 4 * 1024 * 1024, "retained {bytes} frontier bytes");
        });
    }

    #[test]
    fn scale_s5_scratch_is_kept_for_the_graph_it_serves() {
        // 8 MiB of visits: more than the minimum retention, but what every
        // search on a graph this size needs again.
        let count = 512 * 1024;
        let path = astar(
            Graph::Driving,
            count,
            0,
            |node| (node + 1 < count).then_some((node + 1, 1.0)),
            |_| 0.0,
            |node| node == 1_000,
        );
        assert_eq!(path.map(|path| path.len()), Some(1_001));
        assert!(visited_capacity(Graph::Driving) >= count);
    }

    #[test]
    fn scale_s5_scratch_is_released_when_the_graph_shrinks() {
        let search = |graph, count: usize| {
            astar(
                graph,
                count,
                0,
                |_| None::<(usize, f32)>,
                |_| 0.0,
                |_| false,
            )
        };
        search(Graph::Walking, 512 * 1024);
        let walking = visited_capacity(Graph::Walking);
        assert!(walking >= 512 * 1024);
        // Another graph's searches leave it alone.
        search(Graph::Driving, 16);
        assert_eq!(visited_capacity(Graph::Walking), walking);
        // A much smaller graph on the same scratch does not keep it.
        search(Graph::Walking, 16);
        assert!(visited_capacity(Graph::Walking) < 512 * 1024);
    }

    #[test]
    fn scale_s5b_scratch_releases_capacity_left_by_gradual_growth() {
        for count in [200_000, 225_000, 16] {
            astar(Graph::Walking, count, 0, |_| None, |_| 0.0, |_| false);
        }
        let bytes = visited_capacity(Graph::Walking) * std::mem::size_of::<Visit>();
        assert!(
            bytes <= MIN_RETAINED_SCRATCH_BYTES,
            "retained {bytes} visit bytes"
        );
    }
}
