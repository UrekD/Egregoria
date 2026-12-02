use ordered_float::OrderedFloat;
use std::cell::RefCell;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

const MAX_RETAINED_SCRATCH_BYTES: usize = 4 * 1024 * 1024;

thread_local! {
    static SEARCH: RefCell<Search> = RefCell::default();
}

// Keep the priority and tie behavior of pathfinding 4.10's A* so equally
// ranked routes still follow the same successor insertion order.
struct Pending {
    priority: u64,
    node: u32,
    cost: f32,
}

impl Pending {
    fn new(node: usize, cost: f32, estimate: f32) -> Self {
        // Encode OrderedFloat's order once rather than comparing floats at
        // each heap swap. Smaller estimates and then larger costs come first.
        fn ordered_bits(value: f32) -> u32 {
            if value.is_nan() {
                u32::MAX
            } else if value == 0.0 {
                1 << 31
            } else {
                let bits = value.to_bits();
                bits ^ ((bits as i32 >> 31) as u32 | (1 << 31))
            }
        }
        Self {
            priority: (u64::from(!ordered_bits(estimate)) << 32) | u64::from(ordered_bits(cost)),
            node: node as u32,
            cost,
        }
    }
}

impl PartialEq for Pending {
    fn eq(&self, other: &Self) -> bool {
        self.priority == other.priority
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
        self.priority.cmp(&other.priority)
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
    node_count: usize,
    start: usize,
    mut successors: impl FnMut(usize) -> T,
    mut heuristic: impl FnMut(usize) -> f32,
    mut arrived: impl FnMut(usize) -> bool,
) -> Option<Vec<usize>>
where
    T: IntoIterator<Item = (usize, f32)>,
{
    assert!(u32::try_from(node_count).is_ok());
    SEARCH.with_borrow_mut(|search| {
        search.pending.clear();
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
        search.pending.push(Pending::new(start, 0.0, 0.0));

        let path = loop {
            let Some(Pending { node, cost, .. }) = search.pending.pop() else {
                break None;
            };
            let node = node as usize;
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
            if OrderedFloat(cost) > search.visited[node].cost {
                continue;
            }
            for (next, edge_cost) in successors(node) {
                let next_cost = OrderedFloat(cost + edge_cost);
                let visit = &mut search.visited[next];
                if visit.generation == generation && visit.cost <= next_cost {
                    continue;
                }
                *visit = Visit {
                    generation,
                    cost: next_cost,
                    parent: node,
                };
                search.pending.push(Pending::new(
                    next,
                    next_cost.0,
                    next_cost.0 + heuristic(next),
                ));
            }
        };
        let retained_bytes = search.visited.capacity() * std::mem::size_of::<Visit>()
            + search.pending.capacity() * std::mem::size_of::<Pending>();
        if retained_bytes > MAX_RETAINED_SCRATCH_BYTES {
            *search = Search::default();
        }
        path
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heap_priority_keeps_astar_float_order_and_ties() {
        let values = [
            f32::NEG_INFINITY,
            -1.0,
            -0.0,
            0.0,
            1.0,
            f32::INFINITY,
            f32::NAN,
        ];
        for (estimate, cost) in values.into_iter().flat_map(|x| values.map(|y| (x, y))) {
            for (other_estimate, other_cost) in values.into_iter().flat_map(|x| values.map(|y| (x, y))) {
                let expected = OrderedFloat(other_estimate)
                    .cmp(&OrderedFloat(estimate))
                    .then_with(|| OrderedFloat(cost).cmp(&OrderedFloat(other_cost)));
                assert_eq!(
                    Pending::new(0, cost, estimate).cmp(&Pending::new(1, other_cost, other_estimate)),
                    expected,
                );
            }
        }
    }

    #[test]
    fn route_perf_releases_oversized_scratch() {
        let count = 256 * 1024;
        assert_eq!(
            astar(
                count,
                0,
                |_| (1..count).map(|i| (i, 1.0)),
                |_| 0.0,
                |i| i != 0
            ),
            Some(vec![0, 1]),
        );
        SEARCH.with_borrow(|search| {
            let bytes = search.visited.capacity() * std::mem::size_of::<Visit>()
                + search.pending.capacity() * std::mem::size_of::<Pending>();
            assert!(bytes <= 4 * 1024 * 1024, "retained {bytes} scratch bytes");
        });
    }
}
