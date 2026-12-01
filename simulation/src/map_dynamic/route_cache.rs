use crate::map::{LaneID, Traversable, TraverseDirection, TraverseKind};
use std::collections::BTreeMap;
use std::mem::size_of;

const MAX_WALK_ROUTES: usize = 8192;
const MAX_CACHED_WALK_LENGTH: usize = 256;
const MAX_WALK_ROUTE_BYTES: usize = 4 * 1024 * 1024;
/// What the limits above allow per route; larger maps keep this much per route.
const BYTES_PER_WALK_ROUTE: usize = MAX_WALK_ROUTE_BYTES / MAX_WALK_ROUTES;

pub(crate) type WalkState = (TraverseKind, bool);
type WalkRouteKey = (WalkState, LaneID);
type WalkRoute = Option<Box<[Traversable]>>;

pub(crate) fn walk_state(t: Traversable) -> WalkState {
    (t.kind, t.dir == TraverseDirection::Forward)
}

pub(crate) struct WalkRouteCache {
    routes: BTreeMap<WalkRouteKey, WalkRoute>,
    bytes: usize,
    max_routes: usize,
    max_bytes: usize,
    // Keep the lowest ordered prefix of all eligible keys seen this epoch.
    // Remember the first discarded key when unequal payload sizes leave slack.
    discard_from: Option<WalkRouteKey>,
}

fn entry_bytes(path: Option<&[Traversable]>) -> usize {
    size_of::<(WalkRouteKey, WalkRoute)>() + path.map_or(0, std::mem::size_of_val)
}

impl Default for WalkRouteCache {
    fn default() -> Self {
        Self {
            routes: BTreeMap::new(),
            bytes: 0,
            max_routes: MAX_WALK_ROUTES,
            max_bytes: MAX_WALK_ROUTE_BYTES,
            discard_from: None,
        }
    }
}

impl WalkRouteCache {
    /// Sizes the cache for a map of `lanes` lanes: the distinct routes asked
    /// for grow with the map, so one route per lane is kept, never fewer than
    /// the fixed minimum. Freeze the budget once a route is kept or discarded,
    /// since driving-only edits can change the lane count mid-epoch. Keeping
    /// one budget for the epoch makes the prefix independent of insertion order.
    pub(crate) fn fit(&mut self, lanes: usize) {
        let routes = lanes.max(MAX_WALK_ROUTES);
        if routes > self.max_routes && self.routes.is_empty() && self.discard_from.is_none() {
            self.max_routes = routes;
            self.max_bytes = routes * BYTES_PER_WALK_ROUTE;
        }
    }

    pub(crate) fn get(&self, key: WalkRouteKey) -> Option<Option<Vec<Traversable>>> {
        self.routes
            .get(&key)
            .map(|path| path.as_deref().map(<[_]>::to_vec))
    }

    pub(crate) fn insert(&mut self, key: WalkRouteKey, path: Option<&[Traversable]>) {
        if path.is_some_and(|path| path.len() > MAX_CACHED_WALK_LENGTH)
            || self.discard_from.is_some_and(|discarded| key >= discarded)
            || self.routes.contains_key(&key)
        {
            return;
        }
        self.bytes += entry_bytes(path);
        self.routes.insert(key, path.map(Box::from));
        while self.bytes > self.max_bytes || self.routes.len() > self.max_routes {
            let (key, path) = self.routes.pop_last().unwrap();
            self.bytes -= entry_bytes(path.as_deref());
            self.discard_from = Some(key);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn route_perf_walk_cache_keeps_same_bounded_prefix_in_any_order() {
        let mut ids = slotmapd::HopSlotMap::<LaneID, ()>::with_key();
        let target = ids.insert(());
        let keys: Vec<_> = (0..1500)
            .map(|_| ((TraverseKind::Lane(ids.insert(())), true), target))
            .collect();
        let step = Traversable::new(TraverseKind::Lane(target), TraverseDirection::Forward);
        let route = vec![step; MAX_CACHED_WALK_LENGTH];
        let path = |i: usize| (i % 8 != 0).then(|| &route[..MAX_CACHED_WALK_LENGTH - i % 23]);
        let build = |order: &mut dyn Iterator<Item = usize>| {
            let mut cache = WalkRouteCache::default();
            for i in order {
                cache.insert(keys[i], path(i));
                assert!(cache.bytes <= MAX_WALK_ROUTE_BYTES);
            }
            cache
        };
        let forward = build(&mut (0..keys.len()));
        let reverse = build(&mut (0..keys.len()).rev());
        assert_eq!(forward.routes, reverse.routes);
        assert_eq!(forward.discard_from, reverse.discard_from);
        assert_eq!(forward.get(keys[0]), Some(None));
        assert_eq!(forward.get(keys[1]), Some(path(1).map(<[_]>::to_vec)));
        assert_eq!(forward.get(*keys.last().unwrap()), None);
    }

    #[test]
    fn scale_s5_walk_cache_limits_grow_with_the_map() {
        let mut ids = slotmapd::HopSlotMap::<LaneID, ()>::with_key();
        let target = ids.insert(());
        let lanes = 3 * MAX_WALK_ROUTES;
        let mut cache = WalkRouteCache::default();
        cache.fit(lanes);
        for _ in 0..lanes {
            cache.insert(((TraverseKind::Lane(ids.insert(())), true), target), None);
        }
        assert_eq!(cache.routes.len(), lanes);
        assert!(cache.discard_from.is_none());
        // A small map keeps the minimum.
        let mut small = WalkRouteCache::default();
        small.fit(10);
        assert_eq!(small.max_routes, MAX_WALK_ROUTES);
    }

    #[test]
    fn scale_s5b_walk_cache_keeps_its_scaled_byte_budget_once_used() {
        let mut ids = slotmapd::HopSlotMap::<LaneID, ()>::with_key();
        let target = ids.insert(());
        let step = Traversable::new(TraverseKind::Lane(target), TraverseDirection::Forward);
        let path = vec![step; MAX_CACHED_WALK_LENGTH];
        let lanes = 2 * MAX_WALK_ROUTES;
        let budget = lanes * BYTES_PER_WALK_ROUTE;
        let retained = budget / entry_bytes(Some(&path));
        let keys: Vec<_> = (0..=retained)
            .map(|_| ((TraverseKind::Lane(ids.insert(())), true), target))
            .collect();
        let build = |order: &mut dyn Iterator<Item = usize>| {
            let mut cache = WalkRouteCache::default();
            cache.fit(lanes);
            for i in order {
                cache.insert(keys[i], Some(&path));
                // A driving-only edit can add lanes during this cache epoch.
                cache.fit(2 * lanes);
            }
            cache
        };
        let forward = build(&mut (0..keys.len()));
        let reverse = build(&mut (0..keys.len()).rev());
        assert_eq!(forward.max_bytes, budget);
        assert_eq!(forward.routes.len(), retained);
        assert_eq!(forward.bytes, retained * entry_bytes(Some(&path)));
        assert_eq!(forward.discard_from, Some(keys[retained]));
        assert_eq!(forward.routes, reverse.routes);
        assert_eq!(forward.discard_from, reverse.discard_from);
    }
}
