//! Window levels belong to the render subscriber. A pinned map can outlive
//! subsequent power changes, so both the chunk index and its pages are shared.
use super::{CanonicalPosition, MapSubscriber, MapSubscribers, SubscriberChunkID, UpdateType};
use crate::map::{
    Building, BuildingID, ElectricityNetwork, Map, NetworkObjectID, ProjectFilter, ProjectKind,
    RenderMap,
};
use crate::map_dynamic::{BuildingInfos, ElectricityFlow};
use crate::souls::residence::{window_light, window_occupancy};
use crate::Simulation;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

type Levels = BTreeMap<BuildingID, f32>;

#[derive(Clone, Default)]
pub(in crate::map) struct WindowOccupancy(Arc<BTreeMap<SubscriberChunkID, Arc<Levels>>>);

fn chunk(building: &Building) -> SubscriberChunkID {
    SubscriberChunkID::new(building.canonical_position())
}

impl WindowOccupancy {
    fn bucket(map: &Map, id: BuildingID) -> SubscriberChunkID {
        // Explicit with_occupancy snapshots can also carry detached IDs.
        map.get(id).map_or(SubscriberChunkID::new_i16(0, 0), chunk)
    }

    pub(in crate::map) fn from_levels(map: &Map, levels: Levels) -> Self {
        let mut pages = BTreeMap::<_, Arc<Levels>>::new();
        for (id, level) in levels {
            Arc::make_mut(pages.entry(Self::bucket(map, id)).or_default()).insert(id, level);
        }
        Self(Arc::new(pages))
    }

    pub(in crate::map) fn get(&self, map: &Map, id: BuildingID) -> f32 {
        self.0
            .get(&Self::bucket(map, id))
            .and_then(|levels| levels.get(&id))
            .copied()
            .unwrap_or(0.0)
    }

    fn refresh(&mut self, sim: &Simulation, changes: &BTreeMap<SubscriberChunkID, UpdateType>) {
        let map = sim.map();
        let power = sim.read::<ElectricityFlow>();
        let infos = sim.read::<BuildingInfos>();
        for (&key, kinds) in changes {
            if !kinds.contains(UpdateType::Building) {
                continue;
            }
            // Match chunk_buildings in the renderer, including sites spanning a boundary.
            let levels: Levels = map
                .spatial_map()
                .query(key.bbox(), ProjectFilter::BUILDING)
                .filter_map(|project| {
                    let id = project.as_building()?;
                    let building = map.get(id)?;
                    if chunk(building) != key {
                        return None;
                    }
                    let level = window_light(building, &map, &power, &infos, sim.world());
                    (level > 0.0).then_some((id, level))
                })
                .collect();
            let pages = Arc::make_mut(&mut self.0);
            if levels.is_empty() {
                pages.remove(&key);
            } else {
                pages.insert(key, Arc::new(levels));
            }
        }
    }
}

/// Roads and junctions whose network is in a blackout, for the street lamps.
#[derive(Clone, Default)]
pub(in crate::map) struct DarkRoads(
    Arc<BTreeMap<SubscriberChunkID, Arc<BTreeSet<NetworkObjectID>>>>,
);

fn street(map: &Map, object: NetworkObjectID) -> Option<SubscriberChunkID> {
    let position = match object {
        NetworkObjectID::Road(id) => map.roads().get(id)?.canonical_position(),
        NetworkObjectID::Intersection(id) => map.intersections().get(id)?.canonical_position(),
        NetworkObjectID::Building(_) => return None,
    };
    Some(SubscriberChunkID::new(position))
}

impl DarkRoads {
    fn capture(sim: &Simulation) -> Self {
        let map = sim.map();
        let power = sim.read::<ElectricityFlow>();
        let mut pages = BTreeMap::<_, Arc<BTreeSet<_>>>::new();
        for network in map.electricity.networks() {
            if !power.blackout(network.id) {
                continue;
            }
            for &object in &network.objects {
                if let Some(key) = street(&map, object) {
                    Arc::make_mut(pages.entry(key).or_default()).insert(object);
                }
            }
        }
        Self(Arc::new(pages))
    }

    pub(in crate::map) fn contains(&self, map: &Map, object: NetworkObjectID) -> bool {
        !self.0.is_empty()
            && street(map, object)
                .and_then(|key| self.0.get(&key))
                .is_some_and(|page| page.contains(&object))
    }

    /// Only the chunks the renderer stages again, so this stays what is on screen.
    fn refresh(&mut self, sim: &Simulation, changes: &BTreeMap<SubscriberChunkID, UpdateType>) {
        let map = sim.map();
        let power = sim.read::<ElectricityFlow>();
        for (&key, kinds) in changes {
            if !kinds.intersects(UpdateType::Road | UpdateType::Building) {
                continue;
            }
            let page: BTreeSet<_> = map
                .spatial_map()
                .query(key.bbox(), ProjectFilter::ROAD | ProjectFilter::INTER)
                .filter_map(|project| {
                    let object = match project {
                        ProjectKind::Road(id) => NetworkObjectID::Road(id),
                        ProjectKind::Intersection(id) => NetworkObjectID::Intersection(id),
                        _ => return None,
                    };
                    let dark = street(&map, object) == Some(key)
                        && map
                            .electricity
                            .net_id(object)
                            .is_some_and(|network| power.blackout(network));
                    dark.then_some(object)
                })
                .collect();
            if page.is_empty() {
                if self.0.contains_key(&key) {
                    Arc::make_mut(&mut self.0).remove(&key);
                }
            } else {
                Arc::make_mut(&mut self.0).insert(key, Arc::new(page));
            }
        }
    }
}

impl MapSubscriber {
    pub fn render_snapshot(
        &self,
        sim: &Simulation,
        full: bool,
        changes: &BTreeMap<SubscriberChunkID, UpdateType>,
    ) -> RenderMap {
        let mut inner = self.inner.lock().unwrap();
        let mut snapshot = sim.map().render_snapshot();
        if let Some(windows) = inner.windows.as_mut().filter(|_| !full) {
            windows.refresh(sim, changes);
            snapshot.occupancy = windows.clone();
        } else {
            snapshot = snapshot.with_occupancy(window_occupancy(sim));
            inner.windows = Some(snapshot.occupancy.clone());
        }
        match inner.dark_roads.as_mut().filter(|_| !full) {
            Some(dark) => dark.refresh(sim, changes),
            None => inner.dark_roads = Some(DarkRoads::capture(sim)),
        }
        snapshot.dark_roads = inner.dark_roads.clone().unwrap_or_default();
        snapshot
    }
}

impl MapSubscribers {
    /// Stage the lamps again where a network differs from the last capture.
    /// Like the windows, lamps never advance geometry.
    pub(crate) fn dispatch_lamps(&self, map: &Map, networks: &[(&ElectricityNetwork, bool)]) {
        for sub in self.subscribers.lock().unwrap().iter_mut() {
            let inner = sub.inner.lock().unwrap();
            let Some(captured) = &inner.dark_roads else {
                continue;
            };
            if inner.cleared {
                continue;
            }
            let mut dirty = BTreeSet::new();
            for &(network, dark) in networks {
                if !dark && captured.0.is_empty() {
                    continue;
                }
                for &object in &network.objects {
                    if let Some(key) = street(map, object) {
                        if captured.contains(map, object) != dark {
                            dirty.insert(key);
                        }
                    }
                }
            }
            drop(inner);
            for key in dirty {
                sub.dispatch(UpdateType::Building, key);
            }
        }
    }

    /// Compare against the last capture, including after a network split or
    /// merge resets the power cache. Light changes never advance geometry.
    pub(crate) fn dispatch_windows(
        &self,
        map: &Map,
        candidates: &[BuildingID],
        level: impl Fn(&Building) -> f32,
    ) {
        for sub in self.subscribers.lock().unwrap().iter_mut() {
            let inner = sub.inner.lock().unwrap();
            let Some(windows) = &inner.windows else {
                continue;
            };
            if inner.cleared {
                continue;
            }
            let mut dirty = BTreeSet::new();
            for &id in candidates {
                let building = &map.buildings()[id];
                let key = chunk(building);
                if !dirty.contains(&key) && windows.get(map, id) != level(building) {
                    dirty.insert(key);
                }
            }
            drop(inner);
            for key in dirty {
                sub.dispatch(UpdateType::Building, key);
            }
        }
    }
}
