//! Window levels belong to the render subscriber. A pinned map can outlive
//! subsequent power changes, so both the chunk index and its pages are shared.
use super::{CanonicalPosition, MapSubscriber, MapSubscribers, SubscriberChunkID, UpdateType};
use crate::map::{Building, BuildingID, Map, ProjectFilter, RenderMap};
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
        snapshot
    }
}

impl MapSubscribers {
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
