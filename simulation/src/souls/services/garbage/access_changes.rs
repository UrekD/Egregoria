use super::*;
use crate::map::IntersectionID;
use prototypes::Tick;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub(crate) enum AccessDependency {
    Frontage(RoadID),
    Lane(LaneID),
    Junction(IntersectionID),
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub(super) struct AccessChanges {
    pub(super) revision: u64,
    #[serde(deserialize_with = "decode_changes")]
    pending: BTreeMap<AccessDependency, Option<BuildingID>>,
}

fn decode_changes<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<AccessDependency, Option<BuildingID>>, D::Error> {
    // Removed lanes and roads can still have pending visits.
    decode_unique_map(d, DecodeLimits::current().input_bytes)
}

#[derive(Default)]
pub(super) struct AccessIndex {
    by_dependency: BTreeMap<AccessDependency, BTreeSet<BuildingID>>,
    by_depot: BTreeMap<BuildingID, BTreeSet<AccessDependency>>,
}

impl AccessChanges {
    pub(super) fn note(&mut self, index: &AccessIndex, keys: &BTreeSet<AccessDependency>) {
        if !keys.is_empty() {
            self.revision = self.revision.wrapping_add(1);
        }
        for &key in keys {
            if index.by_dependency.contains_key(&key) {
                self.pending.insert(key, None);
            }
        }
    }

    pub(super) fn is_empty(&self) -> bool {
        self.revision == 0 && self.pending.is_empty()
    }

    pub(super) fn has_pending(&self) -> bool {
        !self.pending.is_empty()
    }

    pub(super) fn pending(&self, dependency: AccessDependency, site: BuildingID) -> bool {
        self.pending
            .get(&dependency)
            .is_some_and(|after| Some(site) > *after)
    }

    pub(super) fn depot_pending(&self, index: &AccessIndex, site: BuildingID) -> bool {
        !self.pending.is_empty()
            && index.by_depot.get(&site).is_some_and(|dependencies| {
                dependencies
                    .iter()
                    .any(|&dependency| self.pending(dependency, site))
            })
    }
}

impl AccessIndex {
    pub(super) fn refresh(&mut self, site: BuildingID, depot: Option<&GarbageDepot>) {
        let next: BTreeSet<_> = depot
            .into_iter()
            .flat_map(|depot| &depot.bays)
            .flat_map(|bay| {
                std::iter::once(AccessDependency::Frontage(bay.apron.road)).chain(
                    bay.trip
                        .iter()
                        .flat_map(|trip| trip.driving_legs())
                        .flat_map(DriveLeg::dependencies),
                )
            })
            .collect();
        let previous = self.by_depot.remove(&site).unwrap_or_default();
        for dependency in previous.difference(&next) {
            let sites = self.by_dependency.get_mut(dependency).unwrap();
            sites.remove(&site);
            if sites.is_empty() {
                self.by_dependency.remove(dependency);
            }
        }
        for &dependency in next.difference(&previous) {
            self.by_dependency
                .entry(dependency)
                .or_default()
                .insert(site);
        }
        if !next.is_empty() {
            self.by_depot.insert(site, next);
        }
    }
}

pub(crate) fn reconcile_access(sim: &mut Simulation) {
    if sim.map().changed_garbage_access.is_empty()
        && sim.read::<GarbageFleet>().access_changes.pending.is_empty()
    {
        return;
    }
    let changes = std::mem::take(&mut sim.map_mut().changed_garbage_access);
    let now = elapsed_ticks(sim);
    with_state(sim, |sim, fleet, waste| {
        fleet.access_changes.note(&fleet.access_index, &changes);
        let mut checked = BTreeSet::new();
        while let Some((&dependency, &after)) = fleet.access_changes.pending.first_key_value() {
            if !super::super::fire::take_reconcile_step(sim, Tick(now)) {
                break;
            }
            let site = fleet
                .access_index
                .by_dependency
                .get(&dependency)
                .and_then(|sites| {
                    sites
                        .range((after.map_or(Unbounded, Excluded), Unbounded))
                        .next()
                        .copied()
                });
            let Some(site) = site else {
                fleet.access_changes.pending.remove(&dependency);
                continue;
            };
            // A single edit can touch several lanes and turns on a route.
            // Reconcile all pending changes for each depot reached in this pass.
            if checked.insert(site) {
                reconcile_depot(sim, fleet, waste, site, now);
            }
            fleet.access_changes.pending.insert(dependency, Some(site));
        }
    });
}

fn reconcile_depot(
    sim: &mut Simulation,
    fleet: &mut GarbageFleet,
    waste: &mut WasteBook,
    site: BuildingID,
    now: u64,
) {
    #[cfg(test)]
    tests::RECONCILED.with(|count| count.set(count.get() + 1));
    let map = sim.map();
    let changes = &fleet.access_changes;
    let depot = fleet.depots.get_mut(&site).unwrap();
    for (index, bay) in depot.bays.iter_mut().enumerate() {
        let mut moved = false;
        if changes.pending(AccessDependency::Frontage(bay.apron.road), site) {
            let previous = (bay.apron.departure, bay.apron.arrival);
            if !super::super::fire::reanchor_idle_apron(&map, site, &mut bay.apron) {
                let door = map.get(site).unwrap().door_pos;
                drop(map);
                disable_depot(sim, fleet, waste, site, door, now);
                return;
            }
            moved = previous != (bay.apron.departure, bay.apron.arrival);
        }
        let Some(trip) = bay.trip.as_mut() else {
            continue;
        };
        if moved
            || trip
                .driving_legs()
                .any(|leg| leg.dependencies().any(|key| changes.pending(key, site)))
        {
            trip.movement_deadline = now + MOTION_TIMEOUT;
            begin_recovery(
                sim,
                waste,
                trip,
                owner(site, index as u8, Some(trip.serial)),
                now,
            );
        }
    }
    fleet.access_index.refresh(site, Some(depot));
}
