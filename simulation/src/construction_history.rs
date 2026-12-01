use crate::economy::{BudgetCategory, Government};
use crate::map::building_parking::ParkingLayout;
use crate::map::{
    BuildingID, BuildingKind, IntersectionID, LaneID, Map, ParkingSpotID, ProjectFilter,
    ProjectKind, RoadID, TraverseKind, ZoneCell, ZoneCellCoord, ZoneGrid,
};
use crate::map_dynamic::{BuildingInfos, Itinerary, ItineraryTarget, ParkingManagement, Transit};
use crate::souls::demolition::{demolition_quote, SiteRemnant, SiteRemnants};
use crate::souls::residence::{self, Residence, Residences};
use crate::souls::service_access::FireApronPreview;
use crate::souls::service_dispatch::{self, FireFleet};
use crate::transportation::DrivewayTraffic;
use crate::world_command::{Rejection, WorldCommand};
use crate::Simulation;
use common::saveload::{Bincode, Encoder};
use geom::{Vec2, Vec3, AABB};
use prototypes::Money;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const HISTORY_BATCHES: usize = 24;
const HISTORY_BYTES: usize = 128 * 1024 * 1024;

#[derive(Default)]
pub(crate) struct ConstructionHistory {
    undo: VecDeque<Entry>,
    redo: Vec<Entry>,
    retained: usize,
    barrier: Option<Rejection>,
    pub(crate) session_started: bool,
}

impl ConstructionHistory {
    pub(crate) fn reset(&mut self) {
        *self = Self {
            session_started: true,
            ..Self::default()
        };
    }

    pub(crate) fn invalidate(&mut self, reason: Rejection) {
        self.undo.clear();
        self.redo.clear();
        self.retained = 0;
        self.barrier = Some(reason);
    }

    pub(crate) fn record(&mut self, batch: Entry) {
        self.retained -= self.redo.drain(..).map(|entry| entry.bytes).sum::<usize>();
        if batch.bytes > HISTORY_BYTES {
            self.invalidate(Rejection::ConstructionHistoryLimit);
            return;
        }
        self.retained += batch.bytes;
        self.undo.push_back(batch);
        while self.undo.len() > HISTORY_BATCHES || self.retained > HISTORY_BYTES {
            self.retained -= self.undo.pop_front().unwrap().bytes;
        }
    }

    pub(crate) fn step(sim: &mut Simulation, redo: bool) -> Result<(), Rejection> {
        let history = &mut sim.construction_history;
        let batch = if redo {
            history.redo.pop()
        } else {
            history.undo.pop_back()
        };
        let empty = if redo {
            Rejection::NoConstructionHistory
        } else {
            history.barrier.unwrap_or(Rejection::NoConstructionHistory)
        };
        let mut batch = batch.ok_or(empty)?;
        let result = batch.apply(sim, redo);
        if redo == result.is_ok() {
            sim.construction_history.undo.push_back(batch);
        } else {
            sim.construction_history.redo.push(batch);
        }
        result
    }
}

#[derive(Default)]
struct Sites {
    parking: BTreeMap<BuildingID, (ParkingLayout, bool)>,
    aprons: BTreeMap<BuildingID, FireApronPreview>,
    remnants: BTreeMap<BuildingID, SiteRemnant>,
    residences: BTreeMap<BuildingID, Residence>,
}

impl Sites {
    fn capture(sim: &Simulation) -> Self {
        Self {
            parking: sim
                .read::<DrivewayTraffic>()
                .properties
                .construction_layouts()
                .map(|(id, (layout, open))| (id, (layout.clone(), open)))
                .collect(),
            aprons: sim
                .read::<FireFleet>()
                .construction_aprons()
                .map(|(id, apron)| (id, apron.clone()))
                .collect(),
            remnants: sim.read::<SiteRemnants>().construction_sites().clone(),
            residences: sim.read::<Residences>().by_building.clone(),
        }
    }

    fn keep(&mut self, ids: &BTreeSet<BuildingID>) {
        self.parking.retain(|id, _| ids.contains(id));
        self.aprons.retain(|id, _| ids.contains(id));
        self.remnants.retain(|id, _| ids.contains(id));
        self.residences.retain(|id, _| ids.contains(id));
    }
}

struct GeometryFrame {
    map: Map,
    sites: Sites,
    in_use: BTreeSet<BuildingID>,
}

impl GeometryFrame {
    fn capture(sim: &Simulation) -> Self {
        let map = sim.map();
        let infos = sim.read::<BuildingInfos>();
        let fire = sim.read::<FireFleet>();
        let parking = sim.read::<DrivewayTraffic>();
        let in_use = map
            .buildings()
            .keys()
            .filter(|&id| {
                infos.get(id).is_some_and(|info| {
                    info.owner.is_some() || !info.residents.is_empty() || !info.inside.is_empty()
                }) || parking.properties.busy(id)
                    || fire.construction_busy(id)
            })
            .collect();
        Self {
            map: map.construction_snapshot(),
            sites: Sites::capture(sim),
            in_use,
        }
    }

    fn finish(mut self, mut after: Self, entry: &mut Entry) -> Result<(), Rejection> {
        entry.lifecycle_sites = differing(
            self.map.buildings().keys(),
            after.map.buildings().keys(),
            |id| self.map.get(id).map(|site| site.kind) != after.map.get(id).map(|site| site.kind),
        );
        let mut sites = entry.lifecycle_sites.clone();
        let (before_sites, after_sites) = (&self.sites, &after.sites);
        sites.extend(map_changes(&before_sites.parking, &after_sites.parking));
        sites.extend(map_changes(&before_sites.remnants, &after_sites.remnants));
        sites.extend(map_changes(
            &before_sites.residences,
            &after_sites.residences,
        ));
        sites.extend(differing(
            before_sites.aprons.keys().copied(),
            after_sites.aprons.keys().copied(),
            |id| !same_record(before_sites.aprons.get(&id), after_sites.aprons.get(&id)),
        ));
        if sites
            .iter()
            .any(|id| self.in_use.contains(id) || after.in_use.contains(id))
        {
            return Err(Rejection::ConstructionSiteInUse);
        }
        self.sites.keep(&sites);
        after.sites.keep(&sites);
        if !self.map.same_construction(&after.map) {
            let change = GeometryChange::new(self.map, after.map);
            entry.bytes = entry.bytes.saturating_add(change.bytes);
            entry.map = Some(change);
        }
        entry.bytes = entry.bytes.saturating_add(sites.len().saturating_mul(4096));
        entry.site_ids = sites;
        entry.sites = [self.sites, after.sites];
        Ok(())
    }
}

pub(crate) struct Frame {
    geometry: Option<GeometryFrame>,
    zones: Option<ZoneGrid>,
    money: Money,
}

impl Frame {
    pub(crate) fn capture(sim: &Simulation, zones: bool, geometry: bool) -> Self {
        Self {
            geometry: geometry.then(|| GeometryFrame::capture(sim)),
            zones: zones.then(|| sim.read::<ZoneGrid>().clone()),
            money: sim.read::<Government>().money,
        }
    }

    pub(crate) fn finish(
        self,
        sim: &Simulation,
        zone_debit: i128,
    ) -> Result<Option<Entry>, Rejection> {
        let zones = match self.zones {
            Some(before) => {
                let current = sim.read::<ZoneGrid>();
                let map = sim.map();
                let (old, new) = (before.cells(), current.cells());
                map_changes(old, new)
                    .into_iter()
                    .map(|cell| ZoneChange {
                        cell,
                        states: [old.get(&cell).copied(), new.get(&cell).copied()],
                        sites: zone_sites(&map, cell),
                    })
                    .collect()
            }
            None => Vec::new(),
        };
        let spent =
            i128::from(self.money.inner()) - i128::from(sim.read::<Government>().money.inner());
        let spent = i64::try_from(spent).map_err(|_| Rejection::CostOverflow)?;
        let mut entry = Entry {
            map: None,
            bytes: zones.len().saturating_mul(128),
            zones,
            site_ids: BTreeSet::new(),
            lifecycle_sites: BTreeSet::new(),
            sites: Default::default(),
            spent: Money::new_inner(spent),
            zone_debit,
        };
        if let Some(before) = self.geometry {
            before.finish(GeometryFrame::capture(sim), &mut entry)?;
        }
        Ok(
            (entry.map.is_some() || !entry.zones.is_empty() || !entry.site_ids.is_empty())
                .then_some(entry),
        )
    }
}

fn map_changes<K: Ord + Copy, V: PartialEq>(
    before: &BTreeMap<K, V>,
    after: &BTreeMap<K, V>,
) -> BTreeSet<K> {
    differing(before.keys().copied(), after.keys().copied(), |key| {
        before.get(&key) != after.get(&key)
    })
}

fn differing<K: Ord>(
    before: impl Iterator<Item = K>,
    after: impl Iterator<Item = K>,
    mut pred: impl FnMut(K) -> bool,
) -> BTreeSet<K>
where
    K: Copy,
{
    before.chain(after).filter(|&key| pred(key)).collect()
}

fn same_record<T: Serialize>(a: Option<&T>, b: Option<&T>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => {
            std::ptr::eq(a, b) || Bincode::encode(a).unwrap() == Bincode::encode(b).unwrap()
        }
        (None, None) => true,
        _ => false,
    }
}

struct GeometryChange {
    maps: [Map; 2],
    roads: BTreeSet<RoadID>,
    lanes: BTreeSet<LaneID>,
    junctions: BTreeSet<IntersectionID>,
    spots: BTreeSet<ParkingSpotID>,
    trees: bool,
    bytes: usize,
}

impl GeometryChange {
    fn new(before: Map, after: Map) -> Self {
        let lanes = differing(before.lanes.keys(), after.lanes.keys(), |id| {
            !same_record(before.get(id), after.get(id))
        });
        let junctions = differing(
            before.intersections.keys(),
            after.intersections.keys(),
            |id| {
                !same_record(before.get(id), after.get(id))
                    || before.junction_rules(id) != after.junction_rules(id)
            },
        );
        let roads = lanes
            .iter()
            .filter_map(|&id| {
                before
                    .lanes
                    .get(id)
                    .or_else(|| after.lanes.get(id))
                    .map(|lane| lane.parent)
            })
            .collect();
        let spots = if before.parking.revision() == after.parking.revision() {
            BTreeSet::new()
        } else {
            differing(
                before.parking.all_spots().map(|(id, _)| id),
                after.parking.all_spots().map(|(id, _)| id),
                |id| !same_record(before.parking.get(id), after.parking.get(id)),
            )
        };
        let trees = before.construction_changed_trees(&after);
        let bytes = before
            .construction_size()
            .saturating_add(after.construction_size());
        Self {
            maps: [before, after],
            roads,
            lanes,
            junctions,
            spots,
            trees,
            bytes,
        }
    }

    fn topology(&self) -> bool {
        !self.lanes.is_empty() || !self.junctions.is_empty()
    }

    fn path_changed(&self, path: TraverseKind) -> bool {
        match path {
            TraverseKind::Lane(lane) => self.lanes.contains(&lane),
            TraverseKind::Turn(turn) => {
                self.junctions.contains(&turn.parent)
                    || self.lanes.contains(&turn.src)
                    || self.lanes.contains(&turn.dst)
            }
        }
    }

    fn route_changed(&self, itinerary: &Itinerary) -> bool {
        matches!(itinerary.target(), Some(ItineraryTarget::DirectedLane(lane, _)) if self.lanes.contains(&lane))
            || itinerary
                .get_travers()
                .is_some_and(|path| self.path_changed(path.kind))
            || itinerary.get_route().is_some_and(|route| {
                route
                    .reversed_route
                    .iter()
                    .any(|path| self.path_changed(path.kind))
            })
    }

    fn check(&self, sim: &Simulation, from: usize) -> Result<(), Rejection> {
        let map = sim.map();
        if !map.same_construction(&self.maps[from]) {
            return Err(Rejection::ConstructionChanged);
        }
        if !self.topology() {
            return Ok(());
        }
        // Proof driveways are runtime fixtures with their own lane anchors.
        let driveways = sim.read::<DrivewayTraffic>();
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        if driveways.proof_site_count() != 0
            || !driveways
                .protected_motion_roads(&map, &mut work)
                .map_err(|_| Rejection::RoadWorkLimit)?
                .is_disjoint(&self.roads)
            || self.roads.iter().any(|&road| map.active_service_road(road))
            || sim
                .read::<FireFleet>()
                .construction_route_in_use(|path| self.path_changed(path))
        {
            return Err(Rejection::ConstructionTrafficInUse);
        }
        let transit = sim.read::<Transit>();
        if transit.stops.keys().any(|id| {
            transit
                .stored_stop_lane(id)
                .is_some_and(|(lane, _)| self.lanes.contains(&lane))
        }) {
            return Err(Rejection::ConstructionTrafficInUse);
        }

        let world = sim.world();
        let on_edited_road = |position: Vec3, width| {
            self.roads.iter().filter_map(|id| map.get(*id)).any(|road| {
                road.interfaced_points()
                    .project(position)
                    .is_close(position, 0.5 * (road.width + width))
            })
        };
        let busy = world.vehicles.values().any(|actor| {
            self.route_changed(&actor.it)
                || actor.collider.is_some()
                    && actor.it.get_travers().is_none()
                    && on_edited_road(actor.trans.pos, actor.vehicle.kind.width())
        }) || world
            .humans
            .values()
            .any(|actor| self.route_changed(&actor.it))
            || world
                .trains
                .values()
                .any(|actor| self.route_changed(&actor.it));
        if busy {
            return Err(Rejection::ConstructionTrafficInUse);
        }
        Ok(())
    }
}

struct ZoneChange {
    cell: ZoneCellCoord,
    states: [Option<ZoneCell>; 2],
    sites: BTreeSet<BuildingID>,
}

fn zone_sites(map: &Map, cell: ZoneCellCoord) -> BTreeSet<BuildingID> {
    let area = AABB::centered(
        crate::map::zonegrid::cell_center(cell),
        Vec2::splat(crate::map::ZONE_CELL_SIZE),
    );
    map.spatial_map()
        .query(area, ProjectFilter::BUILDING)
        .filter_map(|object| {
            if let ProjectKind::Building(id) = object {
                Some(id)
            } else {
                None
            }
        })
        .collect()
}

pub(crate) struct Entry {
    map: Option<GeometryChange>,
    zones: Vec<ZoneChange>,
    site_ids: BTreeSet<BuildingID>,
    lifecycle_sites: BTreeSet<BuildingID>,
    sites: [Sites; 2],
    spent: Money,
    zone_debit: i128,
    bytes: usize,
}

fn check_vacant_site(sim: &Simulation, id: BuildingID) -> Result<(), Rejection> {
    if sim.read::<BuildingInfos>().get(id).is_some_and(|info| {
        info.owner.is_some() || !info.residents.is_empty() || !info.inside.is_empty()
    }) || sim.read::<DrivewayTraffic>().properties.busy(id)
        || sim.read::<FireFleet>().construction_busy(id)
        || service_dispatch::clearance_blocked(sim, id)
        || crate::souls::events::fire_incident(sim, id).is_some()
    {
        return Err(Rejection::ConstructionSiteInUse);
    }
    Ok(())
}

impl Entry {
    fn apply(&mut self, sim: &mut Simulation, redo: bool) -> Result<(), Rejection> {
        let (from, to) = if redo { (0, 1) } else { (1, 0) };
        let mut debit = if redo {
            i128::from(self.spent.inner())
        } else {
            // Recover a zone refund when putting back the removed zone. Ordinary
            // construction has no refund on bulldozing.
            -self.zone_debit
        };
        for &id in &self.site_ids {
            check_vacant_site(sim, id)?;
        }
        if !self.lifecycle_sites.is_empty()
            && crate::souls::lifecycle::site_references_in_use(sim, |id| {
                self.lifecycle_sites.contains(&id)
            })
        {
            return Err(Rejection::ConstructionSiteInUse);
        }
        if let Some(change) = &self.map {
            change.check(sim, from)?;
            if !redo {
                for &id in &self.lifecycle_sites {
                    if change.maps[to].get(id).is_none()
                        && change.maps[from].get(id).is_some_and(|site| {
                            !matches!(
                                site.kind,
                                BuildingKind::ParkingGarage(_)
                                    | BuildingKind::ParkingLot { .. }
                                    | BuildingKind::SiteRemnant
                            )
                        })
                    {
                        debit += i128::from(demolition_quote(sim, id)?.quote.price.inner());
                    }
                }
            }
        }
        {
            let map = sim.map();
            let zoning = sim.read::<ZoneGrid>();
            for change in &self.zones {
                if zoning.cells().get(&change.cell).copied() != change.states[from]
                    || (self.map.is_none() && zone_sites(&map, change.cell) != change.sites)
                    || (change.states[to].is_some()
                        && map
                            .environment()
                            .is_water(crate::map::zonegrid::cell_center(change.cell)))
                {
                    return Err(Rejection::ConstructionChanged);
                }
            }
        }
        self.check_site_resources(sim, from, to)?;
        let cost =
            WorldCommand::affordable_cost(sim, i64::try_from(debit).ok().map(Money::new_inner))?;

        {
            let mut traffic = sim.write::<DrivewayTraffic>();
            let mut parking = sim.write::<ParkingManagement>();
            for &id in &self.site_ids {
                if self.sites[from].parking.get(&id) != self.sites[to].parking.get(&id) {
                    traffic.properties.remove_empty(id, &mut parking);
                }
            }
        }
        let changed_aprons = differing(
            self.sites[from].aprons.keys().copied(),
            self.sites[to].aprons.keys().copied(),
            |id| {
                !same_record(
                    self.sites[from].aprons.get(&id),
                    self.sites[to].aprons.get(&id),
                )
            },
        );
        for &id in self.sites[from].aprons.keys() {
            if changed_aprons.contains(&id) {
                service_dispatch::release_station(sim, id);
            }
        }

        if let Some(change) = &self.map {
            sim.map_mut().restore_construction(
                &change.maps[to],
                &change.maps[from],
                change.trees,
                change.topology(),
            );
        }
        sim.zone_grid_mut().restore_construction(
            self.zones
                .iter()
                .map(|change| (change.cell, change.states[to])),
        );
        for &id in &self.lifecycle_sites {
            sim.write::<BuildingInfos>().remove(id);
            residence::on_building_removed(sim, id);
            if sim
                .map()
                .get(id)
                .is_some_and(|site| site.kind != BuildingKind::SiteRemnant)
            {
                sim.write::<BuildingInfos>().insert(id);
                if let Some(&home) = self.sites[to].residences.get(&id) {
                    sim.write::<Residences>().insert(id, home);
                }
            }
        }

        let now = crate::souls::events::elapsed_tick(sim);
        let mut remnants = sim.write::<SiteRemnants>();
        for &id in &self.site_ids {
            let remnant = self.sites[to].remnants.get(&id).copied();
            if self.sites[from].remnants.get(&id).copied() != remnant {
                if let Some(restored) = remnants.restore_construction_site(id, remnant, now) {
                    self.sites[to].remnants.insert(id, restored);
                }
            }
        }
        drop(remnants);

        {
            let mut traffic = sim.write::<DrivewayTraffic>();
            let mut parking = sim.write::<ParkingManagement>();
            for (&id, (layout, open)) in &self.sites[to].parking {
                if self.sites[from].parking.get(&id) != self.sites[to].parking.get(&id) {
                    traffic.properties.install(id, layout.clone(), &mut parking);
                    traffic.properties.set_open(id, *open);
                }
            }
        }
        for (&id, apron) in &self.sites[to].aprons {
            if changed_aprons.contains(&id) {
                service_dispatch::commission(sim, id, apron.clone());
            }
        }
        WorldCommand::charge_construction(sim, cost, BudgetCategory::Construction);
        Ok(())
    }

    fn check_site_resources(
        &self,
        sim: &Simulation,
        from: usize,
        to: usize,
    ) -> Result<(), Rejection> {
        let traffic = sim.read::<DrivewayTraffic>();
        let fleet = sim.read::<FireFleet>();
        let remnants = sim.read::<SiteRemnants>();
        let mut current = Sites::default();
        for (id, (layout, open)) in traffic.properties.construction_layouts() {
            if self.site_ids.contains(&id) {
                current.parking.insert(id, (layout.clone(), open));
            }
        }
        for (id, apron) in fleet.construction_aprons() {
            if self.site_ids.contains(&id) {
                current.aprons.insert(id, apron.clone());
            }
        }
        let expected = &self.sites[from];
        if expected.parking != current.parking
            || expected.aprons.len() != current.aprons.len()
            || expected
                .aprons
                .iter()
                .any(|(id, apron)| !same_record(Some(apron), current.aprons.get(id)))
            || self
                .site_ids
                .iter()
                .any(|id| remnants.construction_sites().get(id) != expected.remnants.get(id))
        {
            return Err(Rejection::ConstructionChanged);
        }
        let curb_released: BTreeSet<_> = expected
            .aprons
            .iter()
            .filter(|&(id, apron)| !same_record(Some(apron), self.sites[to].aprons.get(id)))
            .flat_map(|(_, apron)| apron.parking_displacements.iter().copied())
            .collect();
        let parking = sim.read::<ParkingManagement>();
        let reserved = |spot| !curb_released.contains(&spot) && !parking.is_unreserved(spot);
        if self
            .map
            .as_ref()
            .is_some_and(|map| map.spots.iter().copied().any(reserved))
            || self.sites[to]
                .parking
                .values()
                .any(|(layout, _)| layout.masks().iter().copied().any(reserved))
            || self.sites[to]
                .aprons
                .iter()
                .filter(|&(id, apron)| !same_record(expected.aprons.get(id), Some(apron)))
                .any(|(_, apron)| {
                    apron.parking_displacements.iter().copied().any(|spot| {
                        reserved(spot)
                            || (parking.is_masked(spot)
                                && !expected
                                    .parking
                                    .values()
                                    .any(|(layout, _)| layout.masks().contains(&spot)))
                    })
                })
        {
            return Err(Rejection::ConstructionTrafficInUse);
        }
        Ok(())
    }
}
