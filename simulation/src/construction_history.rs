use crate::economy::{BudgetCategory, Government};
use crate::map::building_parking::ParkingLayout;
use crate::map::districts::{DCell, DistrictID, DistrictState, Districts, PreparedPaint};
use crate::map::{
    same_record, BuildingID, BuildingKind, IntersectionID, LaneID, Map, MapPatch, ProjectFilter,
    ProjectKind, RecordPatch, RemovedProps, RemovedSet, RoadID, SubscriberChunkID, TraverseKind,
    UpdateType, ZoneCell, ZoneCellCoord, ZoneGrid,
};
use crate::map_dynamic::{BuildingInfos, Itinerary, ItineraryTarget, ParkingManagement, Transit};
use crate::services::fire::{check_construction_aprons, restore_station_aprons};
use crate::souls::demolition::{demolition_quote, SiteRemnant, SiteRemnants};
use crate::souls::residence::{self, ResidenceState, Residences};
use crate::souls::service_access::FireApronPreview;
use crate::souls::service_dispatch::{self, FireFleet};
use crate::transportation::DrivewayTraffic;
use crate::world_command::{CommandOutcomes, Rejection, WorldCommand};
use crate::Simulation;
use geom::{Vec2, Vec3, AABB};
use prototypes::Money;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

const HISTORY_BATCHES: usize = 24;
const HISTORY_BYTES: usize = 128 * 1024 * 1024;

#[derive(Default)]
pub(crate) struct ConstructionHistory {
    undo: VecDeque<Result<Entry, Rejection>>,
    redo: Vec<Entry>,
    retained: usize,
    pub(crate) session_started: bool,
}

impl ConstructionHistory {
    #[cfg(test)]
    pub(crate) fn retained_bytes(&self) -> usize {
        self.retained
    }

    pub(crate) fn reset(&mut self) {
        *self = Self {
            session_started: true,
            ..Self::default()
        };
    }

    pub(crate) fn invalidate_chunks(&mut self, chunks: &BTreeSet<SubscriberChunkID>) {
        let block = |entry: &mut Entry| {
            if chunks.iter().any(|chunk| entry.affects(chunk.bbox())) {
                entry.changed = true;
            }
        };
        for entry in self.undo.iter_mut().filter_map(|entry| entry.as_mut().ok()) {
            block(entry);
        }
        for entry in &mut self.redo {
            block(entry);
        }
    }

    pub(crate) fn record(&mut self, batch: Result<Entry, Rejection>) {
        self.retained -= self.redo.drain(..).map(|entry| entry.bytes).sum::<usize>();
        let batch = batch.and_then(|entry| {
            if entry.bytes > HISTORY_BYTES {
                Err(Rejection::ConstructionHistoryLimit)
            } else {
                Ok(entry)
            }
        });
        self.retained += batch.as_ref().map_or(0, |entry| entry.bytes);
        self.undo.push_back(batch);
        while self.undo.len() > HISTORY_BATCHES || self.retained > HISTORY_BYTES {
            let removed = self.undo.pop_front().unwrap();
            self.retained -= removed.as_ref().map_or(0, |entry| entry.bytes);
        }
    }

    pub(crate) fn flush(
        &mut self,
        pending: &mut Entry,
        rejection: &mut Option<Rejection>,
        changed_chunks: &BTreeSet<SubscriberChunkID>,
    ) {
        if let Some(reason) = rejection.take() {
            *pending = Entry::default();
            self.record(Err(reason));
        } else if !pending.is_empty() {
            pending.measure_retained_bytes();
            self.record(Ok(std::mem::take(pending)));
            self.invalidate_chunks(changed_chunks);
        }
    }

    // A stroke is already rasterized, authorized and affordable. Save only
    // changed cells. A pending removal reads as empty and must stay removed.
    pub(crate) fn prepare_stroke(
        districts: &Districts,
        target: Option<DistrictID>,
        paint: &PreparedPaint,
    ) -> Option<Box<Entry>> {
        let mut entry = Entry::default();
        for &cell in &paint.cells {
            let before = districts
                .cells
                .get(&cell)
                .copied()
                .filter(|id| districts.defs[id].state == DistrictState::Active);
            if before != target {
                entry.stroke.0.insert(cell, [before, target]);
            }
        }
        if entry.stroke.0.is_empty() {
            return None;
        }
        entry.spent = i128::from(paint.cost.inner());
        entry.bytes = entry.stroke.bytes();
        Some(Box::new(entry))
    }

    pub(crate) fn step(sim: &mut Simulation, redo: bool) -> Result<(), Rejection> {
        let history = &mut sim.construction_history;
        let batch = if redo {
            history.redo.pop()
        } else {
            // Report the earlier irreversible edit once. Older independent edits
            // remain eligible and still have to pass their own live guards.
            history.undo.pop_back().transpose()?
        };
        let mut batch = batch.ok_or(Rejection::NoConstructionHistory)?;
        if batch.changed {
            sim.construction_history.retained -= batch.bytes;
            return Err(Rejection::ConstructionChanged);
        }
        let result = batch.apply(sim, redo);
        if !batch.stroke.0.is_empty() && result == Err(Rejection::ConstructionChanged) {
            // District IDs are never reused. Don't strand older undo entries.
            sim.construction_history.retained -= batch.bytes;
        } else if redo == result.is_ok() {
            sim.construction_history.undo.push_back(Ok(batch));
        } else {
            sim.construction_history.redo.push(batch);
        }
        result
    }
}

#[derive(Default)]
struct SiteFrame {
    removed: Option<BuildingID>,
    remnant: Option<SiteRemnant>,
    residence: Option<ResidenceState>,
    busy: Option<Rejection>,
}

impl SiteFrame {
    fn capture(sim: &Simulation, removed: Option<BuildingID>) -> Self {
        Self {
            removed,
            remnant: removed.and_then(|id| {
                sim.read::<SiteRemnants>()
                    .construction_sites()
                    .get(&id)
                    .copied()
            }),
            residence: removed
                .and_then(|id| sim.read::<Residences>().construction_state(id)),
            busy: removed.and_then(|id| check_vacant_site(sim, id).err()),
        }
    }
}

pub(crate) struct Frame {
    geometry: Option<SiteFrame>,
    /// The removed props before a prop edit or a building removal.
    props: BTreeMap<BuildingID, Option<RemovedSet>>,
    cleared_homes: BTreeMap<BuildingID, ResidenceState>,
    zones: Vec<(ZoneCellCoord, Option<ZoneCell>)>,
    money: Money,
}

impl Frame {
    pub(crate) fn capture(sim: &Simulation, command: &WorldCommand) -> Self {
        let zones = if let WorldCommand::ZonePaint { area, .. } = command {
            let bounds = sim.map().environment().bounds();
            let zoning = sim.read::<ZoneGrid>();
            ZoneGrid::bounded_paint_cells(area, bounds)
                .unwrap_or_default()
                .into_iter()
                .map(|cell| (cell, zoning.cells().get(&cell).copied()))
                .collect()
        } else {
            Vec::new()
        };
        let removed = match *command {
            WorldCommand::MapRemoveBuilding(id)
            | WorldCommand::MapStartDemolition { site: id, .. } => Some(id),
            _ => None,
        };
        let prop_site = match *command {
            WorldCommand::RemoveProp { building, .. } | WorldCommand::RestoreProps { building } => {
                Some(building)
            }
            _ => removed,
        };
        let props = prop_site.map(|id| (id, sim.read::<RemovedProps>().set_of(id).cloned()));
        Self {
            props: props.into_iter().collect(),
            cleared_homes: BTreeMap::new(),
            geometry: (!matches!(
                command,
                WorldCommand::ZonePaint { .. }
                    | WorldCommand::RemoveProp { .. }
                    | WorldCommand::RestoreProps { .. }
            ))
            .then(|| {
                sim.map_mut().begin_construction_recording();
                sim.write::<DrivewayTraffic>()
                    .properties
                    .begin_construction_history();
                sim.write::<FireFleet>().begin_construction_history();
                SiteFrame::capture(sim, removed)
            }),
            zones,
            money: sim.read::<Government>().money,
        }
    }

    /// Capture only the sites selected by the authoritative prepared edit.
    /// The map journal already tracks their structures and lot origins.
    pub(crate) fn capture_clearance(&mut self, sim: &Simulation, sites: &BTreeSet<BuildingID>) {
        if sites.is_empty() {
            return;
        }
        let homes = sim.read::<Residences>();
        let props = sim.read::<RemovedProps>();
        for &site in sites {
            if let Some(home) = homes.construction_state(site) {
                self.cleared_homes.insert(site, home);
            }
            self.props.insert(site, props.set_of(site).cloned());
        }
    }

    pub(crate) fn finish(
        self,
        sim: &Simulation,
        command: &WorldCommand,
        batch: &mut Entry,
    ) -> Result<(), Rejection> {
        let mut next = Entry::default();
        if !self.zones.is_empty() {
            let current = sim.read::<ZoneGrid>();
            let map = sim.map();
            for (cell, before) in self.zones {
                let after = current.cells().get(&cell).copied();
                if before != after {
                    next.zones.0.insert(cell, [before, after]);
                    next.zone_sites.insert(cell, zone_sites(&map, cell));
                }
            }
        }
        if let Some(sites) = self.geometry {
            next.map = sim.map_mut().finish_construction_recording();
            next.parking = sim
                .write::<DrivewayTraffic>()
                .properties
                .finish_construction_history();
            next.aprons = sim.write::<FireFleet>().finish_construction_history();
            if sim.read::<CommandOutcomes>().has_irreversible_clearance() {
                return Err(Rejection::ConstructionSiteInUse);
            }
            if let WorldCommand::MoveBuilding { building, .. } = *command {
                if next.map.buildings.0.contains_key(&building) {
                    next.moved_sites.insert(building);
                }
            }
            if let Some(id) = sites.removed {
                let remnant = sim
                    .read::<SiteRemnants>()
                    .construction_sites()
                    .get(&id)
                    .copied();
                if sites.remnant != remnant {
                    next.remnants.0.insert(id, [sites.remnant, remnant]);
                }
                if next.lifecycle_sites().contains(&id) || next.remnants.0.contains_key(&id) {
                    if let Some(reason) = sites.busy {
                        return Err(reason);
                    }
                }
            }
            let homes = sim.read::<Residences>();
            for id in next.lifecycle_sites() {
                let old = sites
                    .removed
                    .filter(|&removed| removed == id)
                    .and(sites.residence)
                    .or_else(|| self.cleared_homes.get(&id).copied());
                let new = homes.construction_state(id);
                if old != new {
                    next.residences.0.insert(id, [old, new]);
                }
            }
        }
        for (building, before) in self.props {
            let props = sim.read::<RemovedProps>();
            let after = props.set_of(building);
            if !same_record(before.as_ref(), after) {
                next.props.0.insert(building, [before, after.cloned()]);
            }
        }
        if next.is_empty() {
            return Ok(());
        }
        next.spent =
            i128::from(self.money.inner()) - i128::from(sim.read::<Government>().money.inner());
        if matches!(command, WorldCommand::UpdateZone { .. }) {
            next.zone_debit = next.spent;
        }
        batch.merge(next)
    }
}

struct AffectedTraffic {
    roads: BTreeSet<RoadID>,
    lanes: BTreeSet<LaneID>,
    junctions: BTreeSet<IntersectionID>,
}

impl AffectedTraffic {
    fn new(map: &MapPatch) -> Self {
        let mut roads = BTreeSet::new();
        for lanes in map.lanes.0.values() {
            roads.extend(lanes.iter().flatten().map(|lane| lane.parent));
        }
        let junctions: BTreeSet<_> = map.junction_keys().collect();
        for intersections in map.junctions.0.values() {
            roads.extend(
                intersections
                    .iter()
                    .flatten()
                    .flat_map(|junction| junction.roads.iter().copied()),
            );
        }
        Self {
            roads,
            lanes: map.lanes.0.keys().copied().collect(),
            junctions,
        }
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

    fn check(&self, sim: &Simulation) -> Result<(), Rejection> {
        let map = sim.map();
        if self.lanes.is_empty() && self.junctions.is_empty() {
            return Ok(());
        }
        // Proof driveways are runtime fixtures with their own lane anchors.
        let driveways = sim.read::<DrivewayTraffic>();
        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        if !driveways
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

        let reservations = sim.read::<crate::transportation::train::TrainReservations>();
        if reservations
            .reservations
            .keys()
            .any(|id| self.junctions.contains(id))
            || reservations
                .localisations
                .iter()
                .any(|(&path, trains)| !trains.is_empty() && self.path_changed(path))
        {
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

#[derive(Default)]
pub(crate) struct Entry {
    map: MapPatch,
    stroke: RecordPatch<DCell, DistrictID>,
    zones: RecordPatch<ZoneCellCoord, ZoneCell>,
    zone_sites: BTreeMap<ZoneCellCoord, BTreeSet<BuildingID>>,
    parking: RecordPatch<BuildingID, (ParkingLayout, bool)>,
    aprons: RecordPatch<BuildingID, Vec<FireApronPreview>>,
    remnants: RecordPatch<BuildingID, SiteRemnant>,
    residences: RecordPatch<BuildingID, ResidenceState>,
    props: RecordPatch<BuildingID, RemovedSet>,
    moved_sites: BTreeSet<BuildingID>,
    spent: i128,
    zone_debit: i128,
    bytes: usize,
    changed: bool,
}

pub(crate) fn check_vacant_site(sim: &Simulation, id: BuildingID) -> Result<(), Rejection> {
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
    pub(crate) fn affects(&self, area: AABB) -> bool {
        self.map.affects(area)
            || self
                .zones
                .0
                .keys()
                .any(|&cell| area.contains(crate::map::zonegrid::cell_center(cell)))
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.map.is_empty()
            && self.zones.0.is_empty()
            && self.parking.0.is_empty()
            && self.aprons.0.is_empty()
            && self.remnants.0.is_empty()
            && self.residences.0.is_empty()
            && self.props.0.is_empty()
    }

    pub(crate) fn measure_retained_bytes(&mut self) {
        self.bytes = self.map.bytes()
            + self.zones.bytes()
            + self.parking.bytes()
            + self.aprons.bytes()
            + self.remnants.bytes()
            + self.residences.bytes()
            + self.props.bytes()
            + self
                .zone_sites
                .values()
                .map(|ids| 64 + ids.len() * 16)
                .sum::<usize>();
    }

    fn lifecycle_sites(&self) -> BTreeSet<BuildingID> {
        self.map
            .buildings
            .0
            .iter()
            .filter_map(|(&id, sides)| {
                let kinds = sides
                    .each_ref()
                    .map(|site| site.as_ref().map(|site| site.kind));
                (kinds[0] != kinds[1]).then_some(id)
            })
            .collect()
    }

    fn merge(&mut self, next: Self) -> Result<(), Rejection> {
        self.map.merge(next.map)?;
        self.zones.merge(next.zones)?;
        self.zone_sites.extend(next.zone_sites);
        self.zone_sites
            .retain(|cell, _| self.zones.0.contains_key(cell));
        self.parking.merge(next.parking)?;
        self.aprons.merge(next.aprons)?;
        self.remnants.merge(next.remnants)?;
        self.residences.merge(next.residences)?;
        self.props.merge(next.props)?;
        self.moved_sites.extend(next.moved_sites);
        self.spent += next.spent;
        self.zone_debit += next.zone_debit;
        Ok(())
    }

    fn apply(&mut self, sim: &mut Simulation, redo: bool) -> Result<(), Rejection> {
        let (from, to) = if redo { (0, 1) } else { (1, 0) };
        if !self.stroke.0.is_empty() {
            let districts = sim.read::<Districts>();
            for (cell, sides) in &self.stroke.0 {
                if districts.cells.get(cell).copied() != sides[from]
                    || sides.iter().flatten().any(|id| {
                        districts
                            .defs
                            .get(id)
                            .is_none_or(|d| d.state != DistrictState::Active)
                    })
                {
                    return Err(Rejection::ConstructionChanged);
                }
            }
            drop(districts);
            let debit = if redo { self.spent } else { -self.spent };
            let cost = WorldCommand::affordable_cost(
                sim,
                i64::try_from(debit).ok().map(Money::new_inner),
            )?;
            sim.write::<Districts>()
                .restore_stroke(self.stroke.0.iter().map(|(&cell, sides)| (cell, sides[to])));
            WorldCommand::charge_construction(sim, cost, BudgetCategory::Construction);
            return Ok(());
        }
        {
            let removed = sim.read::<RemovedProps>();
            let map = sim.map();
            if !self.props.matches(from, |id| removed.set_of(id))
                || self.props.0.keys().any(|&id| {
                    // A geometry patch can add, remove, or close the same building.
                    let expected_live = self
                        .map
                        .buildings
                        .0
                        .get(&id)
                        .is_none_or(|sides| sides[from].is_some());
                    map.get(id).is_some() != expected_live
                })
            {
                return Err(Rejection::ConstructionChanged);
            }
        }
        let mut debit = if redo { self.spent } else { -self.zone_debit };
        let lifecycle_sites = self.lifecycle_sites();
        let moved: BTreeSet<_> = self
            .moved_sites
            .iter()
            .copied()
            .filter(|id| {
                self.map.buildings.0.get(id).is_some_and(|sides| {
                    sides[0]
                        .as_ref()
                        .zip(sides[1].as_ref())
                        .is_some_and(|(old, new)| old.kind == new.kind)
                })
            })
            .collect();
        for &id in &moved {
            crate::souls::lifecycle::check_site_move(sim, id)?;
            if self
                .parking
                .0
                .get(&id)
                .is_some_and(|sides| sides[to].is_none())
                && sim.read::<DrivewayTraffic>().properties.busy(id)
            {
                return Err(Rejection::ConstructionSiteInUse);
            }
        }
        let site_ids: BTreeSet<_> = lifecycle_sites
            .iter()
            .chain(self.parking.0.keys())
            .chain(self.remnants.0.keys())
            .chain(self.residences.0.keys())
            .copied()
            .collect();
        for id in site_ids.difference(&moved) {
            check_vacant_site(sim, *id)?;
        }
        for id in self.aprons.0.keys().filter(|&id| !site_ids.contains(id)) {
            crate::souls::lifecycle::check_site_move(sim, *id)?;
        }
        if !lifecycle_sites.is_empty()
            && crate::souls::lifecycle::site_references_in_use(sim, |id| {
                lifecycle_sites.contains(&id)
            })
        {
            return Err(Rejection::ConstructionSiteInUse);
        }
        AffectedTraffic::new(&self.map).check(sim)?;
        if !redo {
            for &id in &moved {
                if self.map.buildings.0[&id][from]
                    .as_ref()
                    .unwrap()
                    .kind
                    .as_goods_company()
                    .is_some()
                {
                    debit += i128::from(demolition_quote(sim, id)?.quote.price.inner());
                }
            }
            for id in &lifecycle_sites {
                let sides = &self.map.buildings.0[id];
                if sides[to].is_none()
                    && sides[from].as_ref().is_some_and(|site| {
                        !matches!(
                            site.kind,
                            BuildingKind::ParkingGarage(_)
                                | BuildingKind::ParkingLot { .. }
                                | BuildingKind::SiteRemnant
                        )
                    })
                {
                    debit += i128::from(demolition_quote(sim, *id)?.quote.price.inner());
                }
            }
        }
        {
            let map = sim.map();
            let zoning = sim.read::<ZoneGrid>();
            if !self.zones.matches(from, |cell| zoning.cells().get(&cell)) {
                return Err(Rejection::ConstructionChanged);
            }
            for (&cell, sides) in &self.zones.0 {
                let unrelated = |id: &BuildingID| !self.map.buildings.0.contains_key(id);
                let live_sites = zone_sites(&map, cell);
                if live_sites
                    .iter()
                    .filter(|id| unrelated(id))
                    .ne(self.zone_sites[&cell].iter().filter(|id| unrelated(id)))
                    || (sides[to].is_some()
                        && map
                            .environment()
                            .is_water(crate::map::zonegrid::cell_center(cell)))
                {
                    return Err(Rejection::ConstructionChanged);
                }
            }
        }
        let parking_open = self.check_site_resources(sim, from, to)?;
        let cost =
            WorldCommand::affordable_cost(sim, i64::try_from(debit).ok().map(Money::new_inner))?;
        let prepared = self.map.prepare(&sim.map(), from, to)?;

        {
            let mut traffic = sim.write::<DrivewayTraffic>();
            let mut parking = sim.write::<ParkingManagement>();
            for (&id, sides) in &self.parking.0 {
                if !moved.contains(&id) || sides[to].is_none() {
                    traffic.properties.remove_empty(id, &mut parking);
                }
            }
        }
        for (&id, sides) in &self.aprons.0 {
            if let Some(apron) = &sides[from] {
                if !lifecycle_sites.contains(&id) && sides[to].is_some() {
                    service_dispatch::release_apron_claims(sim, id, apron);
                } else {
                    service_dispatch::release_station(sim, id);
                }
            }
        }

        self.map.apply(&mut sim.map_mut(), prepared, from, to);
        if !self.map.spots.0.is_empty() {
            sim.world.parking_validation = Default::default();
        }
        for (&id, sides) in &self.parking.0 {
            if let Some((layout, _)) = &sides[to] {
                sim.map_mut().update_history_parking_geometry(id, layout);
            }
        }
        sim.zone_grid_mut()
            .restore_construction(self.zones.0.iter().map(|(&cell, sides)| (cell, sides[to])));
        if !self.zones.0.is_empty() {
            // Render-only: the committed-yard vote follows the restored cells,
            // so undo and redo must dirty the yard plates under them.
            let chunks = crate::map::chunks_covering(self.zones.0.iter().map(|(&cell, _)| {
                AABB::centered(
                    crate::map::zonegrid::cell_center(cell),
                    Vec2::splat(crate::map::ZONE_CELL_SIZE),
                )
            }));
            sim.map_mut()
                .subscribers
                .dispatch_chunks(UpdateType::Yard, chunks.into_iter());
        }
        for &id in &lifecycle_sites {
            sim.write::<BuildingInfos>().remove(id);
            let map = sim.map();
            if let Some(site) = map
                .get(id)
                .filter(|site| site.kind != BuildingKind::SiteRemnant)
            {
                let mut infos = sim.write::<BuildingInfos>();
                infos.insert(id);
                if site.has_residential_use() {
                    infos.register_home(id, site.door_pos.xy());
                }
                if site.is_mixed_use() {
                    infos.mark_business_address(id);
                }
            }
        }
        for (&id, sides) in &self.residences.0 {
            residence::on_building_removed(sim, id);
            if let Some(home) = sides[to] {
                sim.write::<Residences>().restore_construction(id, home);
            }
        }

        let now = crate::souls::events::elapsed_tick(sim);
        let mut remnants = sim.write::<SiteRemnants>();
        for (&id, sides) in &mut self.remnants.0 {
            sides[to] = remnants.restore_construction_site(id, sides[to], now);
        }
        drop(remnants);

        {
            let mut traffic = sim.write::<DrivewayTraffic>();
            let mut parking = sim.write::<ParkingManagement>();
            for (&id, sides) in self.parking.0.iter().filter(|(id, _)| !moved.contains(id)) {
                if let Some((layout, open)) = &sides[to] {
                    traffic.properties.install(id, layout.clone(), &mut parking);
                    traffic
                        .properties
                        .set_open(id, parking_open.get(&id).copied().unwrap_or(*open));
                }
            }
        }
        for &id in &moved {
            if let Some((layout, _)) = self.parking.0.get(&id).and_then(|sides| sides[to].as_ref())
            {
                crate::souls::lifecycle::relocate_garage(sim, id, layout.clone());
            }
            crate::souls::lifecycle::reanchor_moved_site(sim, id);
        }
        for (&id, sides) in &self.aprons.0 {
            if let Some(apron) = &sides[to] {
                restore_station_aprons(sim, id, apron.clone());
            }
        }
        {
            // Apply after the site lifecycle updates, which can clear its removed props.
            let mut removed = sim.write::<RemovedProps>();
            for (&id, sides) in &self.props.0 {
                removed.replace(id, sides[to].clone());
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
    ) -> Result<BTreeMap<BuildingID, bool>, Rejection> {
        let traffic = sim.read::<DrivewayTraffic>();
        let fleet = sim.read::<FireFleet>();
        let remnants = sim.read::<SiteRemnants>();
        let residences = sim.read::<Residences>();
        let mut preserve_open = BTreeMap::new();
        for (&id, sides) in &self.parking.0 {
            match (
                traffic.properties.construction_layout(id),
                &sides[from],
                &sides[to],
            ) {
                (Some((live, open)), Some((expected, was_open)), target) if live == expected => {
                    if target
                        .as_ref()
                        .is_some_and(|(_, next_open)| next_open == was_open)
                    {
                        preserve_open.insert(id, open);
                    } else if open != *was_open {
                        return Err(Rejection::ConstructionChanged);
                    }
                }
                (None, None, _) => {}
                _ => return Err(Rejection::ConstructionChanged),
            }
        }
        if self.aprons.0.iter().any(|(&id, sides)| {
            !same_record(sides[from].as_ref(), fleet.construction_apron(id).as_ref())
        }) || !self
                .remnants
                .matches(from, |id| remnants.construction_sites().get(&id))
            // Hourly checks can advance independently of the structure.
            || self.residences.0.iter().any(|(&id, sides)| {
                sides[from].and_then(|state| state.home) != residences.by_building.get(&id).copied()
            })
        {
            return Err(Rejection::ConstructionChanged);
        }
        let curb_released: BTreeSet<_> = self
            .aprons
            .0
            .values()
            .filter_map(|sides| sides[from].as_ref())
            .flatten()
            .flat_map(|apron| apron.parking_displacements.iter().copied())
            .collect();
        let masks_released: BTreeSet<_> = self
            .parking
            .0
            .values()
            .filter_map(|sides| sides[from].as_ref())
            .flat_map(|(layout, _)| layout.masks().iter().copied())
            .collect();
        let parking = sim.read::<ParkingManagement>();
        let reserved = |spot| !curb_released.contains(&spot) && !parking.is_unreserved(spot);
        if self.map.spots.0.keys().copied().any(|spot| {
            reserved(spot) || (parking.is_masked(spot) && !masks_released.contains(&spot))
        }) || self
            .parking
            .0
            .values()
            .filter_map(|sides| sides[to].as_ref())
            .any(|(layout, _)| layout.masks().iter().copied().any(reserved))
            || self
                .aprons
                .0
                .values()
                .filter_map(|sides| sides[to].as_ref())
                .flatten()
                .any(|apron| {
                    apron.parking_displacements.iter().copied().any(|spot| {
                        reserved(spot)
                            || (parking.is_masked(spot) && !masks_released.contains(&spot))
                    })
                })
        {
            return Err(Rejection::ConstructionTrafficInUse);
        }
        check_construction_aprons(sim, &self.aprons, to)?;
        Ok(preserve_open)
    }
}
