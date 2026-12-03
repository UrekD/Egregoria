use super::*;
use crate::map::{CanonicalPosition, ParkingSpot, SubscriberChunkID, Tree};
use crate::world_command::Rejection;
use common::saveload::{Bincode, Encoder};
use serde::de::DeserializeOwned;
use std::io::{self, Write};

fn record_bytes(value: &impl Serialize) -> Vec<u8> {
    let mut bytes = Vec::new();
    Bincode::encode_writer(value, &mut bytes).expect("construction record serializes");
    bytes
}

pub(crate) fn same_record<T: Serialize>(a: Option<&T>, b: Option<&T>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => std::ptr::eq(a, b) || record_bytes(a) == record_bytes(b),
        (None, None) => true,
        _ => false,
    }
}

pub(crate) struct RecordPatch<K, V>(pub(crate) BTreeMap<K, [Option<V>; 2]>);
impl<K: Ord + Copy, V: Clone> RecordPatch<K, V> {
    fn ordered(&self, from: usize, to: usize) -> BTreeMap<K, [Option<V>; 2]> {
        self.0.iter().map(|(&id, sides)| (id, [sides[from].clone(), sides[to].clone()])).collect()
    }
}


impl<K, V> Default for RecordPatch<K, V> {
    fn default() -> Self {
        Self(BTreeMap::new())
    }
}

impl<K: Ord + Copy, V: Clone + Serialize> RecordPatch<K, V> {
    pub(crate) fn from_before<'a>(
        before: BTreeMap<K, Option<V>>,
        read: impl Fn(K) -> Option<&'a V>,
    ) -> Self
    where
        V: 'a,
    {
        Self(
            before
                .into_iter()
                .filter_map(|(id, before)| {
                    let after = read(id);
                    (!same_record(before.as_ref(), after)).then(|| (id, [before, after.cloned()]))
                })
                .collect(),
        )
    }

    pub(crate) fn merge(&mut self, next: Self) -> Result<(), Rejection> {
        use std::collections::btree_map::Entry;
        for (id, [before, after]) in next.0 {
            match self.0.entry(id) {
                Entry::Vacant(slot) => {
                    slot.insert([before, after]);
                }
                Entry::Occupied(mut slot) => {
                    let first = slot.get_mut();
                    if !same_record(first[1].as_ref(), before.as_ref()) {
                        return Err(Rejection::ConstructionChanged);
                    }
                    if same_record(first[0].as_ref(), after.as_ref()) {
                        slot.remove();
                    } else {
                        first[1] = after;
                    }
                }
            }
        }
        Ok(())
    }

    pub(crate) fn matches<'a>(&self, from: usize, read: impl Fn(K) -> Option<&'a V>) -> bool
    where
        V: 'a,
    {
        self.0
            .iter()
            .all(|(&id, states)| same_record(states[from].as_ref(), read(id)))
    }

    pub(crate) fn bytes(&self) -> usize {
        struct Count(usize);
        impl Write for Count {
            fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
                self.0 = self.0.saturating_add(bytes.len());
                Ok(bytes.len())
            }

            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        // Include inline record sizes and space for variable-length fields.
        let mut size = Count(
            self.0
                .len()
                .saturating_mul(64 + std::mem::size_of::<[Option<V>; 2]>()),
        );
        for value in self.0.values().flat_map(|sides| sides.iter().flatten()) {
            Bincode::encode_writer(value, &mut size).expect("construction record serializes");
        }
        size.0
    }

    fn set_map(&self, map: &mut BTreeMap<K, V>, to: usize) {
        for (&id, states) in &self.0 {
            if let Some(value) = &states[to] {
                map.insert(id, value.clone());
            } else {
                map.remove(&id);
            }
        }
    }
}

impl Map {
    pub(crate) fn begin_construction_observation(&mut self) {
        let subscriber = self
            .construction_subscriber
            .get_or_insert_with(|| self.subscribers.subscribe(UpdateType::all()));
        subscriber.take_cleared();
        let _ = subscriber.take_updated_chunks();
    }

    pub(crate) fn construction_updates(&self) -> impl Iterator<Item = SubscriberChunkID> {
        self.construction_subscriber
            .as_ref()
            .unwrap()
            .clone()
            .take_updated_chunks()
    }

    pub(crate) fn update_history_parking_geometry(
        &mut self,
        id: BuildingID,
        layout: &crate::map::building_parking::ParkingLayout,
    ) {
        if let Some(pad) = self.surface_lot_footprint(id) {
            self.install_surface_geometry(id, layout.surface_geometry(pad));
        }
        if let Some(building) = self.buildings.get(id) {
            self.subscribers.dispatch(UpdateType::Building, building);
        }
    }

    // Each store records the first write to a key. The live spatial index stays
    // unpinned and supplies overlap checks once the command has committed.
    pub(crate) fn begin_construction_recording(&mut self) {
        self.construction_journal = Some(MapJournal::default());
        self.roads.begin();
        self.lanes.begin();
        self.intersections.begin();
        self.buildings.begin();
        self.lots.begin();
        self.parking.begin_construction_recording();
    }

    pub(crate) fn finish_construction_recording(&mut self) -> MapPatch {
        let journal = self.construction_journal.take().unwrap();
        let mut surface_ids = RecordPatch::default();
        let mut surface_sites = RecordPatch::default();
        for (id, before) in journal.surface_sites {
            let after = SurfaceSite::get(self, id);
            if same_record(before.as_ref(), after.as_ref()) {
                continue;
            }
            let old = before.as_ref().map(|site| site.lot);
            let new = after.as_ref().map(|site| site.lot);
            if old != new {
                if let Some(old) = old {
                    surface_ids.0.insert(old, [Some(id), None]);
                }
                if let Some(new) = new {
                    surface_ids.0.insert(new, [None, Some(id)]);
                }
            }
            surface_sites.0.insert(id, [before, after]);
        }
        let (spots, lane_spots) = self.parking.finish_construction_recording();
        let trees = RecordPatch(
            journal
                .trees
                .into_iter()
                .map(|tree| (tree_position(tree.pos), [Some(tree), None]))
                .collect(),
        );
        let mut patch = MapPatch {
            roads: self.roads.finish(),
            lanes: self.lanes.finish(),
            junctions: self.intersections.finish(),
            buildings: self.buildings.finish(),
            lots: self.lots.finish(),
            spots,
            lane_spots,
            origins: RecordPatch::from_before(journal.origins, |id| self.lot_origins.get(&id)),
            rules: RecordPatch::from_before(journal.rules, |id| self.junction_rules.get(&id)),
            no_frontage: RecordPatch::from_before(journal.no_frontage, |id| {
                self.no_frontage.get(&id).map(|_| &())
            }),
            ruins: RecordPatch::from_before(journal.ruins, |id| self.ruins.get(&id).map(|_| &())),
            train_stations: RecordPatch(
                journal
                    .train_stations
                    .into_iter()
                    .filter_map(|(id, before)| {
                        let after = self
                            .external_train_stations
                            .iter()
                            .position(|&site| site == id);
                        (before != after).then_some((id, [before, after]))
                    })
                    .collect(),
            ),
            surface_ids,
            surface_sites,
            trees,
            overlaps: BTreeMap::new(),
        };
        patch.capture_overlaps(self);
        patch
    }

    pub(super) fn record_surface_site(&mut self, id: BuildingID) {
        if self
            .construction_journal
            .as_ref()
            .is_some_and(|journal| !journal.surface_sites.contains_key(&id))
        {
            let before = SurfaceSite::get(self, id);
            self.construction_journal
                .as_mut()
                .unwrap()
                .surface_sites
                .insert(id, before);
        }
    }

    pub(super) fn record_train_station(&mut self, id: BuildingID) {
        if let Some(journal) = &mut self.construction_journal {
            journal.train_stations.entry(id).or_insert_with(|| {
                self.external_train_stations
                    .iter()
                    .position(|&site| site == id)
            });
        }
    }
}

#[derive(Default)]
pub(in crate::map) struct MapJournal {
    pub(super) origins: BTreeMap<BuildingID, Option<LotOrigin>>,
    pub(super) rules: BTreeMap<IntersectionID, Option<JunctionRules>>,
    pub(super) no_frontage: BTreeMap<RoadID, Option<()>>,
    pub(super) ruins: BTreeMap<BuildingID, Option<()>>,
    pub(super) trees: Vec<Tree>,
    surface_sites: BTreeMap<BuildingID, Option<SurfaceSite>>,
    train_stations: BTreeMap<BuildingID, Option<usize>>,
}

/// Shared with renderer snapshots. A construction journal stores records by ID
/// and never takes another reference to the shared slot map.
pub(crate) struct ConstructionStore<K: Key, V> {
    live: SharedGeometry<HopSlotMap<K, V>>,
    before: Option<BTreeMap<K, Option<V>>>,
}

impl<K: Key, V> Default for ConstructionStore<K, V> {
    fn default() -> Self {
        HopSlotMap::with_key().into()
    }
}

impl<K: Key, V> From<HopSlotMap<K, V>> for ConstructionStore<K, V> {
    fn from(live: HopSlotMap<K, V>) -> Self {
        Self {
            live: live.into(),
            before: None,
        }
    }
}

impl<K: Key, V: Serialize> Serialize for ConstructionStore<K, V> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.live.serialize(serializer)
    }
}

impl<K: Key, V: Clone> Clone for ConstructionStore<K, V> {
    fn clone(&self) -> Self {
        Self {
            live: self.live.clone(),
            before: None,
        }
    }
}

impl<K: Key, V> Deref for ConstructionStore<K, V> {
    type Target = HopSlotMap<K, V>;

    fn deref(&self) -> &Self::Target {
        &self.live
    }
}

impl<K: Key, V: Clone> DerefMut for ConstructionStore<K, V> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        debug_assert!(
            self.before.is_none(),
            "bulk mutation requires recording its keys"
        );
        &mut self.live
    }
}

impl<K: Key, V: Clone> std::ops::Index<K> for ConstructionStore<K, V> {
    type Output = V;

    fn index(&self, id: K) -> &V {
        &self.live[id]
    }
}

impl<K: Key, V: Clone> std::ops::IndexMut<K> for ConstructionStore<K, V> {
    fn index_mut(&mut self, id: K) -> &mut V {
        self.record(id);
        &mut self.live[id]
    }
}

impl<K: Key, V: Clone> ConstructionStore<K, V> {
    fn begin(&mut self) {
        self.before = Some(BTreeMap::new());
    }

    fn finish(&mut self) -> RecordPatch<K, V>
    where
        V: Serialize,
    {
        RecordPatch::from_before(self.before.take().unwrap(), |id| self.live.get(id))
    }

    fn record(&mut self, id: K) {
        if let Some(before) = &mut self.before {
            before
                .entry(id)
                .or_insert_with(|| self.live.get(id).cloned());
        }
    }

    pub(crate) fn get_mut(&mut self, id: K) -> Option<&mut V> {
        self.record(id);
        self.live.get_mut(id)
    }

    pub(crate) fn remove(&mut self, id: K) -> Option<V> {
        self.record(id);
        self.live.remove(id)
    }

    pub(crate) fn insert_with_key(&mut self, create: impl FnOnce(K) -> V) -> K {
        let id = self.live.insert_with_key(create);
        self.record_inserted(id);
        id
    }

    pub(super) fn record_inserted(&mut self, id: K) {
        if let Some(before) = &mut self.before {
            before.entry(id).or_insert(None);
        }
    }

    // Existing geometry helpers operate on raw slot maps. The caller supplies
    // the existing records they may write and records newly allocated IDs.
    pub(in crate::map) fn edit(
        &mut self,
        ids: impl IntoIterator<Item = K>,
    ) -> &mut HopSlotMap<K, V> {
        if self.before.is_some() {
            for id in ids {
                self.record(id);
            }
        }
        &mut self.live
    }
}

type TreePosition = (u32, u32);

#[derive(Clone, Serialize)]
struct SurfaceSite {
    lot: ParkingLotID,
    origins: Option<SurfaceFrontageOrigins>,
    stalls: Option<SurfaceStalls>,
    #[serde(skip)]
    geometry: Option<crate::map::building_parking::SurfaceGeometry>,
    #[serde(skip)]
    footprint: Option<crate::map::building_parking::LotFootprint>,
}

impl SurfaceSite {
    fn get(map: &Map, id: BuildingID) -> Option<Self> {
        Some(Self {
            lot: *map.surface_lots.by_building.get(&id)?,
            origins: map.surface_lots.origins.get(&id).cloned(),
            stalls: map.surface_lots.stalls.get(&id).cloned(),
            geometry: map.surface_lots.geometry.get(&id).cloned(),
            footprint: map.surface_lots.footprints.get(&id).copied(),
        })
    }

    fn set(&self, map: &mut Map, building: BuildingID) {
        map.surface_lots.by_building.insert(building, self.lot);
        if let Some(origins) = &self.origins {
            map.surface_lots.origins.insert(building, origins.clone());
        }
        if let Some(stalls) = &self.stalls {
            map.surface_lots.stalls.insert(building, stalls.clone());
        }
        if let Some(geometry) = &self.geometry {
            map.install_surface_geometry(building, geometry.clone());
        } else if let Some(pad) = self.footprint {
            map.install_surface_footprint(building, pad);
        }
    }
}

#[derive(Default)]
pub(crate) struct MapPatch {
    pub(crate) roads: RecordPatch<RoadID, Road>,
    pub(crate) lanes: RecordPatch<LaneID, Lane>,
    pub(crate) junctions: RecordPatch<IntersectionID, Intersection>,
    pub(crate) buildings: RecordPatch<BuildingID, Building>,
    pub(crate) spots: RecordPatch<ParkingSpotID, ParkingSpot>,
    lots: RecordPatch<LotID, Lot>,
    lane_spots: RecordPatch<LaneID, Vec<ParkingSpotID>>,
    origins: RecordPatch<BuildingID, LotOrigin>,
    rules: RecordPatch<IntersectionID, JunctionRules>,
    no_frontage: RecordPatch<RoadID, ()>,
    ruins: RecordPatch<BuildingID, ()>,
    surface_sites: RecordPatch<BuildingID, SurfaceSite>,
    surface_ids: RecordPatch<ParkingLotID, BuildingID>,
    train_stations: RecordPatch<BuildingID, usize>,
    trees: RecordPatch<TreePosition, Tree>,
    overlaps: BTreeMap<(ProjectKind, usize), BTreeSet<ProjectKind>>,
}

impl MapPatch {
    fn capture_overlaps(&mut self, map: &Map) {
        self.overlaps = self
            .footprints()
            .map(|(id, side, shape)| {
                let allowed = map.spatial_map.query(&shape, ProjectFilter::ALL).collect();
                ((id, side), allowed)
            })
            .collect();
    }

    fn footprints(&self) -> impl Iterator<Item = (ProjectKind, usize, geom::ShapeEnum)> + '_ {
        fn for_patch<K, V: SpatialMapObject>(
            patch: &RecordPatch<K, V>,
        ) -> impl Iterator<Item = (ProjectKind, usize, geom::ShapeEnum)> + '_ {
            patch.0.values().flat_map(|sides| {
                let shapes = sides
                    .each_ref()
                    .map(|side| side.as_ref().map(SpatialMapObject::shape));
                let bounds = shapes
                    .each_ref()
                    .map(|shape| shape.as_ref().map(Shape::bbox));
                let moved = bounds[0] != bounds[1];
                sides
                    .iter()
                    .zip(shapes)
                    .enumerate()
                    .filter_map(move |(side, (record, shape))| {
                        moved.then_some((record.as_ref()?.kind(), side, shape?))
                    })
            })
        }
        for_patch(&self.roads)
            .chain(for_patch(&self.junctions))
            .chain(for_patch(&self.buildings))
            .chain(for_patch(&self.lots))
    }

    pub(crate) fn merge(&mut self, next: Self) -> Result<(), Rejection> {
        self.roads.merge(next.roads)?;
        self.lanes.merge(next.lanes)?;
        self.junctions.merge(next.junctions)?;
        self.buildings.merge(next.buildings)?;
        self.spots.merge(next.spots)?;
        self.lots.merge(next.lots)?;
        self.lane_spots.merge(next.lane_spots)?;
        self.origins.merge(next.origins)?;
        self.rules.merge(next.rules)?;
        self.no_frontage.merge(next.no_frontage)?;
        self.ruins.merge(next.ruins)?;
        self.surface_sites.merge(next.surface_sites)?;
        self.surface_ids.merge(next.surface_ids)?;
        self.train_stations.merge(next.train_stations)?;
        self.trees.merge(next.trees)?;
        for ((object, side), allowed) in next.overlaps {
            if side == 0 {
                self.overlaps.entry((object, side)).or_insert(allowed);
            } else {
                self.overlaps.insert((object, side), allowed);
            }
        }
        Ok(())
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.roads.0.is_empty()
            && self.lanes.0.is_empty()
            && self.junctions.0.is_empty()
            && self.buildings.0.is_empty()
            && self.spots.0.is_empty()
            && self.lots.0.is_empty()
            && self.lane_spots.0.is_empty()
            && self.origins.0.is_empty()
            && self.rules.0.is_empty()
            && self.no_frontage.0.is_empty()
            && self.ruins.0.is_empty()
            && self.surface_sites.0.is_empty()
            && self.surface_ids.0.is_empty()
            && self.train_stations.0.is_empty()
            && self.trees.0.is_empty()
    }

    pub(crate) fn bytes(&self) -> usize {
        self.roads.bytes()
            + self.lanes.bytes()
            + self.junctions.bytes()
            + self.buildings.bytes()
            + self.spots.bytes()
            + self.lots.bytes()
            + self.lane_spots.bytes()
            + self.origins.bytes()
            + self.rules.bytes()
            + self.no_frontage.bytes()
            + self.ruins.bytes()
            + self.surface_sites.bytes()
            + self.surface_ids.bytes()
            + self.train_stations.bytes()
            + self.trees.bytes()
            + self
                .overlaps
                .values()
                .map(|set| 64 + set.len() * 32)
                .sum::<usize>()
    }

    pub(crate) fn affects(&self, area: AABB) -> bool {
        fn intersects<K, V: SpatialMapObject>(patch: &RecordPatch<K, V>, area: AABB) -> bool {
            patch
                .0
                .values()
                .flat_map(|sides| sides.iter().flatten())
                .any(|object| {
                    let bounds = object
                        .cut_influence()
                        .unwrap_or_else(|| object.shape().bbox());
                    bounds.intersects(&area)
                })
        }
        intersects(&self.roads, area)
            || intersects(&self.junctions, area)
            || intersects(&self.buildings, area)
            || intersects(&self.lots, area)
            || self
                .trees
                .0
                .values()
                .flat_map(|sides| sides.iter().flatten())
                .any(|tree| area.contains(tree.pos))
    }

    pub(crate) fn junction_keys(&self) -> impl Iterator<Item = IntersectionID> + '_ {
        self.junctions.0.keys().chain(self.rules.0.keys()).copied()
    }

    fn frontage_changed(&self) -> bool {
        !self.no_frontage.0.is_empty()
            || self.roads.0.values().any(|sides| {
                let [before, after] = sides.each_ref().map(Option::as_ref);
                match (before, after) {
                    (Some(before), Some(after)) => {
                        before.points().as_slice() != after.points().as_slice()
                            || before.width != after.width
                            || before.has_sidewalks() != after.has_sidewalks()
                            || before.elevated_span() != after.elevated_span()
                    }
                    _ => true,
                }
            })
    }

    fn guard_mini_inverse(
        &self, map: &Map, from: usize, to: usize, work: &mut usize,
    ) -> Result<(), Rejection> {
        use crate::map::height_override::ConstructionCut;
        use crate::map::mini_roundabout::{
            guard_mini_deck, guard_mini_site, mini_candidates, same_approach,
            same_junction_geometry, same_lane_approach, same_road_geometry,
        };
        if !map.has_mini_roundabouts() {
            return Ok(());
        }
        let mut removed = BTreeSet::new();
        let mut added = Vec::new();
        let connection = Rejection::water_connection_error;
        for &id in self.rules.0.keys() {
            if map.has_mini(id) {
                return Err(connection(ConnectionError::MiniProtected(id)));
            }
        }
        for (&id, sides) in &self.junctions.0 {
            let old = sides[from].as_ref();
            let next = sides[to].as_ref();
            if map.has_mini(id) {
                if let Some((before, after)) = old.zip(next) {
                    if same_junction_geometry(before, after, work).map_err(connection)? {
                        continue;
                    }
                }
                return Err(connection(ConnectionError::MiniProtected(id)));
            }
            if old.zip(next).is_some_and(|(a, b)| a.pos == b.pos && a.radius == b.radius) {
                continue;
            }
            removed.extend(old.map(|_| ProjectKind::from(id)));
            if let Some(next) = next {
                for mini in mini_candidates(map, next.bcircle().bbox(), work).map_err(connection)? {
                    let before = &map.intersections[mini];
                    if (next.pos.z - before.pos.z).abs() < 3.0 && next.bcircle().intersects(&before.bcircle()) {
                        return Err(connection(ConnectionError::MiniProtected(mini)));
                    }
                }
                added.push(ConstructionCut::Junction(next));
            }
        }
        for (&id, sides) in &self.roads.0 {
            let old = sides[from].as_ref();
            let next = sides[to].as_ref();
            spend_water_work(work, 1 + sides.iter().flatten().map(|road| {
                road.points().len() + road.interfaced_points().len() + road.n_lanes()
            }).sum::<usize>()).map_err(|error| connection(error.into()))?;
            if old.zip(next).is_some_and(|(a, b)| same_road_geometry(a, b)
                && a.src == b.src && a.dst == b.dst && a.lanes_iter().eq(b.lanes_iter()))
            {
                continue;
            }
            let mut protected_arm = false;
            for joint in sides.iter().flatten().flat_map(|road| [road.src, road.dst]) {
                if map.has_mini(joint) {
                    protected_arm = true;
                    let (before, after) = old.zip(next).ok_or_else(|| {
                        connection(ConnectionError::MiniProtected(joint))
                    })?;
                    if before.src != after.src || before.dst != after.dst
                        || !before.lanes_iter().eq(after.lanes_iter())
                        || !same_approach(before, after, joint, joint, work).map_err(connection)?
                    {
                        return Err(connection(ConnectionError::MiniProtected(joint)));
                    }
                }
            }
            if !protected_arm {
                removed.extend(old.map(|_| ProjectKind::from(id)));
                if let Some(next) = next {
                    guard_mini_deck(map, next, None, work).map_err(connection)?;
                    added.push(ConstructionCut::Road(next));
                }
            }
        }
        for sides in self.lanes.0.values() {
            for joint in sides.iter().flatten().flat_map(|lane| [lane.src, lane.dst]) {
                if map.has_mini(joint) {
                    let (before, after) = sides[from].as_ref().zip(sides[to].as_ref())
                        .ok_or_else(|| connection(ConnectionError::MiniProtected(joint)))?;
                    if !same_lane_approach(map, before, after, joint, work).map_err(connection)? {
                        return Err(connection(ConnectionError::MiniProtected(joint)));
                    }
                    if after.kind == LaneKind::Parking {
                        map.check_mini_curb_spots(after, work).map_err(connection)?;
                    }
                }
            }
        }
        for (&id, sides) in &self.buildings.0 {
            for site in sides.iter().flatten() {
                guard_mini_site(map, &geom::Polygon(site.obb.corners.to_vec()), work)
                    .map_err(connection)?;
                if let Some(zone) = &site.zone {
                    guard_mini_site(map, &zone.poly, work).map_err(connection)?;
                }
            }
            removed.extend(sides[from].as_ref().map(|_| ProjectKind::Building(id)));
            added.extend(sides[to].as_ref().map(|b| ConstructionCut::Building(b.obb, b.height)));
        }
        map.authorize_projected_construction_cuts(&removed, &added, work)
            .map_err(|error| connection(error.into()))?;
        Ok(())
    }

    pub(crate) fn prepare(
        &self,
        map: &Map,
        from: usize,
        to: usize,
    ) -> Result<PreparedMapPatch, Rejection> {
        if !self.roads.matches(from, |id| map.get(id))
            || !self.lanes.matches(from, |id| map.get(id))
            || !self.junctions.matches(from, |id| map.get(id))
            || !self.buildings.matches(from, |id| map.get(id))
            || !self.lots.matches(from, |id| map.get(id))
            || !self.spots.matches(from, |id| map.parking.get(id))
            || !self
                .lane_spots
                .matches(from, |id| map.parking.lane_spots.get(id))
            || !self.origins.matches(from, |id| map.lot_origins.get(&id))
            || !self.rules.matches(from, |id| map.junction_rules.get(&id))
            || !self
                .no_frontage
                .matches(from, |id| map.no_frontage.get(&id).map(|_| &()))
            || !self
                .ruins
                .matches(from, |id| map.ruins.get(&id).map(|_| &()))
            || !self
                .surface_ids
                .matches(from, |id| map.surface_lots.ids.get(id))
            || self.surface_sites.0.iter().any(|(&id, sides)| {
                !same_record(sides[from].as_ref(), SurfaceSite::get(map, id).as_ref())
            })
            || self.trees.0.iter().any(|(&pos, sides)| {
                !same_record(
                    sides[from].as_ref(),
                    live_tree(map, pos).map(|(_, tree)| tree),
                )
            })
            || self.train_stations.0.iter().any(|(&id, sides)| {
                sides[from].is_some() != map.external_train_stations.contains(&id)
            })
        {
            return Err(Rejection::ConstructionChanged);
        }

        let changed = |object| match object {
            ProjectKind::Road(id) => self.roads.0.contains_key(&id),
            ProjectKind::Intersection(id) => self.junctions.0.contains_key(&id),
            ProjectKind::Building(id) => self.buildings.0.contains_key(&id),
            ProjectKind::Lot(id) => self.lots.0.contains_key(&id),
            ProjectKind::Ground => false,
        };
        for (id, side, shape) in self.footprints().filter(|(_, side, _)| *side == to) {
            let seen = self.overlaps.get(&(id, side));
            if map
                .spatial_map
                .query(&shape, ProjectFilter::ALL)
                .any(|object| {
                    !changed(object) && seen.is_none_or(|allowed| !allowed.contains(&object))
                })
            {
                return Err(Rejection::ConstructionChanged);
            }
        }

        let mut work = crate::map::MAX_WATER_BATCH_WORK;
        self.guard_mini_inverse(map, from, to, &mut work)?;
        if map.land_ownership.is_tiled() && self.frontage_changed() {
            // Reserve capacity against the live index before changing any of it.
            // Existing road IDs will have their old entries retired by the rebuild.
            let restored = self.roads.0.values().filter_map(|sides| {
                sides[from]
                    .is_none()
                    .then_some(sides[to].as_ref())
                    .flatten()
            });
            map.check_land_frontage_capacity(restored, &mut work)
                .map_err(Rejection::water_connection_error)?;
        }

        for road in self.roads.0.values().flatten().flatten() {
            spend_water_work(&mut work, 1 + road.points().len() + road.interfaced_points().len()
                + road.n_lanes() + road.connected_buildings.len())
                .map_err(|error| Rejection::water_connection_error(error.into()))?;
        }
        for lane in self.lanes.0.values().flatten().flatten() {
            spend_water_work(&mut work, 1 + lane.points.len())
                .map_err(|error| Rejection::water_connection_error(error.into()))?;
        }
        for joint in self.junctions.0.values().flatten().flatten() {
            spend_water_work(&mut work, 1 + joint.roads.len()
                + joint.raw_turns().map(|turn| 1 + turn.points.len()).sum::<usize>())
                .map_err(|error| Rejection::water_connection_error(error.into()))?;
        }
        spend_water_work(&mut work, self.buildings.0.len() + self.lots.0.len())
            .map_err(|error| Rejection::water_connection_error(error.into()))?;
        let geometry = crate::map::StaticTopologyProjection::exact(
            map,
            crate::map::TopologyIntent::Inverse,
            self.roads.ordered(from, to),
            self.lanes.ordered(from, to),
            self.junctions.ordered(from, to),
            self.buildings.0.keys().copied().map(ProjectKind::Building)
                .chain(self.lots.0.keys().copied().map(ProjectKind::Lot)).collect(),
        );

        Ok(PreparedMapPatch {
            geometry,
            roads: stage_hop(&map.roads, &self.roads, from, to)?,
            lanes: stage_hop(&map.lanes, &self.lanes, from, to)?,
            junctions: stage_hop(&map.intersections, &self.junctions, from, to)?,
            buildings: stage_hop(&map.buildings, &self.buildings, from, to)?,
            lots: stage_hop(&map.lots, &self.lots, from, to)?,
            spots: stage_basic(&map.parking.spots, &self.spots, from, to)?,
            surface_ids: stage_basic(&map.surface_lots.ids, &self.surface_ids, from, to)?,
        })
    }

    pub(crate) fn apply(&self, map: &mut Map, staged: PreparedMapPatch, from: usize, to: usize) {
        debug_assert!(staged.geometry.matches(map));
        for (&id, sides) in &self.lots.0 {
            if let Some(lot) = &sides[from] {
                map.untrack_road_lot(lot.parent, id);
            }
        }
        for (&id, sides) in &self.ruins.0 {
            if sides[from].is_some() {
                let center = map.buildings[id].obb.center();
                map.ruins.remove(&id);
                map.update_ruin_land_value(center, false);
            }
        }

        apply_hop(&mut map.roads, staged.roads, &self.roads, to);
        apply_hop(&mut map.lanes, staged.lanes, &self.lanes, to);
        apply_hop(
            &mut map.intersections,
            staged.junctions,
            &self.junctions,
            to,
        );
        apply_hop(&mut map.buildings, staged.buildings, &self.buildings, to);
        apply_hop(&mut map.lots, staged.lots, &self.lots, to);
        apply_basic(&mut map.parking.spots, staged.spots, &self.spots, to);
        apply_basic(
            &mut map.surface_lots.ids,
            staged.surface_ids,
            &self.surface_ids,
            to,
        );

        self.origins.set_map(&mut map.lot_origins, to);
        self.rules.set_map(&mut map.junction_rules, to);
        for &id in self.rules.0.keys() {
            if let Some(junction) = map.intersections.get_mut(id) {
                junction.apply_turn_mask(map.junction_rules.get(&id));
            }
        }
        for (&id, sides) in &self.no_frontage.0 {
            if sides[to].is_some() {
                map.no_frontage.insert(id);
            } else {
                map.no_frontage.remove(&id);
            }
        }
        // A replaced lane can reuse the same slot with a newer key. Remove all
        // current entries before restoring historical generations in the secondary map.
        for &id in self.lane_spots.0.keys() {
            map.parking.lane_spots.remove(id);
        }
        for (&id, sides) in &self.lane_spots.0 {
            if let Some(spots) = &sides[to] {
                map.parking.lane_spots.insert(id, spots.clone());
            }
        }
        for (&id, sides) in &self.surface_sites.0 {
            map.surface_lots.by_building.remove(&id);
            map.surface_lots.origins.remove(&id);
            map.surface_lots.stalls.remove(&id);
            map.surface_lots.geometry.remove(&id);
            map.surface_lots.footprints.remove(&id);
            if let Some(site) = &sides[to] {
                site.set(map, id);
            }
        }
        if !self.surface_sites.0.is_empty() {
            map.surface_lot_count = map.surface_lots.by_building.len();
            let stalls = map
                .surface_lots
                .stalls
                .values()
                .map(|stalls| stalls.0.len())
                .sum();
            assert!(map.parking.restore_surface_count(stalls));
        }

        for (&id, sides) in &self.ruins.0 {
            if sides[to].is_some() {
                let center = map.buildings[id].obb.center();
                map.ruins.insert(id);
                map.update_ruin_land_value(center, true);
            }
        }
        if !self.train_stations.0.is_empty() {
            map.external_train_stations
                .retain(|id| !self.train_stations.0.contains_key(id));
            let mut inserted: Vec<_> = self
                .train_stations
                .0
                .iter()
                .filter_map(|(&id, sides)| Some((sides[to]?, id)))
                .collect();
            inserted.sort_unstable();
            for (position, id) in inserted {
                map.external_train_stations
                    .insert(position.min(map.external_train_stations.len()), id);
            }
        }

        for (&id, sides) in &self.roads.0 {
            publish_geometry(
                map,
                id.into(),
                sides,
                from,
                to,
                UpdateType::Road | UpdateType::RoadSupport,
            );
        }
        for (&id, sides) in &self.junctions.0 {
            publish_geometry(
                map,
                id.into(),
                sides,
                from,
                to,
                UpdateType::Road | UpdateType::RoadSupport,
            );
            if sides[to].is_some() {
                map.spatial_map.set_additional_occupancy(id.into(), staged.geometry.support[&id][1]);
            }
        }
        for id in self.junction_keys() {
            let was_mini = map.has_mini(id);
            match map
                .get(id)
                .and_then(|junction| junction.roundabout_geometry())
            {
                Some(ring) if ring.is_mini() => {
                    map.roundabouts.remove(&id);
                    map.mini_roundabouts.insert(id);
                }
                Some(_) => {
                    map.mini_roundabouts.remove(&id);
                    map.roundabouts.insert(id);
                }
                None => {
                    map.mini_roundabouts.remove(&id);
                    map.roundabouts.remove(&id);
                }
            }
            if was_mini || map.has_mini(id) {
                map.refresh_mini_runtime_region(id);
            }
        }
        for (&id, sides) in &self.buildings.0 {
            publish_geometry(map, id.into(), sides, from, to, UpdateType::Building);
            map.fire_cohorts
                .remove(&crate::souls::events::cohort_key(id));
            if let Some(site) = &sides[to] {
                map.index_fire_candidate(id);
                map.water_services
                    .building_changed(&map.environment, &map.roads, site);
            } else {
                map.water_services.building_removed(&map.environment, id);
            }
        }
        for (&id, sides) in &self.lots.0 {
            publish_geometry(map, id.into(), sides, from, to, UpdateType::Road);
            if let Some(lot) = &sides[to] {
                map.track_road_lot(lot.parent, id);
            }
        }
        for (&pos, sides) in &self.trees.0 {
            let point = Vec2::new(f32::from_bits(pos.0), f32::from_bits(pos.1));
            if let Some((handle, _)) = live_tree(map, pos) {
                map.environment.trees.remove_maintain(handle);
            }
            if let Some(tree) = sides[to] {
                map.environment.trees.insert(point, tree);
            }
            map.subscribers
                .dispatch_chunk(UpdateType::Terrain, TerrainChunkID::new(point));
        }
        if self.frontage_changed() && map.land_ownership.is_tiled() {
            map.rebuild_land_frontage()
                .expect("previously admitted construction frontage");
        }
        self.restore_electricity(map, from, to);
        if !self.buildings.0.is_empty() || !self.lots.0.is_empty() || !self.trees.0.is_empty() {
            map.static_edit_revision += 1;
        }
        if !self.lanes.0.is_empty() || self.junction_keys().next().is_some() {
            map.lane_topology_changed();
            map.driving_graph_changed();
            map.junction_policy_revision += 1;
        }
    }

    fn restore_electricity(&self, map: &mut Map, from: usize, to: usize) {
        use crate::map::electricity_cache::NetworkObjectID;

        let mut changed = Vec::new();
        changed.extend(self.buildings.0.iter().filter_map(|(&id, sides)| {
            let live = sides.each_ref().map(|site| {
                site.as_ref()
                    .filter(|site| site.kind != BuildingKind::SiteRemnant)
                    .map(|site| site.connected_road)
            });
            (live[from] != live[to]).then_some(NetworkObjectID::Building(id))
        }));
        changed.extend(self.roads.0.iter().filter_map(|(&id, sides)| {
            let ends = sides.each_ref().map(|road| {
                road.as_ref()
                    .map(|road| (road.src, road.dst, road.is_walking_path()))
            });
            (ends[from] != ends[to]).then_some(NetworkObjectID::Road(id))
        }));
        changed.extend(self.junctions.0.iter().filter_map(|(&id, sides)| {
            (sides[from].is_some() != sides[to].is_some())
                .then_some(NetworkObjectID::Intersection(id))
        }));
        for &id in &changed {
            map.electricity.remove_object(id);
        }
        for &id in &changed {
            let exists = match id {
                NetworkObjectID::Building(id) => map
                    .get(id)
                    .is_some_and(|site| site.kind != BuildingKind::SiteRemnant),
                NetworkObjectID::Intersection(id) => map.get(id).is_some(),
                NetworkObjectID::Road(id) => map.get(id).is_some(),
            };
            if exists {
                map.electricity.add_object(id);
            }
        }
        for id in changed {
            match id {
                NetworkObjectID::Building(id) => {
                    if let Some(road) = map
                        .buildings
                        .get(id)
                        .filter(|site| site.kind != BuildingKind::SiteRemnant)
                        .and_then(|site| site.connected_road)
                        .filter(|&road| map.get(road).is_some_and(|road| !road.is_walking_path()))
                    {
                        map.electricity.add_edge(id, road);
                    }
                }
                NetworkObjectID::Road(id) => {
                    if let Some(road) = map.roads.get(id).filter(|road| !road.is_walking_path()) {
                        for junction in [road.src, road.dst] {
                            map.electricity.add_edge(id, junction);
                        }
                        for &building in &road.connected_buildings {
                            if map.buildings[building].kind != BuildingKind::SiteRemnant {
                                map.electricity.add_edge(id, building);
                            }
                        }
                    }
                }
                NetworkObjectID::Intersection(_) => {}
            }
        }
    }
}

fn tree_position(position: Vec2) -> TreePosition {
    (position.x.to_bits(), position.y.to_bits())
}

fn live_tree(map: &Map, pos: TreePosition) -> Option<(flat_spatial::grid::GridHandle, &Tree)> {
    let point = Vec2::new(f32::from_bits(pos.0), f32::from_bits(pos.1));
    map.environment
        .trees
        .query_aabb(point, point)
        .find_map(|(handle, point)| {
            (tree_position(point) == pos)
                .then(|| (handle, map.environment.trees.get(handle).unwrap().1))
        })
}

fn publish_geometry<T: SpatialMapObject + CanonicalPosition>(
    map: &mut Map,
    id: ProjectKind,
    sides: &[Option<T>; 2],
    from: usize,
    to: usize,
    update: UpdateType,
) {
    if let Some(old) = &sides[from] {
        queue_construction_cut(&mut map.pending_construction_cuts, &map.environment, old);
        map.subscribers.dispatch(update, old);
    }
    if let Some(new) = &sides[to] {
        if sides[from].is_some() {
            map.spatial_map.update(new);
        } else {
            map.spatial_map.insert(new);
        }
        queue_construction_cut(&mut map.pending_construction_cuts, &map.environment, new);
        map.subscribers.dispatch(update, new);
    } else {
        map.spatial_map.remove(id);
    }
}

// slotmapd's Serde representation includes vacant generations and the free list.
// A historical key cannot be reinserted through the allocator's ordinary insert API.
// Construct a checked allocator only when a history step must revive a key.
pub(crate) struct PreparedMapPatch {
    pub(crate) geometry: crate::map::StaticTopologyProjection,
    roads: Option<Roads>,
    lanes: Option<Lanes>,
    junctions: Option<Intersections>,
    buildings: Option<Buildings>,
    lots: Option<Lots>,
    spots: Option<SlotMap<ParkingSpotID, ParkingSpot>>,
    surface_ids: Option<SlotMap<ParkingLotID, BuildingID>>,
}

#[derive(Default, Serialize, Deserialize)]
struct HopFree {
    next: u32,
    prev: u32,
    other_end: u32,
}

#[derive(Serialize, Deserialize)]
enum HopValue<V> {
    Occupied(V),
    Vacant(HopFree),
}

#[derive(Serialize, Deserialize)]
struct HopSlot<V> {
    value: HopValue<V>,
    version: u32,
}

#[derive(Serialize, Deserialize)]
struct BasicSlot<V> {
    value: Option<V>,
    version: u32,
    next: u32,
}

fn slot_key<K: Key>(key: K) -> (usize, u32) {
    let encoded = key.data().as_ffi();
    (encoded as u32 as usize, (encoded >> 32) as u32)
}

fn revives_key<K, V>(patch: &RecordPatch<K, V>, from: usize, to: usize) -> bool {
    patch
        .0
        .values()
        .any(|sides| sides[from].is_none() && sides[to].is_some())
}

fn stage_hop<K: Key, V: Clone + Serialize + DeserializeOwned>(
    live: &HopSlotMap<K, V>,
    patch: &RecordPatch<K, V>,
    from: usize,
    to: usize,
) -> Result<Option<HopSlotMap<K, V>>, Rejection> {
    if !revives_key(patch, from, to) {
        return Ok(None);
    }
    let mut slots: Vec<HopSlot<V>> =
        Bincode::decode(&record_bytes(live)).map_err(|_| Rejection::ConstructionChanged)?;
    for (&key, sides) in &patch.0 {
        if sides[from].is_some() && sides[to].is_none() {
            let (index, version) = slot_key(key);
            slots[index] = HopSlot {
                value: HopValue::Vacant(HopFree::default()),
                version: version.wrapping_add(1),
            };
        }
    }
    for (&key, sides) in &patch.0 {
        let Some(value) = &sides[to] else { continue };
        let (index, version) = slot_key(key);
        if index >= slots.len() {
            slots.resize_with(index + 1, || HopSlot {
                value: HopValue::Vacant(HopFree::default()),
                version: 0,
            });
        }
        let slot = &mut slots[index];
        // A later edit may have reused this slot and then been undone. Its
        // vacancy makes the original ID safe to restore without replacing a live object.
        if sides[from].is_none() && matches!(slot.value, HopValue::Occupied(_)) {
            return Err(Rejection::ConstructionChanged);
        }
        *slot = HopSlot {
            value: HopValue::Occupied(value.clone()),
            version,
        };
    }

    // Link contiguous vacant runs. The sentinel participates in a run at slot zero.
    let mut previous = 0;
    let mut index = 0;
    while index < slots.len() {
        if matches!(slots[index].value, HopValue::Occupied(_)) {
            index += 1;
            continue;
        }
        let start = index;
        while index + 1 < slots.len() && matches!(slots[index + 1].value, HopValue::Vacant(_)) {
            index += 1;
        }
        let end = index;
        slots[start].value = HopValue::Vacant(HopFree {
            next: 0,
            prev: previous as u32,
            other_end: end as u32,
        });
        if start != end {
            slots[end].value = HopValue::Vacant(HopFree {
                other_end: start as u32,
                ..HopFree::default()
            });
        }
        if start != 0 {
            let HopValue::Vacant(free) = &mut slots[previous].value else {
                unreachable!()
            };
            free.next = start as u32;
        }
        previous = start;
        index += 1;
    }
    let HopValue::Vacant(sentinel) = &mut slots[0].value else {
        unreachable!()
    };
    sentinel.prev = previous as u32;
    let mut staged: HopSlotMap<K, V> =
        Bincode::decode(&record_bytes(&slots)).map_err(|_| Rejection::ConstructionChanged)?;
    // Some live fields (for example roundabout lookup indexes) are skipped by Serde.
    for (key, value) in staged.iter_mut() {
        *value = patch
            .0
            .get(&key)
            .and_then(|sides| sides[to].as_ref())
            .or_else(|| live.get(key))
            .expect("live or historical slot")
            .clone();
    }
    Ok(Some(staged))
}

fn apply_hop<K: Key, V: Clone>(
    live: &mut ConstructionStore<K, V>,
    staged: Option<HopSlotMap<K, V>>,
    patch: &RecordPatch<K, V>,
    to: usize,
) {
    if let Some(staged) = staged {
        *live = staged.into();
    } else {
        for (&key, sides) in &patch.0 {
            if let Some(value) = &sides[to] {
                live[key] = value.clone();
            } else {
                live.remove(key);
            }
        }
    }
}

fn stage_basic<K: Key, V: Clone + Serialize + DeserializeOwned>(
    live: &SlotMap<K, V>,
    patch: &RecordPatch<K, V>,
    from: usize,
    to: usize,
) -> Result<Option<SlotMap<K, V>>, Rejection> {
    if !revives_key(patch, from, to) {
        return Ok(None);
    }
    let (_, mut slots): (u32, Vec<BasicSlot<V>>) =
        Bincode::decode(&record_bytes(live)).map_err(|_| Rejection::ConstructionChanged)?;
    for (&key, sides) in &patch.0 {
        if sides[from].is_some() && sides[to].is_none() {
            let (index, version) = slot_key(key);
            slots[index] = BasicSlot {
                value: None,
                version: version.wrapping_add(1),
                next: 0,
            };
        }
    }
    for (&key, sides) in &patch.0 {
        let Some(value) = &sides[to] else { continue };
        let (index, version) = slot_key(key);
        if index >= slots.len() {
            slots.resize_with(index + 1, || BasicSlot {
                value: None,
                version: 0,
                next: 0,
            });
        }
        let slot = &mut slots[index];
        if sides[from].is_none() && slot.value.is_some() {
            return Err(Rejection::ConstructionChanged);
        }
        *slot = BasicSlot {
            value: Some(value.clone()),
            version,
            next: 0,
        };
    }
    let mut head = slots.len() as u32;
    for (index, slot) in slots.iter_mut().enumerate().skip(1).rev() {
        if slot.value.is_none() {
            slot.next = head;
            head = index as u32;
        }
    }
    Bincode::decode(&record_bytes(&(head, slots)))
        .map(Some)
        .map_err(|_| Rejection::ConstructionChanged)
}

fn apply_basic<K: Key, V: Clone>(
    live: &mut SlotMap<K, V>,
    staged: Option<SlotMap<K, V>>,
    patch: &RecordPatch<K, V>,
    to: usize,
) {
    if let Some(staged) = staged {
        *live = staged;
    } else {
        for (&key, sides) in &patch.0 {
            if let Some(value) = &sides[to] {
                live[key] = value.clone();
            } else {
                live.remove(key);
            }
        }
    }
}
