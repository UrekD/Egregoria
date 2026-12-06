use crate::economy::{Bought, Sold, Workers};
use crate::map::{
    BuildingID, BuildingKind, GrowableBusinessState, GrowableLotError, GrowableSiteState, LotID,
    Map, ParkingSpotID, PreparedGrowable, PreparedGrowableAppearance, ZoneCell,
};
use crate::map_dynamic::{
    BuildingInfos, DispatchID, Dispatcher, Itinerary, ItineraryFollower, ItineraryLeader,
    ParkingManagement, Router,
};
use crate::souls::desire::{BuyFood, BuyGoods, Home, Work};
use crate::souls::freight_station::FreightStation;
use crate::souls::goods_company::GoodsCompanyState;
use crate::souls::growth::{self, GrowableSite};
use crate::souls::household::HouseholdStock;
use crate::souls::human::{HumanDecision, PersonalInfo};
use crate::souls::lifecycle;
use crate::souls::residence::{Residence, Residences};
use crate::transportation::road_throughput::RoadUserKind;
use crate::transportation::train::{Locomotive, LocomotiveReservation, RailWagon};
use crate::transportation::{
    Location, Pedestrian, Speed, TransportGrid, Transporter, Vehicle, VehicleKind, VehicleState,
};
use crate::utils::par_command_buffer::SimDrop;
use crate::{impl_entity, impl_trans, Simulation};
use common::iter::chain;
use derive_more::{From, TryInto};
use geom::{Transform, Vec2, Vec3};
use prototypes::{GoodsCompanyID, MAX_PROFILED_SLOTS};
use serde::Deserialize;
use slotmapd::__impl::Serialize;
use slotmapd::{new_key_type, HopSlotMap, Key};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::ops::{Deref, DerefMut, IndexMut};
use std::sync::Mutex;

new_key_type! {
    pub struct VehicleID;
    pub struct TrainID;
    pub struct HumanID;
    pub struct WagonID;
    pub struct FreightStationID;
    pub struct CompanyID;
}

debug_inspect_impl!(VehicleID);
debug_inspect_impl!(HumanID);
impl_entity!(TrainID, TrainEnt, trains);
impl_entity!(WagonID, WagonEnt, wagons);
impl_entity!(FreightStationID, FreightStationEnt, freight_stations);
impl_entity!(CompanyID, CompanyEnt, companies);

impl_trans!(HumanID);
impl_trans!(VehicleID);
impl_trans!(TrainID);
impl_trans!(WagonID);
impl_trans!(FreightStationID);
impl_trans!(CompanyID);

#[derive(PartialEq, Eq, Copy, Clone, Debug, From, TryInto)]
pub enum AnyEntity {
    VehicleID(VehicleID),
    TrainID(TrainID),
    WagonID(WagonID),
    FreightStationID(FreightStationID),
    CompanyID(CompanyID),
    HumanID(HumanID),
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct VehicleEnt {
    pub trans: Transform,
    pub speed: Speed,
    pub vehicle: Vehicle,
    pub it: Itinerary,
    pub collider: Option<Transporter>,
}

impl SimDrop for VehicleEnt {
    fn sim_drop(mut self, id: VehicleID, sim: &mut Simulation) {
        let res = &sim.resources;
        if let Some(collider) = self.collider {
            res.write::<TransportGrid>().remove_maintain(collider.0);
        }

        if let VehicleState::Parked(resa)
        | VehicleState::RoadToPark(_, _, resa)
        | VehicleState::ReturningToDepot { spot: resa, .. } =
            std::mem::replace(&mut self.vehicle.state, VehicleState::Driving)
        {
            res.write::<ParkingManagement>().free(resa);
        }

        if matches!(self.vehicle.kind, VehicleKind::Truck) {
            res.write::<Dispatcher>()
                .unregister(DispatchID::SmallTruck(id));
        }
        res.write::<crate::transportation::DrivewayTraffic>()
            .vehicle_removed(id);
        lifecycle::vehicle_dropped(sim, id, self.trans.pos);
    }
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct HumanEnt {
    pub trans: Transform,
    pub speed: Speed,
    pub location: Location,
    pub pedestrian: Pedestrian,
    pub collider: Option<Transporter>,

    pub router: Router,
    pub it: Itinerary,

    pub decision: HumanDecision,
    pub home: Home,
    pub food: BuyFood,
    pub goods: BuyGoods,
    pub bought: Bought,
    pub work: Option<Work>,

    pub personal_info: Box<PersonalInfo>,
    #[inspect(skip)]
    pub household: Box<HouseholdStock>,
}

impl SimDrop for HumanEnt {
    fn sim_drop(mut self, id: HumanID, sim: &mut Simulation) {
        if let Some(collider) = self.collider {
            sim.write::<TransportGrid>().remove_maintain(collider.0);
        }
        lifecycle::human_dropped(sim, id, &mut self);
    }
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct TrainEnt {
    pub trans: Transform,
    pub speed: Speed,
    pub it: Itinerary,
    pub locomotive: Locomotive,
    pub res: LocomotiveReservation,
    #[inspect(skip)]
    pub leader: ItineraryLeader,
}

impl SimDrop for TrainEnt {
    fn sim_drop(self, id: TrainID, sim: &mut Simulation) {
        crate::map_dynamic::transit::rail_train_dropped(sim, id, &self);
        lifecycle::train_dropped(sim, id);
    }
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct WagonEnt {
    pub trans: Transform,
    pub speed: Speed,
    pub wagon: RailWagon,
    pub itfollower: ItineraryFollower,
}

impl SimDrop for WagonEnt {
    fn sim_drop(self, _: WagonID, _: &mut Simulation) {}
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct FreightStationEnt {
    pub trans: Transform,
    pub f: FreightStation,
}

impl SimDrop for FreightStationEnt {
    fn sim_drop(self, id: FreightStationID, sim: &mut Simulation) {
        lifecycle::freight_station_dropped(sim, id, self);
    }
}

#[derive(Inspect, Serialize, Deserialize)]
pub struct CompanyEnt {
    pub trans: Transform,
    pub comp: GoodsCompanyState,
    pub workers: Workers,
    pub sold: Sold,
    pub bought: Bought,
}

impl SimDrop for CompanyEnt {
    fn sim_drop(self, id: CompanyID, sim: &mut Simulation) {
        lifecycle::company_dropped(sim, id, self);
    }
}

/// Human work that can be skipped at a phase's entry.
#[derive(Clone, Copy, Debug)]
pub enum HumanWork {
    Pedestrian,
    RouteChanged,
    RouteStep,
    Itinerary,
    /// Transit boarding examines humans outside and riders in transit, in one pass.
    Outside,
    Transit,
}

impl HumanWork {
    const COUNT: usize = 6;

    const ITINERARY_MEMBERSHIP: u8 =
        (1 << Self::Pedestrian as usize) | (1 << Self::Itinerary as usize);

    fn movement_membership(human: &HumanEnt) -> u8 {
        if human.it.get_point().is_some() {
            return Self::ITINERARY_MEMBERSHIP;
        }
        let needs_itinerary_update = !human.it.is_inert()
            || (human.location == Location::Outside && human.collider.is_some());
        (u8::from(!human.pedestrian.is_still(human)) << Self::Pedestrian as usize)
            | (u8::from(needs_itinerary_update) << Self::Itinerary as usize)
    }

    fn membership(human: &HumanEnt) -> u8 {
        let mut mask = Self::movement_membership(human);
        mask |= u8::from(human.router.needs_route_change(&human.location))
            << Self::RouteChanged as usize;
        mask |= u8::from(human.router.has_route_step()) << Self::RouteStep as usize;
        const OUTSIDE: u8 = 1 << HumanWork::Outside as usize;
        const TRANSIT: u8 = 1 << HumanWork::Transit as usize;
        mask | match human.location {
            Location::Outside => {
                let waiting = matches!(
                    human.router.cur_step(),
                    Some(crate::map_dynamic::RoutingStep::WaitAtStop { .. })
                );
                OUTSIDE | u8::from(waiting) * TRANSIT
            }
            Location::Transit(_) => OUTSIDE | TRANSIT,
            Location::RailTransit(_) => TRANSIT,
            _ => 0,
        }
    }
}

#[derive(Default)]
struct ActivitySet {
    words: Vec<u64>,
    // One bit per nonempty word. This skips vacant slot ranges in order.
    nonempty: Vec<u64>,
}

fn set_bits(mut word: u64) -> impl Iterator<Item = usize> {
    std::iter::from_fn(move || {
        if word == 0 {
            return None;
        }
        let bit = word.trailing_zeros() as usize;
        word &= word - 1;
        Some(bit)
    })
}

impl ActivitySet {
    fn toggle(&mut self, slot: usize) {
        let block = slot / 64;
        let group = block / 64;
        if block >= self.words.len() {
            self.words.resize(block + 1, 0);
        }
        let word = &mut self.words[block];
        let was_empty = *word == 0;
        *word ^= 1 << (slot % 64);
        if was_empty != (*word == 0) {
            if group >= self.nonempty.len() {
                self.nonempty.resize(group + 1, 0);
            }
            self.nonempty[group] ^= 1 << (block % 64);
            while self.nonempty.last() == Some(&0) {
                self.nonempty.pop();
            }
        }
    }

    fn clear(&mut self) {
        self.words.clear();
        self.nonempty.clear();
    }

    fn active_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.nonempty
            .iter()
            .enumerate()
            .flat_map(move |(group, &blocks)| {
                set_bits(blocks).flat_map(move |bit| {
                    let block = group * 64 + bit;
                    set_bits(self.words[block]).map(move |offset| block * 64 + offset)
                })
            })
    }
}

#[derive(Default)]
struct HumanTransportIndex {
    curb: BTreeMap<ParkingSpotID, HumanID>,
    by_human: slotmapd::SecondaryMap<HumanID, HumanTransportRefs>,
    owners: BTreeMap<VehicleID, BTreeSet<HumanID>>,
    riders: BTreeMap<VehicleID, BTreeSet<HumanID>>,
}

#[derive(Default)]
struct HumanTransportRefs {
    curb: Vec<ParkingSpotID>,
    owned: Option<VehicleID>,
    riding: Option<VehicleID>,
}

impl HumanTransportIndex {
    fn register(&mut self, id: HumanID, human: &HumanEnt) {
        self.by_human.insert(id, HumanTransportRefs::default());
        self.update(id, human);
    }

    fn update(&mut self, id: HumanID, human: &HumanEnt) {
        let refs = &mut self.by_human[id];
        let owned = human.router.personal_car;
        let riding = match human.location {
            Location::Vehicle(vehicle) => Some(vehicle),
            _ => None,
        };
        if refs.owned != owned {
            Self::replace_vehicle(id, &mut self.owners, refs.owned, owned);
            refs.owned = owned;
        }
        if refs.riding != riding {
            Self::replace_vehicle(id, &mut self.riders, refs.riding, riding);
            refs.riding = riding;
        }

        if !human.router.reserved_spots_match(&refs.curb) {
            for bay in refs.curb.drain(..) {
                if self.curb.get(&bay) == Some(&id) {
                    self.curb.remove(&bay);
                }
            }
            refs.curb.extend(human.router.reserved_spots());
            self.curb.extend(refs.curb.iter().map(|&bay| (bay, id)));
        }
    }

    fn unregister(&mut self, id: HumanID) {
        let refs = self.by_human.remove(id).unwrap();
        if refs.owned.is_some() {
            Self::replace_vehicle(id, &mut self.owners, refs.owned, None);
        }
        if refs.riding.is_some() {
            Self::replace_vehicle(id, &mut self.riders, refs.riding, None);
        }
        for bay in refs.curb {
            if self.curb.get(&bay) == Some(&id) {
                self.curb.remove(&bay);
            }
        }
    }

    fn replace_vehicle(
        id: HumanID,
        index: &mut BTreeMap<VehicleID, BTreeSet<HumanID>>,
        previous: Option<VehicleID>,
        next: Option<VehicleID>,
    ) {
        if let Some(vehicle) = previous {
            if let std::collections::btree_map::Entry::Occupied(mut entry) = index.entry(vehicle) {
                entry.get_mut().remove(&id);
                if entry.get().is_empty() {
                    entry.remove();
                }
            }
        }
        if let Some(vehicle) = next {
            index.entry(vehicle).or_default().insert(id);
        }
    }
}

#[derive(Default)]
struct HumanActivity {
    slots: Vec<(HumanID, u8)>,
    sets: [ActivitySet; HumanWork::COUNT],
    transport: HumanTransportIndex,
    dirty: bool,
    #[cfg(test)]
    full_scan: bool,
}

impl HumanActivity {
    fn slot(id: HumanID) -> usize {
        // HopSlotMap iteration visits increasing slot indices. In the pinned
        // slotmapd format these occupy the low 32 bits, below the generation.
        id.data().as_ffi() as u32 as usize
    }

    fn register(&mut self, id: HumanID, human: &HumanEnt) {
        let slot = Self::slot(id);
        if slot >= self.slots.len() {
            self.slots.resize(slot + 1, (HumanID::null(), 0));
        }
        self.slots[slot].0 = id;
        self.transport.register(id, human);
        self.set(slot, HumanWork::membership(human));
    }

    fn set(&mut self, slot: usize, mask: u8) {
        let previous = &mut self.slots[slot].1;
        let changed = *previous ^ mask;
        if changed == 0 {
            return;
        }
        *previous = mask;
        for kind in set_bits(u64::from(changed)) {
            self.sets[kind].toggle(slot);
        }
    }

    fn refresh(&mut self, id: HumanID, human: &HumanEnt) {
        if !self.dirty {
            self.transport.update(id, human);
            self.set(Self::slot(id), HumanWork::membership(human));
        }
    }

    fn refresh_itinerary(&mut self, id: HumanID, human: &HumanEnt) {
        if !self.dirty {
            let slot = Self::slot(id);
            let previous = self.slots[slot].1;
            if previous & HumanWork::ITINERARY_MEMBERSHIP == HumanWork::ITINERARY_MEMBERSHIP
                && human.it.get_point().is_some()
            {
                return;
            }
            self.set(
                slot,
                (previous & !HumanWork::ITINERARY_MEMBERSHIP)
                    | HumanWork::movement_membership(human),
            );
        }
    }

    fn rebuild(&mut self, humans: &HopSlotMap<HumanID, HumanEnt>) {
        if self.dirty {
            self.slots.clear();
            self.transport = HumanTransportIndex::default();
            for set in &mut self.sets {
                set.clear();
            }
            for (id, human) in humans {
                self.register(id, human);
            }
            self.dirty = false;
        }
    }

    fn collect(
        &self,
        kind: HumanWork,
        out: &mut Vec<HumanID>,
        #[cfg(test)] humans: &HopSlotMap<HumanID, HumanEnt>,
    ) {
        out.clear();
        #[cfg(test)]
        if self.full_scan {
            out.extend(humans.keys());
            return;
        }
        out.extend(
            self.sets[kind as usize]
                .active_slots()
                .map(|slot| self.slots[slot].0),
        );
    }
}

fn unindexed_humans() -> HumanActivity {
    HumanActivity {
        dirty: true,
        ..Default::default()
    }
}

/// The roster makes owner bootstrap seekable without replaying a slot-map
/// iterator from its start. The dirty set coalesces writes until publication.
pub(crate) struct PoseJournal<K> {
    pub(crate) roster: BTreeSet<K>,
    pub(crate) changed: BTreeSet<K>,
    pub(crate) last_serviced: Option<K>,
    pub(crate) revision: u64,
    pub(crate) lost: bool,
    pub(crate) enabled: bool,
}

impl<K> Default for PoseJournal<K> {
    fn default() -> Self {
        Self {
            roster: BTreeSet::new(),
            changed: BTreeSet::new(),
            last_serviced: None,
            revision: 0,
            lost: false,
            enabled: false,
        }
    }
}

impl<K: Ord + Copy> PoseJournal<K> {
    pub(crate) fn touch(&mut self, id: K) {
        if self.enabled {
            if self.changed.len() == crate::info_views::traffic::POSE_NOTICE_CAPACITY
                && !self.changed.contains(&id)
            {
                self.changed.clear();
                self.lost = true;
            }
            self.changed.insert(id);
            self.revision += 1;
        }
    }
}

fn pose_roster<K: Ord>(keys: impl Iterator<Item = K>) -> Mutex<PoseJournal<K>> {
    Mutex::new(PoseJournal {
        roster: keys.collect(),
        ..Default::default()
    })
}

#[derive(Default, Serialize)]
#[serde(transparent)]
pub struct VehicleStorage {
    entities: HopSlotMap<VehicleID, VehicleEnt>,
    #[serde(skip)]
    pub(crate) poses: Mutex<PoseJournal<VehicleID>>,
}

impl Deref for VehicleStorage {
    type Target = HopSlotMap<VehicleID, VehicleEnt>;

    fn deref(&self) -> &Self::Target {
        &self.entities
    }
}

impl<'de> Deserialize<'de> for VehicleStorage {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let entities = HopSlotMap::deserialize(deserializer)?;
        let poses = pose_roster(entities.keys());
        Ok(Self { entities, poses })
    }
}

impl IndexMut<VehicleID> for VehicleStorage {
    fn index_mut(&mut self, id: VehicleID) -> &mut VehicleEnt {
        self.get_mut(id).expect("invalid vehicle ID")
    }
}

impl std::ops::Index<VehicleID> for VehicleStorage {
    type Output = VehicleEnt;

    fn index(&self, id: VehicleID) -> &VehicleEnt {
        &self.entities[id]
    }
}

impl VehicleStorage {
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (VehicleID, &mut VehicleEnt)> {
        let poses = self.poses.get_mut().unwrap();
        self.entities.iter_mut().map(|(id, entity)| {
            poses.touch(id);
            (id, entity)
        })
    }

    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut VehicleEnt> {
        self.iter_mut().map(|(_, entity)| entity)
    }

    pub fn get_mut(&mut self, id: VehicleID) -> Option<&mut VehicleEnt> {
        let entity = self.entities.get_mut(id)?;
        self.poses.get_mut().unwrap().touch(id);
        Some(entity)
    }

    pub fn insert(&mut self, entity: VehicleEnt) -> VehicleID {
        let id = self.entities.insert(entity);
        let poses = self.poses.get_mut().unwrap();
        poses.roster.insert(id);
        poses.touch(id);
        id
    }

    pub fn remove(&mut self, id: VehicleID) -> Option<VehicleEnt> {
        let entity = self.entities.remove(id)?;
        let poses = self.poses.get_mut().unwrap();
        poses.roster.remove(&id);
        poses.touch(id);
        Some(entity)
    }

    pub(crate) fn edit_each(&mut self, mut edit: impl FnMut(VehicleID, &mut VehicleEnt)) {
        let poses = self.poses.get_mut().unwrap();
        if !poses.enabled {
            for (id, entity) in &mut self.entities {
                edit(id, entity);
            }
            return;
        }
        for (id, entity) in &mut self.entities {
            let before = crate::info_views::traffic::vehicle_pose(entity);
            edit(id, entity);
            if before != crate::info_views::traffic::vehicle_pose(entity) {
                poses.touch(id);
            }
        }
    }
}

impl<'a> IntoIterator for &'a VehicleStorage {
    type Item = (VehicleID, &'a VehicleEnt);
    type IntoIter = slotmapd::hop::Iter<'a, VehicleID, VehicleEnt>;

    fn into_iter(self) -> Self::IntoIter {
        self.entities.iter()
    }
}

impl Entity for VehicleEnt {
    type ID = VehicleID;
    type Storage = VehicleStorage;

    fn storage(w: &World) -> &HopSlotMap<VehicleID, Self> {
        &w.vehicles
    }

    fn storage_mut(w: &mut World) -> &mut Self::Storage {
        &mut w.vehicles
    }
}

impl EntityID for VehicleID {
    type Entity = VehicleEnt;
}

/// Ordered human storage with derived work sets. The serialized representation
/// is the underlying slot map, including its slot generations.
#[derive(Default, Serialize)]
#[serde(transparent)]
pub struct HumanStorage {
    entities: HopSlotMap<HumanID, HumanEnt>,
    #[serde(skip)]
    activity: HumanActivity,
    #[serde(skip)]
    pub(crate) poses: Mutex<PoseJournal<HumanID>>,
}

impl Deref for HumanStorage {
    type Target = HopSlotMap<HumanID, HumanEnt>;

    fn deref(&self) -> &Self::Target {
        &self.entities
    }
}

impl<'de> Deserialize<'de> for HumanStorage {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let entities = HopSlotMap::deserialize(deserializer)?;
        let poses = pose_roster(entities.keys());
        Ok(Self {
            entities,
            poses,
            activity: unindexed_humans(),
        })
    }
}

impl std::ops::Index<HumanID> for HumanStorage {
    type Output = HumanEnt;

    fn index(&self, id: HumanID) -> &HumanEnt {
        &self.entities[id]
    }
}

impl IndexMut<HumanID> for HumanStorage {
    fn index_mut(&mut self, id: HumanID) -> &mut HumanEnt {
        self.get_mut(id).expect("invalid human ID")
    }
}

impl<'a> IntoIterator for &'a HumanStorage {
    type Item = (HumanID, &'a HumanEnt);
    type IntoIter = slotmapd::hop::Iter<'a, HumanID, HumanEnt>;

    fn into_iter(self) -> Self::IntoIter {
        self.entities.iter()
    }
}

#[derive(Clone, Copy)]
enum HumanRefresh {
    None,
    Itinerary,
    All,
}

/// The storage keeps this guard until its edit callback returns. The index
/// still holds the old mask until the guard drops.
pub(crate) struct HumanEdit<'a> {
    id: HumanID,
    human: &'a mut HumanEnt,
    activity: &'a mut HumanActivity,
    poses: &'a mut PoseJournal<HumanID>,
    before: Option<crate::info_views::traffic::OwnerPose>,
    refresh: HumanRefresh,
}

impl HumanEdit<'_> {
    pub(crate) fn decision_mut(&mut self) -> &mut HumanDecision {
        &mut self.human.decision
    }

    pub(crate) fn itinerary_mut(&mut self) -> (&mut Itinerary, &mut geom::Vec3) {
        // Movement can wake the pedestrian pass and finish the itinerary. The
        // other work sets depend only on the router and location.
        if matches!(self.refresh, HumanRefresh::None) {
            self.refresh = HumanRefresh::Itinerary;
        }
        (&mut self.human.it, &mut self.human.trans.pos)
    }
}

impl Deref for HumanEdit<'_> {
    type Target = HumanEnt;

    fn deref(&self) -> &Self::Target {
        self.human
    }
}

impl DerefMut for HumanEdit<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.refresh = HumanRefresh::All;
        self.human
    }
}

impl Drop for HumanEdit<'_> {
    fn drop(&mut self) {
        match self.refresh {
            HumanRefresh::None => (),
            HumanRefresh::Itinerary => self.activity.refresh_itinerary(self.id, self.human),
            HumanRefresh::All => self.activity.refresh(self.id, self.human),
        }
        if self.poses.enabled
            && !matches!(self.refresh, HumanRefresh::None)
            && self.before != crate::info_views::traffic::human_pose(self.human)
        {
            self.poses.touch(self.id);
        }
    }
}

impl HumanStorage {
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (HumanID, &mut HumanEnt)> {
        self.activity.dirty = true;
        let poses = self.poses.get_mut().unwrap();
        self.entities.iter_mut().map(|(id, human)| {
            poses.touch(id);
            (id, human)
        })
    }

    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut HumanEnt> {
        self.iter_mut().map(|(_, human)| human)
    }

    pub fn get_mut(&mut self, id: HumanID) -> Option<&mut HumanEnt> {
        let human = self.entities.get_mut(id)?;
        self.activity.dirty = true;
        self.poses.get_mut().unwrap().touch(id);
        Some(human)
    }

    pub fn insert(&mut self, human: HumanEnt) -> HumanID {
        self.insert_indexed(human)
    }

    pub fn remove(&mut self, id: HumanID) -> Option<HumanEnt> {
        self.remove_indexed(id)
    }

    pub(crate) fn edit<R>(
        &mut self,
        id: HumanID,
        edit: impl FnOnce(&mut HumanEnt) -> R,
    ) -> Option<R> {
        self.edit_guarded(id, |human| edit(human))
    }

    pub(crate) fn edit_guarded<R>(
        &mut self,
        id: HumanID,
        edit: impl FnOnce(&mut HumanEdit<'_>) -> R,
    ) -> Option<R> {
        let entity = self.entities.get_mut(id)?;
        let poses = self.poses.get_mut().unwrap();
        let mut human = HumanEdit {
            id,
            before: poses
                .enabled
                .then(|| crate::info_views::traffic::human_pose(entity))
                .flatten(),
            human: entity,
            activity: &mut self.activity,
            poses,
            refresh: HumanRefresh::None,
        };
        Some(edit(&mut human))
    }

    pub(crate) fn edit_each(&mut self, mut edit: impl FnMut(HumanID, &mut HumanEnt)) {
        self.edit_each_split(|id, human| edit(id, human));
    }

    pub(crate) fn edit_each_split(&mut self, mut edit: impl FnMut(HumanID, &mut HumanEdit<'_>)) {
        let poses = self.poses.get_mut().unwrap();
        for (id, human) in &mut self.entities {
            let mut human = HumanEdit {
                id,
                before: poses
                    .enabled
                    .then(|| crate::info_views::traffic::human_pose(human))
                    .flatten(),
                human,
                activity: &mut self.activity,
                poses,
                refresh: HumanRefresh::None,
            };
            edit(id, &mut human);
        }
    }

    fn collect_active(&mut self, kind: HumanWork, out: &mut Vec<HumanID>) {
        self.activity.rebuild(&self.entities);
        self.activity.collect(
            kind,
            out,
            #[cfg(test)]
            &self.entities,
        );
    }

    pub(crate) fn has_active(&self, kind: HumanWork) -> bool {
        self.activity.dirty || !self.activity.sets[kind as usize].nonempty.is_empty()
    }

    pub(crate) fn edit_active(
        &mut self,
        kind: HumanWork,
        mut edit: impl FnMut(HumanID, &mut HumanEdit<'_>),
    ) {
        #[cfg(test)]
        if self.activity.full_scan {
            self.edit_each_split(edit);
            return;
        }
        self.activity.rebuild(&self.entities);
        let kind = kind as usize;
        // A callback can only change its current slot. Copying each word
        // keeps the phase's order while allowing the callback to refresh it.
        for group in 0..self.activity.sets[kind].nonempty.len() {
            let blocks = self.activity.sets[kind].nonempty.get(group).copied().unwrap_or(0);
            for bit in set_bits(blocks) {
                let block = group * 64 + bit;
                let slots = self.activity.sets[kind].words[block];
                for offset in set_bits(slots) {
                    let id = self.activity.slots[block * 64 + offset].0;
                    self.edit_guarded(id, |human| edit(id, human));
                }
            }
        }
    }

    pub(crate) fn curb_claimants(
        &mut self,
        bays: impl IntoIterator<Item = ParkingSpotID>,
    ) -> BTreeSet<HumanID> {
        self.activity.rebuild(&self.entities);
        bays.into_iter()
            .filter_map(|bay| self.activity.transport.curb.get(&bay).copied())
            .collect()
    }

    pub(crate) fn vehicle_claimants(
        &mut self,
        vehicle: VehicleID,
    ) -> (Option<HumanID>, Vec<HumanID>) {
        self.activity.rebuild(&self.entities);
        let transport = &self.activity.transport;
        let owner = transport
            .owners
            .get(&vehicle)
            .and_then(|owners| owners.first().copied());
        let riders = transport
            .riders
            .get(&vehicle)
            .into_iter()
            .flatten()
            .copied()
            .collect();
        (owner, riders)
    }

    fn insert_indexed(&mut self, human: HumanEnt) -> HumanID {
        let id = self.entities.insert(human);
        let poses = self.poses.get_mut().unwrap();
        poses.roster.insert(id);
        poses.touch(id);
        if !self.activity.dirty {
            self.activity.register(id, &self.entities[id]);
        }
        id
    }

    fn remove_indexed(&mut self, id: HumanID) -> Option<HumanEnt> {
        let human = self.entities.remove(id)?;
        let poses = self.poses.get_mut().unwrap();
        poses.roster.remove(&id);
        poses.touch(id);
        if !self.activity.dirty {
            self.activity.transport.unregister(id);
            self.activity.set(HumanActivity::slot(id), 0);
        }
        Some(human)
    }
}

impl Entity for HumanEnt {
    type ID = HumanID;
    type Storage = HumanStorage;

    fn storage(w: &World) -> &HopSlotMap<HumanID, Self> {
        &w.humans
    }

    fn storage_mut(w: &mut World) -> &mut Self::Storage {
        &mut w.humans
    }
}

impl EntityID for HumanID {
    type Entity = HumanEnt;
}

#[derive(Default, Serialize, Deserialize)]
pub struct World {
    pub vehicles: VehicleStorage,
    pub humans: HumanStorage,
    pub trains: HopSlotMap<TrainID, TrainEnt>,
    pub wagons: HopSlotMap<WagonID, WagonEnt>,
    pub freight_stations: HopSlotMap<FreightStationID, FreightStationEnt>,
    pub companies: HopSlotMap<CompanyID, CompanyEnt>,
    #[serde(default)]
    pub(crate) company_departures: lifecycle::CompanyDepartures,
    #[serde(skip)]
    pub(crate) parking_validation: crate::transportation::road::ParkingValidation,
    #[serde(skip)]
    pub(crate) departing: Option<lifecycle::DepartureReferences>,
}

impl World {
    pub fn collect_active(&mut self, kind: HumanWork, out: &mut Vec<HumanID>) {
        self.humans.collect_active(kind, out);
    }

    pub fn edit_human<R>(
        &mut self,
        id: HumanID,
        edit: impl FnOnce(&mut HumanEnt) -> R,
    ) -> Option<R> {
        self.humans.edit(id, edit)
    }

    pub fn invalidate_derived(&mut self, _reason: &'static str) {
        self.humans.activity.dirty = true;
    }

    pub fn reconcile_derived(&mut self, _phase: &'static str) {
        self.humans.activity.rebuild(&self.humans.entities);
    }

    #[cfg(test)]
    pub(crate) fn use_legacy_human_scan(&mut self) {
        self.humans.activity.full_scan = true;
    }

    pub fn get<E: EntityID>(&self, id: E) -> Option<&E::Entity> {
        <<E as EntityID>::Entity as Entity>::storage(self).get(id)
    }

    pub fn storage<E: Entity>(&self) -> &HopSlotMap<E::ID, E> {
        E::storage(self)
    }

    pub fn storage_id<E: EntityID>(&self, _: E) -> &HopSlotMap<E, E::Entity> {
        E::Entity::storage(self)
    }

    pub fn insert<E: Entity>(&mut self, e: E) -> E::ID {
        E::insert(self, e)
    }

    pub fn contains(&self, id: AnyEntity) -> bool {
        match id {
            AnyEntity::VehicleID(id) => self.storage_id(id).contains_key(id),
            AnyEntity::TrainID(id) => self.storage_id(id).contains_key(id),
            AnyEntity::WagonID(id) => self.storage_id(id).contains_key(id),
            AnyEntity::FreightStationID(id) => self.storage_id(id).contains_key(id),
            AnyEntity::CompanyID(id) => self.storage_id(id).contains_key(id),
            AnyEntity::HumanID(id) => self.storage_id(id).contains_key(id),
        }
    }

    pub fn pos_any(&self, id: AnyEntity) -> Option<Vec3> {
        match id {
            AnyEntity::VehicleID(x) => self.pos(x),
            AnyEntity::TrainID(x) => self.pos(x),
            AnyEntity::WagonID(x) => self.pos(x),
            AnyEntity::HumanID(x) => self.pos(x),
            _ => None,
        }
    }

    pub fn it_any(&self, id: AnyEntity) -> Option<&Itinerary> {
        match id {
            AnyEntity::VehicleID(x) => Some(&self.get(x)?.it),
            AnyEntity::TrainID(x) => Some(&self.get(x)?.it),
            AnyEntity::HumanID(x) => Some(&self.get(x)?.it),
            _ => None,
        }
    }

    pub fn pos<E: WorldTransform>(&self, id: E) -> Option<Vec3> {
        self.get(id).map(|x| E::trans(x).pos)
    }

    pub fn trans<E: WorldTransform>(&self, id: E) -> Option<Transform> {
        self.get(id).map(|x| E::trans(x))
    }

    #[rustfmt::skip]
    pub fn query_trans_itin(&self) -> impl Iterator<Item = (AnyEntity, (&Transform, &Itinerary))> + '_ {
        chain((
            self.humans  .iter().map(|(id, x)| (AnyEntity::HumanID(id), (&x.trans, &x.it))),
            self.vehicles.iter().map(|(id, x)| (AnyEntity::VehicleID(id), (&x.trans, &x.it))),
            self.trains  .iter().map(|(id, x)| (AnyEntity::TrainID(id), (&x.trans, &x.it))),
        ))
    }

    #[rustfmt::skip]
    pub fn query_selectable_pos(&self) -> impl Iterator<Item = (AnyEntity, Vec2)> + '_ {
        chain((
            self.humans  .iter().map(|(id, x)| (AnyEntity::HumanID(id), x.trans.pos.xy())),
            self.vehicles.iter().map(|(id, x)| (AnyEntity::VehicleID(id), x.trans.pos.xy())),
            self.trains  .iter().map(|(id, x)| (AnyEntity::TrainID(id), x.trans.pos.xy())),
            self.wagons  .iter().map(|(id, x)| (AnyEntity::WagonID(id), x.trans.pos.xy())),
        ))
    }

    pub fn query_it_trans_speed(
        &mut self,
    ) -> impl Iterator<Item = (&mut Itinerary, &mut Transform, f32, Option<RoadUserKind>)> + '_ {
        // Inert itineraries record no road entries. Skip reading their user kind.
        let humans = self.humans.values_mut().map(|human| {
            let kind = (!human.it.is_inert() && human.location == Location::Outside)
                .then_some(RoadUserKind::Pedestrian);
            (&mut human.it, &mut human.trans, human.speed.0, kind)
        });
        let trains = self.trains.values_mut().map(|train| {
            (&mut train.it, &mut train.trans, train.speed.0, None)
        });
        let vehicles = self.vehicles.values_mut().map(|vehicle| {
            let kind = (!vehicle.it.is_inert()).then(|| match vehicle.vehicle.kind {
                VehicleKind::Car => RoadUserKind::Car,
                VehicleKind::Truck => RoadUserKind::Truck,
                VehicleKind::Bus => RoadUserKind::Bus,
            });
            (&mut vehicle.it, &mut vehicle.trans, vehicle.speed.0, kind)
        });
        chain((humans, trains, vehicles))
    }


    #[rustfmt::skip]
    pub fn query_trans_speed_coll_vehicle(
        &self,
    ) -> impl Iterator<Item = (&Transform, &Speed, Transporter, Option<&Vehicle>)> {
        chain((
              self.vehicles.values().filter_map(|x| { x.collider.map(|coll| (&x.trans, &x.speed, coll, Some(&x.vehicle))) }),
              self.humans  .values().filter_map(|x| { x.collider.map(|coll| (&x.trans, &x.speed, coll, None)) }),
        ))
    }

    pub fn entities(&self) -> impl Iterator<Item = AnyEntity> + '_ {
        chain((
            chain((
                self.humans.keys().map(AnyEntity::HumanID),
                self.vehicles.keys().map(AnyEntity::VehicleID),
                self.trains.keys().map(AnyEntity::TrainID),
                self.wagons.keys().map(AnyEntity::WagonID),
            )),
            chain((
                self.freight_stations
                    .keys()
                    .map(AnyEntity::FreightStationID),
                self.companies.keys().map(AnyEntity::CompanyID),
            )),
        ))
    }
}

pub(crate) struct GrowablePlan {
    placement: PreparedGrowable,
    home: Option<Residence>,
    job_slots: u32,
    pub(crate) parking: Option<prototypes::GrowableParking>,
}

impl GrowablePlan {
    pub(crate) fn prepare(
        map: &Map,
        site: GrowableSite,
        appearance: Option<PreparedGrowableAppearance>,
        home: Option<Residence>,
        job_slots: u32,
    ) -> Result<Self, GrowableLotError> {
        let lot = map.get(site.lot).ok_or(GrowableLotError::MissingLot)?;
        if lot.parent != site.frontage || lot.shape.corners != site.shape.corners {
            return Err(GrowableLotError::MissingRoad);
        }
        if let Some(appearance) = &appearance {
            let development = &appearance.development;
            if development.zone != site.zone
                || development.level != 1
                || development.floors == 0
                || development.site != GrowableSiteState::Active
                || development.business
                    != site.company.map(|_| GrowableBusinessState::AwaitingSpawn)
                || development.planned_jobs != job_slots
                || development.home != home.as_ref().map(|home| home.prototype)
                || home.as_ref().map(|home| home.prototype) != site.home.map(|proto| proto.id)
                || home
                    .as_ref()
                    .is_some_and(|home| !(1..=MAX_PROFILED_SLOTS).contains(&home.capacity))
                || (site.company.is_some() && !(1..=MAX_PROFILED_SLOTS).contains(&job_slots))
            {
                return Err(GrowableLotError::MissingPrototype);
            }
        }

        let placement = map.prepare_checked_growable(lot, site.kind, site.generator, appearance)?;
        Ok(Self {
            placement,
            home,
            job_slots,
            parking: site
                .home
                .and_then(|p| p.parking)
                .or_else(|| site.company.and_then(|p| p.parking)),
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlacedGrowable {
    pub building: BuildingID,
    pub housing_slots: u32,
    pub job_slots: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct GrowableSummary {
    pub zone: ZoneCell,
    pub level: u8,
    pub floors: u8,
    pub roof_z: f32,
    pub height_above_base: f32,
    pub housing_slots: u32,
    pub occupants: usize,
    pub planned_jobs: u32,
    pub active_job_slots: u32,
    pub filled_jobs: usize,
    pub site: GrowableSiteState,
    pub business: Option<GrowableBusinessState>,
}

impl Simulation {
    /// Place a checked growable without spending automatic growth credits.
    pub fn place_zoned_growable(
        &mut self,
        lot: LotID,
        zone: ZoneCell,
    ) -> Result<PlacedGrowable, GrowableLotError> {
        let plan = growth::plan_growable(self, lot, zone)?;
        self.commit_prepared_growable(plan)
    }

    pub(crate) fn commit_prepared_growable(
        &mut self,
        plan: GrowablePlan,
    ) -> Result<PlacedGrowable, GrowableLotError> {
        let GrowablePlan {
            placement,
            home,
            job_slots,
            parking,
        } = plan;
        let building = self.map_mut().commit_prepared_growable(placement)?;
        let mixed = self
            .map()
            .get(building)
            .is_some_and(|site| site.is_mixed_use());
        {
            let mut infos = self.write::<BuildingInfos>();
            infos.insert(building);
            if mixed {
                infos.mark_business_address(building);
            }
        }
        let home_parking = home.is_some();
        let housing_slots = home.as_ref().map_or(0, |home| home.capacity);
        if let Some(home) = home {
            self.write::<Residences>().insert(building, home);
        }
        if let Some(spec) = parking {
            if let Ok(Some(layout)) = crate::map::building_parking::prepare_property_upgrade(
                self,
                building,
                Some(spec),
                home_parking,
            ) {
                crate::map::building_parking::commit_property_upgrade(self, building, Some(layout));
            }
        }
        Ok(PlacedGrowable {
            building,
            housing_slots,
            job_slots,
        })
    }

    /// Committed development and live role counts for a profiled parcel.
    pub fn growable_summary(&self, id: BuildingID) -> Option<GrowableSummary> {
        let map = self.map();
        let building = map.get(id)?;
        let development = building.development()?;
        let infos = self.read::<BuildingInfos>();
        let residences = self.read::<Residences>();
        let business = crate::map_dynamic::active_business(building, &infos, self.world());
        Some(GrowableSummary {
            zone: development.zone,
            level: development.level,
            floors: development.floors,
            roof_z: development.roof_z,
            height_above_base: development.roof_z - building.height,
            housing_slots: residences
                .by_building
                .get(&id)
                .map_or(0, |home| home.capacity),
            occupants: infos.get(id).map_or(0, |info| info.residents.len()),
            planned_jobs: development.planned_jobs,
            active_job_slots: business.map_or(0, |business| business.slots),
            filled_jobs: business.map_or(0, |business| business.filled),
            site: development.site,
            business: development.business,
        })
    }

    pub(crate) fn profiled_business_can_spawn(
        &self,
        id: BuildingID,
        proto: GoodsCompanyID,
    ) -> bool {
        let map = self.map();
        let Some(building) = map.get(id).filter(|building| {
            building.development().is_some()
                && !building.is_orphaned()
                && building.kind == BuildingKind::GoodsCompany(proto)
                && map.lot_origin(id).is_some()
        }) else {
            return false;
        };
        let site = building.development().expect("profiled development");
        if BuildingKind::GoodsCompany(proto).is_mixed_growable() != building.is_mixed_use() {
            return false;
        }
        site.site == GrowableSiteState::Active
            && (!building.is_mixed_use() || site.home.is_some())
            && site.business.is_some_and(|business| {
                business.can_open(crate::map_dynamic::transit::elapsed_ticks(&self.resources).0)
            })
            && self
                .read::<BuildingInfos>()
                .get(id)
                .is_some_and(|info| info.owner.is_none())
            && site.home.is_none_or(|proto| {
                self.read::<Residences>()
                    .by_building
                    .get(&id)
                    .is_some_and(|home| home.prototype == proto && home.capacity > 0)
            })
    }
}

/// A trait that describes an entity, therefore having storage within the world
/// Mutation entry points for an entity store. Human and vehicle stores
/// retain their owner keys and point notices even through generic callers.
pub trait EntityStorage<K: Key, V> {
    fn insert(&mut self, entity: V) -> K;
    fn remove(&mut self, id: K) -> Option<V>;
}

impl<K: Key, V> EntityStorage<K, V> for HopSlotMap<K, V> {
    fn insert(&mut self, entity: V) -> K {
        self.insert(entity)
    }

    fn remove(&mut self, id: K) -> Option<V> {
        self.remove(id)
    }
}

impl EntityStorage<HumanID, HumanEnt> for HumanStorage {
    fn insert(&mut self, entity: HumanEnt) -> HumanID {
        self.insert(entity)
    }

    fn remove(&mut self, id: HumanID) -> Option<HumanEnt> {
        self.remove(id)
    }
}

impl EntityStorage<VehicleID, VehicleEnt> for VehicleStorage {
    fn insert(&mut self, entity: VehicleEnt) -> VehicleID {
        self.insert(entity)
    }

    fn remove(&mut self, id: VehicleID) -> Option<VehicleEnt> {
        self.remove(id)
    }
}

pub trait Entity: 'static + Sized + Send {
    type ID: EntityID<Entity = Self>;
    type Storage: EntityStorage<Self::ID, Self>;

    fn storage(w: &World) -> &HopSlotMap<Self::ID, Self>;
    fn storage_mut(w: &mut World) -> &mut Self::Storage;

    fn insert(w: &mut World, entity: Self) -> Self::ID {
        Self::storage_mut(w).insert(entity)
    }

    fn remove(w: &mut World, id: Self::ID) -> Option<Self> {
        Self::storage_mut(w).remove(id)
    }
}

/// A trait that describes an entity id to be able to find an Entity from an ID
pub trait EntityID: 'static + slotmapd::Key + Send {
    type Entity: Entity<ID = Self>;
}

/// A trait that describes an entity having a position within the world
pub trait WorldTransform: EntityID {
    fn trans(obj: &Self::Entity) -> Transform;
}

mod macros {
    #[macro_export]
    macro_rules! impl_trans {
        ($t:ty) => {
            impl WorldTransform for $t {
                fn trans(obj: &Self::Entity) -> Transform {
                    obj.trans
                }
            }
        };
    }

    #[macro_export]
    macro_rules! impl_entity {
        ($id:ty, $obj:ty, $s:ident) => {
            debug_inspect_impl!($id);

            impl Entity for $obj {
                type ID = $id;
                type Storage = HopSlotMap<Self::ID, Self>;

                fn storage(w: &World) -> &HopSlotMap<Self::ID, Self> {
                    &w.$s
                }

                fn storage_mut(w: &mut World) -> &mut Self::Storage {
                    &mut w.$s
                }
            }

            impl EntityID for $id {
                type Entity = $obj;
            }
        };
    }
}

impl Display for AnyEntity {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            AnyEntity::HumanID(id) => write!(f, "{:?}", id),
            AnyEntity::VehicleID(id) => write!(f, "{:?}", id),
            AnyEntity::TrainID(id) => write!(f, "{:?}", id),
            AnyEntity::WagonID(id) => write!(f, "{:?}", id),
            AnyEntity::FreightStationID(id) => write!(f, "{:?}", id),
            AnyEntity::CompanyID(id) => write!(f, "{:?}", id),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::ActivitySet;

    #[test]
    fn l1_activity_sparse_words_preserve_slot_order_after_mass_removal() {
        let mut set = ActivitySet::default();
        let last = 16_384;
        for slot in 1..=last {
            set.toggle(slot);
        }
        for slot in 2..last {
            set.toggle(slot);
        }
        assert_eq!(set.active_slots().collect::<Vec<_>>(), [1, last]);
        assert_eq!(set.nonempty, [1, 0, 0, 0, 1]);

        set.toggle(last);
        assert_eq!(set.nonempty, [1]);
        for slot in [last, 4096, 64, 2] {
            set.toggle(slot);
        }
        assert_eq!(
            set.active_slots().collect::<Vec<_>>(),
            [1, 2, 64, 4096, last]
        );
    }
}
