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
use crate::utils::par::{for_each_chunk, KernelCtx, KernelRun, MIN_POOLED_ITEMS};
use crate::utils::par_command_buffer::SimDrop;
use crate::{impl_entity, impl_trans, Simulation};
use common::iter::chain;
use common::FastSet;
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
        if matches!(self.vehicle.kind, VehicleKind::Tram) {
            res.write::<crate::map_dynamic::transit::TramTransit>()
                .grants
                .release_all(id);
        }
        lifecycle::vehicle_dropped(sim, id, self.trans.pos, self.vehicle.kind);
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
    /// Humans that own a transport grid collider.
    Collider,
}

impl HumanWork {
    const COUNT: usize = 7;

    const ITINERARY_MEMBERSHIP: u16 =
        (1 << Self::Pedestrian as usize) | (1 << Self::Itinerary as usize);

    fn movement_membership(human: &HumanEnt) -> u16 {
        if human.it.get_point().is_some() {
            return Self::ITINERARY_MEMBERSHIP;
        }
        let needs_itinerary_update = !human.it.is_inert()
            || (human.location == Location::Outside && human.collider.is_some());
        (u16::from(!human.pedestrian.is_still(human)) << Self::Pedestrian as usize)
            | (u16::from(needs_itinerary_update) << Self::Itinerary as usize)
    }

    fn membership(human: &HumanEnt) -> u16 {
        let mut mask = Self::movement_membership(human);
        mask |= u16::from(human.collider.is_some()) << Self::Collider as usize;
        mask |= u16::from(human.router.needs_route_change(&human.location))
            << Self::RouteChanged as usize;
        mask |= u16::from(human.router.has_route_step()) << Self::RouteStep as usize;
        const OUTSIDE: u16 = 1 << HumanWork::Outside as usize;
        const TRANSIT: u16 = 1 << HumanWork::Transit as usize;
        mask | match human.location {
            Location::Outside => {
                let waiting = matches!(
                    human.router.cur_step(),
                    Some(crate::map_dynamic::RoutingStep::WaitAtStop { .. })
                );
                OUTSIDE | u16::from(waiting) * TRANSIT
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

    fn len(&self) -> usize {
        self.words.iter().map(|word| word.count_ones() as usize).sum()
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

/// The employment state of a human that the market reads without visiting it
/// is kept in the two bits of a slot's mask above its `HumanWork` sets.
const ENGAGED_WORK: u16 = 1 << HumanWork::COUNT;
const ENGAGED_HIRE: u16 = 1 << (HumanWork::COUNT + 1);
const ENGAGED: u16 = ENGAGED_WORK | ENGAGED_HIRE;
const _: () = assert!(HumanWork::COUNT + 2 <= u16::BITS as usize);

fn engagement(human: &HumanEnt) -> u16 {
    // Most humans have bought nothing pending, which the first test settles.
    let hire = !human.bought.0.is_empty() && {
        static JOB: std::sync::OnceLock<prototypes::ItemID> = std::sync::OnceLock::new();
        let job = JOB.get_or_init(|| prototypes::ItemID::new("job-opening"));
        human
            .bought
            .0
            .get(job)
            .is_some_and(|trades| !trades.is_empty())
    };
    (u16::from(human.work.is_some()) * ENGAGED_WORK) | (u16::from(hire) * ENGAGED_HIRE)
}

#[derive(Default)]
struct HumanTransportIndex {
    curb: BTreeMap<ParkingSpotID, HumanID>,
    by_human: slotmapd::SecondaryMap<HumanID, HumanTransportRefs>,
    owners: BTreeMap<VehicleID, BTreeSet<HumanID>>,
    riders: BTreeMap<VehicleID, BTreeSet<HumanID>>,
    transit_riders: BTreeMap<VehicleID, BTreeSet<HumanID>>,
}

#[derive(Default)]
struct HumanTransportRefs {
    curb: Vec<ParkingSpotID>,
    owned: Option<VehicleID>,
    riding: Option<VehicleID>,
    transit: Option<VehicleID>,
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
        // INT-B: transit riders join the same cleanup (tram-tre).
        if refs.transit.is_some() {
            Self::replace_vehicle(id, &mut self.transit_riders, refs.transit, None);
        }
        for bay in refs.curb {
            if self.curb.get(&bay) == Some(&id) {
                self.curb.remove(&bay);
            }
        }
    }

    fn update_transit(&mut self, id: HumanID, human: Option<&HumanEnt>) {
        let transit = human.and_then(|human| match human.location {
            Location::Transit(vehicle) => Some(vehicle),
            _ => None,
        });
        if !self.by_human.contains_key(id) {
            if transit.is_none() {
                return;
            }
            self.by_human.insert(id, HumanTransportRefs::default());
        }
        let refs = &mut self.by_human[id];
        if refs.transit != transit {
            Self::replace_vehicle(id, &mut self.transit_riders, refs.transit, transit);
            refs.transit = transit;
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
    slots: Vec<(HumanID, u16)>,
    sets: [ActivitySet; HumanWork::COUNT],
    transport: HumanTransportIndex,
    dirty: bool,
    /// Humans holding `Work`; only meaningful while not dirty.
    employed: usize,
    /// Advances when a human may have lost `Work` or left the world.
    released: u64,
    /// Advances when a human may have gained `Work` or a pending hire, or left the world.
    engaged: u64,
    #[cfg(test)]
    full_scan: bool,
}

impl HumanActivity {
    fn slot(id: HumanID) -> usize {
        // HopSlotMap iteration visits increasing slot indices. In the pinned
        // slotmapd format these occupy the low 32 bits, below the generation.
        id.data().as_ffi() as u32 as usize
    }

    /// The state of the humans is no longer known: whoever cached a fact
    /// about their employment must look again.
    fn invalidate(&mut self) {
        self.dirty = true;
        self.released += 1;
        self.engaged += 1;
    }

    fn register(&mut self, id: HumanID, human: &HumanEnt) {
        let slot = Self::slot(id);
        if slot >= self.slots.len() {
            self.slots.resize(slot + 1, (HumanID::null(), 0));
        }
        self.slots[slot].0 = id;
        self.transport.register(id, human);
        self.transport.update_transit(id, Some(human));
        self.set(slot, HumanWork::membership(human) | engagement(human));
    }

    fn forget(&mut self, slot: usize) {
        self.set(slot, 0);
        self.engaged += 1;
    }

    fn set(&mut self, slot: usize, mask: u16) {
        let previous = &mut self.slots[slot].1;
        let changed = *previous ^ mask;
        if changed == 0 {
            return;
        }
        let before = *previous;
        *previous = mask;
        for kind in set_bits(u64::from(changed & !ENGAGED)) {
            self.sets[kind].toggle(slot);
        }
        if changed & ENGAGED == 0 {
            return;
        }
        match (before & ENGAGED_WORK != 0, mask & ENGAGED_WORK != 0) {
            (false, true) => self.employed += 1,
            (true, false) => {
                self.employed -= 1;
                self.released += 1;
            }
            _ => {}
        }
        if mask & !before & ENGAGED != 0 {
            self.engaged += 1;
        }
    }

    fn refresh(&mut self, id: HumanID, human: &HumanEnt) {
        if self.dirty {
            self.released += 1;
            self.engaged += 1;
        } else {
            self.transport.update_transit(id, Some(human));
            self.transport.update(id, human);
            self.set(
                Self::slot(id),
                HumanWork::membership(human) | engagement(human),
            );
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
            self.employed = 0;
            for set in &mut self.sets {
                set.clear();
            }
            for (id, human) in humans {
                self.register(id, human);
            }
            self.dirty = false;
            self.released += 1;
            self.engaged += 1;
        }
    }

    fn settled(&self, kind: HumanWork) -> Option<impl Iterator<Item = HumanID> + '_> {
        #[cfg(test)]
        if self.full_scan {
            return None;
        }
        (!self.dirty).then(|| {
            self.sets[kind as usize]
                .active_slots()
                .map(|slot| self.slots[slot].0)
        })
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

/// Compatibility for raw fixture editing. Any mutable slot-map access dirties
/// the work sets, including writes through indexing, iterators and generic storage.
impl DerefMut for HumanStorage {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.activity.invalidate();
        &mut self.entities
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
        // Raw slot-map edits must also advance the release/engagement counters
        // so cached roster and buy-order verdicts are rebuilt (as before the
        // pose journal, when every mutable access went through DerefMut).
        self.activity.invalidate();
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
        self.activity.invalidate();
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

    /// Members of a work set, or every human while the index is stale.
    pub(crate) fn active_len(&self, kind: HumanWork) -> usize {
        #[cfg(test)]
        if self.activity.full_scan {
            return self.entities.len();
        }
        if self.activity.dirty {
            return self.entities.len();
        }
        self.activity.sets[kind as usize].len()
    }

    /// The humans in a work set, in slot order, when the sets are current.
    /// A dirty index returns `None`: scan the storage instead.
    pub(crate) fn settled_active(&self, kind: HumanWork) -> Option<impl Iterator<Item = HumanID> + '_> {
        self.activity.settled(kind)
    }

    #[cfg(test)]
    pub(crate) fn activity_is_stale(&self) -> bool {
        self.activity.dirty
    }

    /// Humans holding `Work`. Kept per edit, so it costs nothing to read; storage
    /// that was edited without the edit API is counted.
    pub(crate) fn employed(&self) -> usize {
        if self.activity.dirty {
            return self.entities.values().filter(|h| h.work.is_some()).count();
        }
        self.activity.employed
    }

    /// Changes whenever a human may have lost `Work` or left the world, and
    /// otherwise stays put. An unchanged value means everyone who held `Work` still does.
    pub(crate) fn work_released(&self) -> u64 {
        self.activity.released
    }

    /// Changes whenever a human may have gained `Work` or a pending hire, or left
    /// the world. An unchanged value means nobody became unable to apply for a job.
    pub(crate) fn work_engaged(&self) -> u64 {
        self.activity.engaged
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

    pub fn transit_riders(&self, vehicle: VehicleID) -> impl Iterator<Item = HumanID> + '_ {
        let is_rider = move |human: &HumanEnt| human.location == Location::Transit(vehicle);
        if self.activity.dirty {
            return itertools::Either::Left(
                self.entities
                    .iter()
                    .filter_map(move |(id, human)| is_rider(human).then_some(id)),
            );
        }
        let riders = self
            .activity
            .transport
            .transit_riders
            .get(&vehicle)
            .into_iter()
            .flatten()
            .copied()
            .filter(move |&id| self.entities.get(id).is_some_and(is_rider));
        itertools::Either::Right(riders)
    }

    pub(crate) fn edit_active_movement_in_pool(
        &mut self,
        kind: HumanWork,
        kernel: KernelCtx<'_>,
        edit: impl Fn(&mut HumanEnt) + Send + Sync,
    ) -> KernelRun {
        let mut ids = Vec::new();
        self.collect_active(kind, &mut ids);
        let run = if ids.len() <= MIN_POOLED_ITEMS {
            for &id in &ids {
                self.edit(id, &edit);
            }
            KernelRun::Fallback {
                items: ids.len(),
            }
        } else {
            let mut active = ids.iter().peekable();
            let mut batch = Vec::with_capacity(ids.len());
            for (id, human) in &mut self.entities {
                if active.next_if_eq(&&id).is_some() {
                    batch.push((id, human, 0));
                    if active.peek().is_none() {
                        break;
                    }
                }
            }
            debug_assert_eq!(batch.len(), ids.len());
            // A worker panic can leave a partially edited batch. Rebuild the
            // derived index if the caller catches it and reuses the world.
            self.activity.dirty = true;
            for_each_chunk(kernel, &mut batch, |_, chunk| {
                for (_, human, membership) in chunk {
                    edit(human);
                    *membership = HumanWork::movement_membership(human);
                }
            });
            for (id, _, membership) in batch {
                let slot = HumanActivity::slot(id);
                let previous = self.activity.slots[slot].1;
                self.activity.set(
                    slot,
                    (previous & !HumanWork::ITINERARY_MEMBERSHIP) | membership,
                );
            }
            self.activity.dirty = false;
            KernelRun::parallel(ids.len())
        };
        run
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
        if self.activity.dirty {
            self.activity.invalidate();
        } else {
            self.activity.transport.unregister(id);
            self.activity.forget(HumanActivity::slot(id));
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

/// Vehicle work that can be skipped at a phase's entry.
#[derive(Clone, Copy, Debug)]
pub(crate) enum VehicleWork {
    /// Vehicles that own a transport grid collider.
    Collider,
    /// Vehicles actively parking or returning to their depot.
    Parking,
    /// Vehicles whose itinerary can still move them.
    Moving,
}

impl VehicleWork {
    const COUNT: usize = 3;

    fn needs_parking_step(state: &VehicleState) -> bool {
        matches!(
            state,
            VehicleState::RoadToPark(..) | VehicleState::ReturningToDepot { .. }
        )
    }

    fn membership(vehicle: &VehicleEnt) -> u8 {
        (u8::from(vehicle.collider.is_some()) << Self::Collider as usize)
            | (u8::from(Self::needs_parking_step(&vehicle.vehicle.state)) << Self::Parking as usize)
            | (u8::from(!vehicle.it.is_inert()) << Self::Moving as usize)
    }
}

#[derive(Default)]
struct PooledVehicleEdit {
    membership: Option<u8>,
    collider_changed: bool,
    pose_changed: bool,
}

/// Distinct touches kept before the sets are rebuilt from the storage instead.
const MIN_TOUCH_LIMIT: usize = 1_024;

#[derive(Default)]
struct VehicleActivity {
    slots: Vec<(VehicleID, u8)>,
    sets: [ActivitySet; VehicleWork::COUNT],
    // Vehicles handed out mutably since the sets were last settled. Their
    // membership is recomputed when a set is next read.
    touched: FastSet<VehicleID>,
    dirty: bool,
    #[cfg(test)]
    rebuilds: usize,
}

impl VehicleActivity {
    fn slot(id: VehicleID) -> usize {
        // Same slot layout as the human index.
        id.data().as_ffi() as u32 as usize
    }

    fn register(&mut self, id: VehicleID, vehicle: &VehicleEnt) {
        let slot = Self::slot(id);
        if slot >= self.slots.len() {
            self.slots.resize(slot + 1, (VehicleID::null(), 0));
        }
        self.slots[slot].0 = id;
        self.set(slot, VehicleWork::membership(vehicle));
    }

    fn unregister(&mut self, id: VehicleID) {
        let slot = Self::slot(id);
        if self.slots.get(slot).is_some_and(|&(owner, _)| owner == id) {
            self.set(slot, 0);
        }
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

    fn touch(&mut self, id: VehicleID, population: usize) {
        if self.dirty {
            return;
        }
        if self.touched.insert(id) && self.touched.len() > MIN_TOUCH_LIMIT.max(population / 4) {
            self.dirty = true;
            self.touched.clear();
        }
    }

    fn settle(&mut self, vehicles: &HopSlotMap<VehicleID, VehicleEnt>) {
        if self.dirty {
            self.slots.clear();
            for set in &mut self.sets {
                set.clear();
            }
            for (id, vehicle) in vehicles {
                self.register(id, vehicle);
            }
            self.touched.clear();
            self.dirty = false;
            #[cfg(test)]
            {
                self.rebuilds += 1;
            }
        } else if !self.touched.is_empty() {
            let mut touched = std::mem::take(&mut self.touched);
            #[allow(
                clippy::iter_over_hash_type,
                reason = "updates commute across slots and stale generations cannot unregister a successor"
            )]
            for id in touched.drain() {
                match vehicles.get(id) {
                    Some(vehicle) => self.register(id, vehicle),
                    None => self.unregister(id),
                }
            }
            self.touched = touched;
        }
    }

    fn is_settled(&self) -> bool {
        !self.dirty && self.touched.is_empty()
    }
}

/// Slot indices are deduplicated until the grid reads them. If a slot is
/// reused in the meantime, only its final generation can own a collider.
struct VehicleColliderChanges {
    invalidated: bool,
    queued: Vec<usize>,
    marked: Vec<bool>,
}

impl Default for VehicleColliderChanges {
    fn default() -> Self {
        Self {
            invalidated: true,
            queued: Vec::new(),
            marked: Vec::new(),
        }
    }
}

impl VehicleColliderChanges {
    fn mark(&mut self, slot: usize) {
        if self.invalidated {
            return;
        }
        if slot >= self.marked.len() {
            self.marked.resize(slot + 1, false);
        }
        if !std::mem::replace(&mut self.marked[slot], true) {
            self.queued.push(slot);
        }
    }
}

fn vehicle_collider_state(vehicle: &VehicleEnt) -> Option<(Transporter, [u32; 6], u64)> {
    let collider = vehicle.collider?;
    let pos = vehicle.trans.pos;
    let dir = vehicle.trans.dir;
    let pose = [pos.x, pos.y, pos.z, dir.x, dir.y, vehicle.speed.0].map(f32::to_bits);
    Some((collider, pose, vehicle.vehicle.flag))
}

/// Ordered vehicle storage with derived work sets. The serialized representation
/// is the underlying slot map, including its slot generations.
///
/// Mutable access through `get_mut`, `IndexMut`, `insert`, `remove` and the
/// `edit_*` methods keeps the work sets incremental. Any other mutable access
/// reaches the slot map through `DerefMut` and rebuilds the sets when next read.
#[derive(Default, Serialize)]
#[serde(transparent)]
pub struct VehicleStorage {
    entities: HopSlotMap<VehicleID, VehicleEnt>,
    #[serde(skip)]
    activity: VehicleActivity,
    #[serde(skip)]
    collider_changes: VehicleColliderChanges,
    #[serde(skip)]
    pub(crate) poses: Mutex<PoseJournal<VehicleID>>,
}

impl<'de> Deserialize<'de> for VehicleStorage {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let entities = HopSlotMap::deserialize(deserializer)?;
        let poses = pose_roster(entities.keys());
        Ok(Self {
            entities,
            activity: unindexed_vehicles(),
            collider_changes: VehicleColliderChanges::default(),
            poses,
        })
    }
}

fn unindexed_vehicles() -> VehicleActivity {
    VehicleActivity {
        dirty: true,
        ..Default::default()
    }
}

impl Deref for VehicleStorage {
    type Target = HopSlotMap<VehicleID, VehicleEnt>;

    fn deref(&self) -> &Self::Target {
        &self.entities
    }
}

/// Compatibility for raw fixture editing: mutable slot-map access dirties the sets.
impl DerefMut for VehicleStorage {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.invalidate_index();
        &mut self.entities
    }
}

impl<'a> IntoIterator for &'a VehicleStorage {
    type Item = (VehicleID, &'a VehicleEnt);
    type IntoIter = slotmapd::hop::Iter<'a, VehicleID, VehicleEnt>;

    fn into_iter(self) -> Self::IntoIter {
        self.entities.iter()
    }
}

impl std::ops::Index<VehicleID> for VehicleStorage {
    type Output = VehicleEnt;

    fn index(&self, id: VehicleID) -> &VehicleEnt {
        &self.entities[id]
    }
}

impl std::ops::IndexMut<VehicleID> for VehicleStorage {
    fn index_mut(&mut self, id: VehicleID) -> &mut VehicleEnt {
        let population = self.entities.len();
        let vehicle = &mut self.entities[id];
        self.activity.touch(id, population);
        self.collider_changes.mark(VehicleActivity::slot(id));
        self.poses.get_mut().unwrap().touch(id);
        vehicle
    }
}

/// The storage keeps this guard until the edit callback returns. The index
/// holds the old membership until the guard drops.
pub(crate) struct VehicleEdit<'a> {
    id: VehicleID,
    vehicle: &'a mut VehicleEnt,
    activity: &'a mut VehicleActivity,
    collider_changes: &'a mut VehicleColliderChanges,
    before: Option<(Transporter, [u32; 6], u64)>,
}

impl VehicleEdit<'_> {
    fn new<'a>(
        id: VehicleID,
        vehicle: &'a mut VehicleEnt,
        activity: &'a mut VehicleActivity,
        collider_changes: &'a mut VehicleColliderChanges,
    ) -> VehicleEdit<'a> {
        VehicleEdit {
            id,
            before: vehicle_collider_state(vehicle),
            vehicle,
            activity,
            collider_changes,
        }
    }
}

impl Deref for VehicleEdit<'_> {
    type Target = VehicleEnt;

    fn deref(&self) -> &Self::Target {
        self.vehicle
    }
}

impl DerefMut for VehicleEdit<'_> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.vehicle
    }
}

impl Drop for VehicleEdit<'_> {
    #[inline]
    fn drop(&mut self) {
        let slot = VehicleActivity::slot(self.id);
        if !self.activity.dirty {
            self.activity.set(slot, VehicleWork::membership(self.vehicle));
        }
        if self.before != vehicle_collider_state(self.vehicle) {
            self.collider_changes.mark(slot);
        }
    }
}

impl VehicleStorage {
    /// Visits every vehicle in slot order. Raw iteration keeps the pose journal
    /// current as well as rebuilding the derived sets.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (VehicleID, &mut VehicleEnt)> {
        self.invalidate_index();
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
        let population = self.entities.len();
        let vehicle = self.entities.get_mut(id)?;
        self.activity.touch(id, population);
        self.collider_changes.mark(VehicleActivity::slot(id));
        self.poses.get_mut().unwrap().touch(id);
        Some(vehicle)
    }

    pub fn insert(&mut self, vehicle: VehicleEnt) -> VehicleID {
        let has_collider = vehicle.collider.is_some();
        let id = self.entities.insert(vehicle);
        if has_collider {
            self.collider_changes.mark(VehicleActivity::slot(id));
        }
        if !self.activity.dirty {
            self.activity.register(id, &self.entities[id]);
        }
        let poses = self.poses.get_mut().unwrap();
        poses.roster.insert(id);
        poses.touch(id);
        id
    }

    pub fn remove(&mut self, id: VehicleID) -> Option<VehicleEnt> {
        let vehicle = self.entities.remove(id)?;
        if vehicle.collider.is_some() {
            self.collider_changes.mark(VehicleActivity::slot(id));
        }
        if !self.activity.dirty {
            self.activity.unregister(id);
        }
        let poses = self.poses.get_mut().unwrap();
        poses.roster.remove(&id);
        poses.touch(id);
        Some(vehicle)
    }

    /// Visits every vehicle in slot order.
    pub(crate) fn edit_each(&mut self, mut edit: impl FnMut(VehicleID, &mut VehicleEdit<'_>)) {
        let poses_enabled = self.poses.get_mut().unwrap().enabled;
        for (id, vehicle) in &mut self.entities {
            let before = poses_enabled
                .then(|| crate::info_views::traffic::vehicle_pose(vehicle));
            let mut vehicle =
                VehicleEdit::new(id, vehicle, &mut self.activity, &mut self.collider_changes);
            edit(id, &mut vehicle);
            if poses_enabled
                && before.is_some_and(|before| {
                    before != crate::info_views::traffic::vehicle_pose(&vehicle)
                })
            {
                self.poses.get_mut().unwrap().touch(id);
            }
        }
    }

    /// Visits the vehicles in a work set in slot order.
    pub(crate) fn edit_active(
        &mut self,
        kind: VehicleWork,
        mut edit: impl FnMut(VehicleID, &mut VehicleEdit<'_>),
    ) {
        self.visit_active_mut(kind, |_, id, entity, activity, changes| {
            let mut vehicle = VehicleEdit::new(id, entity, activity, changes);
            edit(id, &mut vehicle);
        });
    }

    /// Vehicle decisions can update the pose, speed and driving state. The
    /// itinerary and collider handle stay fixed throughout the pass.
    pub(crate) fn edit_vehicle_colliders(
        &mut self,
        mut edit: impl FnMut(
            VehicleID,
            &Itinerary,
            &mut Transform,
            &mut Speed,
            &mut Vehicle,
            Transporter,
        ),
    ) {
        self.visit_active_mut(
            VehicleWork::Collider,
            |slot, id, entity, activity, changes| {
                let before = vehicle_collider_state(entity);
                let parking = VehicleWork::needs_parking_step(&entity.vehicle.state);
                let VehicleEnt {
                    trans,
                    speed,
                    vehicle,
                    it,
                    collider,
                } = entity;
                edit(id, it, trans, speed, vehicle, collider.unwrap());
                if parking != VehicleWork::needs_parking_step(&vehicle.state) {
                    activity.set(slot, VehicleWork::membership(entity));
                }
                if before != vehicle_collider_state(entity) {
                    changes.mark(slot);
                }
            },
        );
    }

    /// `edit_vehicle_colliders` over fixed chunks of the active set. Membership
    /// and collider-change bookkeeping is applied serially in slot order, so the
    /// derived index is identical for every pool size. A batch that fits one
    /// chunk runs on the caller's thread.
    pub(crate) fn edit_vehicle_colliders_in_pool(
        &mut self,
        kernel: KernelCtx<'_>,
        edit: impl Fn(VehicleID, &Itinerary, &mut Transform, &mut Speed, &mut Vehicle, Transporter)
            + Send
            + Sync,
    ) -> KernelRun {
        self.activity.settle(&self.entities);
        let poses_enabled = self.poses.get_mut().unwrap().enabled;
        let slots: Vec<usize> = self.activity.sets[VehicleWork::Collider as usize]
            .active_slots()
            .collect();
        if slots.len() <= MIN_POOLED_ITEMS {
            self.edit_vehicle_colliders(|id, it, trans, speed, vehicle, collider| {
                edit(id, it, trans, speed, vehicle, collider)
            });
            return KernelRun::Fallback { items: slots.len() };
        }
        let mut active = slots.iter().map(|&slot| self.activity.slots[slot].0).peekable();
        let mut batch = Vec::with_capacity(slots.len());
        for (id, vehicle) in &mut self.entities {
            if active.next_if_eq(&id).is_some() {
                batch.push((id, vehicle, PooledVehicleEdit::default()));
                if active.peek().is_none() {
                    break;
                }
            }
        }
        // The results are paired with `slots` by position, so a stale member
        // must stop here as the serial pass does, not shift the bookkeeping.
        assert_eq!(batch.len(), slots.len());
        // A worker panic can leave a partially edited batch. Rebuild the
        // activity sets and the collider-change queue if the caller catches it
        // and reuses the world.
        // `batch` borrows the entities, so this is `invalidate_index` by field.
        let was_invalidated = self.collider_changes.invalidated;
        self.activity.dirty = true;
        self.collider_changes.invalidated = true;
        for_each_chunk(kernel, &mut batch, |_, chunk| {
            for (id, entity, result) in chunk {
                let before = vehicle_collider_state(entity);
                let parking = VehicleWork::needs_parking_step(&entity.vehicle.state);
                let pose_before =
                    poses_enabled.then(|| crate::info_views::traffic::vehicle_pose(entity));
                let VehicleEnt {
                    trans,
                    speed,
                    vehicle,
                    it,
                    collider,
                } = &mut **entity;
                edit(*id, it, trans, speed, vehicle, collider.unwrap());
                result.membership = (parking != VehicleWork::needs_parking_step(&vehicle.state))
                    .then(|| VehicleWork::membership(entity));
                result.collider_changed = before != vehicle_collider_state(entity);
                result.pose_changed = poses_enabled
                    && pose_before.is_some_and(|before| {
                        before != crate::info_views::traffic::vehicle_pose(entity)
                    });
            }
        });
        let results: Vec<_> = batch
            .into_iter()
            .map(|(id, _, result)| (id, result))
            .collect();
        // `mark` ignores slots while the queue is invalidated, so the flag goes
        // back to what it was before the results are recorded.
        self.collider_changes.invalidated = was_invalidated;
        for (&slot, (id, result)) in slots.iter().zip(results) {
            if let Some(membership) = result.membership {
                self.activity.set(slot, membership);
            }
            if result.collider_changed {
                self.collider_changes.mark(slot);
            }
            if result.pose_changed {
                self.poses.get_mut().unwrap().touch(id);
            }
        }
        self.activity.dirty = false;
        KernelRun::parallel(slots.len())
    }

    fn visit_active_mut(
        &mut self,
        kind: VehicleWork,
        mut visit: impl FnMut(
            usize,
            VehicleID,
            &mut VehicleEnt,
            &mut VehicleActivity,
            &mut VehicleColliderChanges,
        ),
    ) {
        self.activity.settle(&self.entities);
        let kind = kind as usize;
        let poses_enabled = self.poses.get_mut().unwrap().enabled;
        // A callback can only change its current slot. Copying each word
        // keeps the phase's order while allowing the callback to refresh it.
        for group in 0..self.activity.sets[kind].nonempty.len() {
            let blocks = self.activity.sets[kind].nonempty.get(group).copied().unwrap_or(0);
            for bit in set_bits(blocks) {
                let block = group * 64 + bit;
                let slots = self.activity.sets[kind].words[block];
                for offset in set_bits(slots) {
                    let slot = block * 64 + offset;
                    let id = self.activity.slots[slot].0;
                    let vehicle = &mut self.entities[id];
                    let before = poses_enabled
                        .then(|| crate::info_views::traffic::vehicle_pose(vehicle));
                    visit(
                        slot,
                        id,
                        vehicle,
                        &mut self.activity,
                        &mut self.collider_changes,
                    );
                    if poses_enabled
                        && before.is_some_and(|before| {
                            before != crate::info_views::traffic::vehicle_pose(vehicle)
                        })
                    {
                        self.poses.get_mut().unwrap().touch(id);
                    }
                }
            }
        }
    }

    /// Members of a work set, or every vehicle while the index is stale.
    pub(crate) fn active_len(&self, kind: VehicleWork) -> usize {
        if self.activity.dirty {
            return self.entities.len();
        }
        self.activity.sets[kind as usize].len()
    }

    /// The vehicles in a work set, in slot order, when the sets are current.
    /// Stale sets return `None`: scan the storage instead.
    pub(crate) fn settled_active(
        &self,
        kind: VehicleWork,
    ) -> Option<impl Iterator<Item = VehicleID> + '_> {
        self.activity.is_settled().then(|| {
            self.activity.sets[kind as usize]
                .active_slots()
                .map(|slot| self.activity.slots[slot].0)
        })
    }

    fn invalidate_index(&mut self) {
        self.activity.dirty = true;
        self.collider_changes.invalidated = true;
    }

    pub(crate) fn collider_changes_invalidated(&self) -> bool {
        self.collider_changes.invalidated
    }

    pub(crate) fn clear_collider_changes(&mut self) {
        let changes = &mut self.collider_changes;
        for slot in changes.queued.drain(..) {
            changes.marked[slot] = false;
        }
        changes.invalidated = false;
    }

    pub(crate) fn visit_collider_changes(
        &mut self,
        mut visit: impl FnMut(usize, Option<(VehicleID, &VehicleEnt)>),
    ) {
        self.settle();
        let changes = &mut self.collider_changes;
        debug_assert!(!changes.invalidated);
        for slot in changes.queued.drain(..) {
            changes.marked[slot] = false;
            let entity = self
                .activity
                .slots
                .get(slot)
                .and_then(|&(id, _)| self.entities.get(id).map(|vehicle| (id, vehicle)));
            visit(slot, entity);
        }
    }

    /// The queued changes without visiting them, as `(slot, owner)`, clearing
    /// the queue. The owner is `None` when the slot no longer holds a vehicle.
    pub(crate) fn drain_collider_changes(&mut self) -> Vec<(usize, Option<VehicleID>)> {
        self.settle();
        let changes = &mut self.collider_changes;
        debug_assert!(!changes.invalidated);
        let mut drained = Vec::with_capacity(changes.queued.len());
        for slot in changes.queued.drain(..) {
            changes.marked[slot] = false;
            let id = self
                .activity
                .slots
                .get(slot)
                .map(|&(id, _)| id)
                .filter(|&id| self.entities.contains_key(id));
            drained.push((slot, id));
        }
        drained
    }

    pub(crate) fn collider_change_count(&self) -> usize {
        self.collider_changes.queued.len()
    }

    fn settle(&mut self) {
        self.activity.settle(&self.entities);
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
        self.humans.activity.invalidate();
        self.vehicles.invalidate_index();
    }

    pub fn reconcile_derived(&mut self, _phase: &'static str) {
        self.humans.activity.rebuild(&self.humans.entities);
        self.vehicles.settle();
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
                VehicleKind::Tram => RoadUserKind::Tram,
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
        {
            let map = self.map();
            let site = map.get(building).expect("placed growable");
            let mut infos = self.write::<BuildingInfos>();
            infos.insert(building);
            if home.is_some() {
                infos.register_home(building, site.door_pos.xy());
            }
            if site.is_mixed_use() {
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
    use super::*;
    use crate::economy::{Trade, TradeTarget};
    use crate::map::Density;
    use crate::souls::desire::WorkKind;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::SoulID;
    use common::saveload::{Bincode, Encoder};
    use geom::vec3;
    use prototypes::{Money, ResidencePrototypeID};

    fn city() -> (TestCtx, Vec<HumanID>) {
        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(500.0, 100.0, 0.0)]);
        let house = ctx.build_house_near(Vec2::new(150.0, 125.0));
        ctx.g.write::<Residences>().by_building.insert(
            house,
            Residence {
                prototype: ResidencePrototypeID::new("residence-low-l1"),
                density: Density::Low,
                level: 1,
                capacity: 6,
            },
        );
        let humans = (0..4)
            .map(|_| spawn_human(&mut ctx.g, house).unwrap())
            .collect();
        ctx.g.world.reconcile_derived("test");
        (ctx, humans)
    }

    fn work(ctx: &TestCtx) -> Work {
        let building = *ctx.g.read::<Residences>().by_building.keys().next().unwrap();
        Work::new(building, WorkKind::Worker, 0.0)
    }

    #[test]
    fn int_b_f_tram_rider_transfer_and_removal_while_index_is_dirty() {
        let (mut ctx, humans) = city();
        let rider = humans[0];
        let [first, second] =
            [1, 2].map(|index| VehicleID::from(slotmapd::KeyData::from_ffi((1 << 32) | index)));
        let world = &mut ctx.g.world;
        world.edit_human(rider, |human| human.location = Location::Transit(first));
        assert_eq!(
            world.humans.transit_riders(first).collect::<Vec<_>>(),
            [rider]
        );
        assert_eq!(world.humans.transit_riders(second).count(), 0);

        world.invalidate_derived("test dirty transit rider index");
        world.edit_human(rider, |human| human.location = Location::Transit(second));
        assert!(world.humans.activity.dirty);
        assert_eq!(world.humans.transit_riders(first).count(), 0);
        assert_eq!(
            world.humans.transit_riders(second).collect::<Vec<_>>(),
            [rider]
        );
        assert!(world.humans.remove(rider).is_some());
        assert!(world.humans.activity.dirty);
        assert_eq!(world.humans.transit_riders(second).count(), 0);
    }

    #[test]
    fn scale16_human_collider_and_employment_remain_independent() {
        let (mut ctx, humans) = city();
        let id = humans[0];
        let work = work(&ctx);
        let pos = ctx.g.world.humans[id].trans.pos;
        let collider = crate::transportation::put_pedestrian_in_transport_grid(
            &mut ctx.g.write::<TransportGrid>(),
            pos,
        );
        let job = prototypes::ItemID::new("job-opening");
        let trade = Trade {
            buyer: TradeTarget(SoulID::Human(id)),
            seller: TradeTarget(SoulID::Human(humans[1])),
            qty: 1,
            kind: job,
            money_delta: Money::ZERO,
        };
        let world = &mut ctx.g.world;
        world.edit_human(id, |human| {
            human.location = Location::Outside;
            human.collider = Some(collider);
            human.work = Some(work);
        });
        let engaged = world.humans.work_engaged();
        world.edit_human(id, |human| human.bought.0.entry(job).or_default().push(trade));
        assert_ne!(world.humans.work_engaged(), engaged);

        world.invalidate_derived("test");
        world.reconcile_derived("test");
        let mut active = Vec::new();
        world.collect_active(HumanWork::Collider, &mut active);
        assert_eq!(active, [id]);
        assert_eq!(world.humans.employed(), 1);

        let released = world.humans.work_released();
        world.edit_human(id, |human| human.collider = None);
        world.collect_active(HumanWork::Collider, &mut active);
        assert!(active.is_empty());
        assert_eq!(world.humans.employed(), 1);
        assert_eq!(world.humans.work_released(), released);
    }

    /// A world with more moving cars than the pooled edit's fallback size.
    fn many_cars() -> TestCtx {
        use crate::transportation::{spawn_driving_vehicle, VehicleKind};
        use geom::{Transform, Vec3};

        let mut ctx = TestCtx::new_fast();
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
        for index in 0..MIN_POOLED_ITEMS + 8 {
            let pos = vec3(60.0 + (index % 35) as f32 * 11.0, 400.0 + (index / 35) as f32 * 11.0, 0.0);
            spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, Transform::new_dir(pos, Vec3::X))
                .unwrap();
        }
        ctx
    }

    /// Cost of the pass that gathers the active set's entities: it walks the
    /// storage in slot order up to the last active slot. Measures a quarter of
    /// 20,000 humans active. Run with `--release --ignored --nocapture`.
    #[test]
    #[ignore = "timing probe, not a check"]
    fn scale_s6_active_walk_cost() {
        const HUMANS: usize = 20_000;
        const REPS: u32 = 500;
        let (mut ctx, humans) = city();
        let template = Bincode::encode(&ctx.g.world.humans[humans[0]]).unwrap();
        for _ in humans.len()..HUMANS {
            let mut human: HumanEnt = Bincode::decode(&template).unwrap();
            human.collider = None;
            ctx.g.world.insert(human);
        }
        let entities = &mut ctx.g.world.humans.entities;
        let ids: Vec<HumanID> = entities.keys().step_by(4).collect();
        let start = std::time::Instant::now();
        let mut found = 0;
        for _ in 0..REPS {
            let mut active = ids.iter().peekable();
            for (id, _) in &mut *entities {
                if active.next_if_eq(&&id).is_some() {
                    found += 1;
                    if active.peek().is_none() {
                        break;
                    }
                }
            }
        }
        let per_pass = start.elapsed() / REPS;
        assert_eq!(found, REPS as usize * ids.len());
        eprintln!(
            "walk of {} entities for {} active: {per_pass:?} per pass; HumanEnt is {} bytes",
            entities.len(),
            ids.len(),
            std::mem::size_of::<HumanEnt>()
        );
    }

    #[test]
    fn scale_s6_pooled_vehicle_edit_queues_the_collider_changes_it_makes() {
        let mut ctx = many_cars();
        let vehicles = &mut ctx.g.world.vehicles;
        vehicles.edit_vehicle_colliders_in_pool(KernelCtx::Serial, |_, _, _, _, _, _| {});
        vehicles.clear_collider_changes();
        assert_eq!(vehicles.collider_change_count(), 0);

        let run = vehicles.edit_vehicle_colliders_in_pool(KernelCtx::Serial, |_, _, trans, _, _, _| {
            trans.pos.x += 1.0;
        });
        assert!(matches!(run, KernelRun::Parallel { .. }));
        assert!(!vehicles.collider_changes_invalidated());
        assert_eq!(vehicles.collider_change_count(), MIN_POOLED_ITEMS + 8);
    }

    #[test]
    fn scale_s6_panicking_pooled_vehicle_edit_leaves_derived_state_invalidated() {
        let mut ctx = many_cars();
        let vehicles = &mut ctx.g.world.vehicles;
        let run = vehicles.edit_vehicle_colliders_in_pool(KernelCtx::Serial, |_, _, _, _, _, _| {});
        assert!(matches!(run, KernelRun::Parallel { .. }));
        vehicles.clear_collider_changes();
        assert!(!vehicles.collider_changes_invalidated());

        let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            vehicles.edit_vehicle_colliders_in_pool(KernelCtx::Serial, |_, _, _, _, _, _| {
                panic!("edit failed")
            })
        }));
        assert!(caught.is_err());
        assert!(vehicles.collider_changes_invalidated());
    }

    #[test]
    fn scale_s2b_employed_count_and_work_revisions_follow_every_edit() {
        let (mut ctx, h) = city();
        let w = work(&ctx);
        let job = prototypes::ItemID::new("job-opening");
        let world = &mut ctx.g.world;
        assert_eq!(world.humans.employed(), 0);

        // An edit that touches neither Work nor a hire moves no counter.
        let (released, engaged) = (world.humans.work_released(), world.humans.work_engaged());
        world.edit_human(h[3], |human| human.trans.pos.x += 1.0);
        assert_eq!((world.humans.work_released(), world.humans.work_engaged()), (released, engaged));

        // Gaining Work engages, and releases nobody.
        for id in [h[0], h[1]] {
            let w = Work::new(w.workplace, WorkKind::Worker, 0.0);
            world.edit_human(id, |human| human.work = Some(w));
        }
        assert_eq!(world.humans.employed(), 2);
        assert_eq!(world.humans.work_released(), released);
        assert_ne!(world.humans.work_engaged(), engaged);

        // A pending hire engages without employing.
        let engaged = world.humans.work_engaged();
        let trade = Trade {
            buyer: TradeTarget(SoulID::Human(h[2])),
            seller: TradeTarget(SoulID::Human(h[3])),
            qty: 1,
            kind: job,
            money_delta: Money::ZERO,
        };
        world.edit_human(h[2], |human| human.bought.0.entry(job).or_default().push(trade));
        assert_eq!(world.humans.employed(), 2);
        assert_ne!(world.humans.work_engaged(), engaged);

        // Losing Work releases.
        world.edit_human(h[1], |human| human.work = None);
        assert_eq!(world.humans.employed(), 1);
        assert_ne!(world.humans.work_released(), released);

        // Leaving the world releases and engages.
        let (released, engaged) = (world.humans.work_released(), world.humans.work_engaged());
        <HumanEnt as Entity>::remove(world, h[0]).unwrap();
        assert_eq!(world.humans.employed(), 0);
        assert_ne!(world.humans.work_released(), released);
        assert_ne!(world.humans.work_engaged(), engaged);

        // Storage edited behind the index is counted and never trusted.
        let (released, engaged) = (world.humans.work_released(), world.humans.work_engaged());
        world.humans[h[3]].work = Some(w);
        assert_ne!(world.humans.work_released(), released);
        assert_ne!(world.humans.work_engaged(), engaged);
        assert_eq!(world.humans.employed(), 1);
        world.reconcile_derived("test");
        assert_eq!(world.humans.activity.employed, 1);
        assert_eq!(world.humans.employed(), 1);
    }

    #[test]
    fn scale_s2b_employed_count_matches_a_scan_after_a_load() {
        let (mut ctx, h) = city();
        let w = work(&ctx);
        for id in &h[..3] {
            let w = Work::new(w.workplace, WorkKind::Worker, 0.0);
            ctx.g.world.edit_human(*id, |human| human.work = Some(w));
        }
        let saved = Bincode::encode(&ctx.g.world.humans).unwrap();
        let loaded: HumanStorage = Bincode::decode(&saved).unwrap();
        assert_eq!(loaded.employed(), 3);
    }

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

#[cfg(test)]
mod vehicle_activity_tests {
    use super::*;
    use crate::tests::TestCtx;
    use crate::transportation::{spawn_driving_vehicle, spawn_parked_vehicle, unpark};
    use common::saveload::Encoder;
    use geom::vec3;

    const KINDS: [VehicleWork; 3] = [
        VehicleWork::Collider,
        VehicleWork::Parking,
        VehicleWork::Moving,
    ];

    fn scanned(world: &World, kind: VehicleWork) -> Vec<VehicleID> {
        world
            .vehicles
            .iter()
            .filter(|(_, v)| match kind {
                VehicleWork::Collider => v.collider.is_some(),
                VehicleWork::Parking => matches!(
                    v.vehicle.state,
                    VehicleState::RoadToPark(..) | VehicleState::ReturningToDepot { .. }
                ),
                VehicleWork::Moving => !v.it.is_inert(),
            })
            .map(|(id, _)| id)
            .collect()
    }

    fn assert_sets_match_a_scan(world: &mut World, step: &str) {
        world.reconcile_derived("test");
        for kind in KINDS {
            let indexed: Vec<_> = world
                .vehicles
                .settled_active(kind)
                .expect("settled sets")
                .collect();
            assert_eq!(indexed, scanned(world, kind), "{step}: {kind:?}");
        }
    }

    fn fixture() -> (TestCtx, Vec<VehicleID>, Vec<VehicleID>) {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
        let driving = [100.0, 150.0, 200.0]
            .into_iter()
            .map(|x| {
                spawn_driving_vehicle(
                    &mut ctx.g,
                    VehicleKind::Car,
                    Transform::new_dir(vec3(x, 180.0, 0.0), Vec3::X),
                )
                .unwrap()
            })
            .collect();
        let parked = [300.0, 340.0]
            .into_iter()
            .map(|x| {
                spawn_parked_vehicle(&mut ctx.g, VehicleKind::Car, vec3(x, 180.0, 0.0)).unwrap()
            })
            .collect();
        (ctx, driving, parked)
    }

    #[test]
    fn s4_vehicle_sets_follow_every_tracked_mutation() {
        let (mut ctx, driving, parked) = fixture();
        let world = &mut ctx.g.world;
        assert_sets_match_a_scan(world, "spawned");
        assert_eq!(scanned(world, VehicleWork::Collider), driving);
        assert!(scanned(world, VehicleWork::Parking).is_empty());
        let rebuilds = world.vehicles.activity.rebuilds;

        let route = Itinerary::simple(vec![vec3(400.0, 180.0, 0.0)]);
        world.vehicles.get_mut(driving[0]).unwrap().it = route;
        assert_sets_match_a_scan(world, "get_mut route");
        assert_eq!(scanned(world, VehicleWork::Moving), [driving[0]]);

        world.vehicles[driving[1]].collider = None;
        assert_sets_match_a_scan(world, "index_mut collider");

        unpark(&mut ctx.g, parked[0]);
        let world = &mut ctx.g.world;
        assert_sets_match_a_scan(world, "unpark");
        assert!(scanned(world, VehicleWork::Collider).contains(&parked[0]));

        let removed = world.vehicles.remove(driving[2]).unwrap();
        assert_sets_match_a_scan(world, "remove");
        let reinserted = world.insert(removed);
        assert_sets_match_a_scan(world, "insert reuses the slot");
        assert_ne!(reinserted, driving[2]);

        world.vehicles.edit_active(VehicleWork::Moving, |_, v| {
            v.it = Itinerary::NONE;
        });
        assert_sets_match_a_scan(world, "edit_active ends the route");
        assert!(scanned(world, VehicleWork::Moving).is_empty());

        world.vehicles.edit_each(|id, v| {
            if id == parked[1] {
                let state = std::mem::replace(&mut v.vehicle.vehicle.state, VehicleState::Driving);
                let VehicleState::Parked(spot) = state else {
                    unreachable!()
                };
                v.vehicle.vehicle.state = VehicleState::ReturningToDepot {
                    spot,
                    stopped_ticks: 0,
                };
            }
        });
        assert_sets_match_a_scan(world, "edit_each starts a depot return");
        assert_eq!(scanned(world, VehicleWork::Parking), [parked[1]]);

        assert_eq!(
            world.vehicles.activity.rebuilds, rebuilds,
            "tracked mutations never rebuild the sets"
        );
    }

    #[test]
    fn s4_vehicle_sets_deduplicate_repeated_touches() {
        let (mut ctx, driving, _) = fixture();
        let world = &mut ctx.g.world;
        assert_sets_match_a_scan(world, "spawned");
        let rebuilds = world.vehicles.activity.rebuilds;

        world.vehicles.values_mut().for_each(|v| v.speed.0 = 1.0);
        assert!(world.vehicles.settled_active(VehicleWork::Collider).is_none());
        world.vehicles.values_mut().next().unwrap().collider = None;
        assert_sets_match_a_scan(world, "values_mut");
        assert_eq!(world.vehicles.activity.rebuilds, rebuilds + 1);

        world.vehicles[driving[0]].collider = None;
        for _ in 0..=MIN_TOUCH_LIMIT {
            world.vehicles.get_mut(driving[1]).unwrap().speed.0 = 2.0;
        }
        assert!(world.vehicles.settled_active(VehicleWork::Collider).is_none());
        assert_sets_match_a_scan(world, "repeated touches");
        assert_eq!(world.vehicles.activity.rebuilds, rebuilds + 1);
    }

    #[test]
    fn s4_vehicle_sets_still_bound_distinct_touches() {
        let mut activity = VehicleActivity::default();
        let mut ids = HopSlotMap::<VehicleID, ()>::with_key();
        for _ in 0..MIN_TOUCH_LIMIT {
            activity.touch(ids.insert(()), MIN_TOUCH_LIMIT);
        }
        assert!(!activity.dirty);
        activity.touch(ids.insert(()), MIN_TOUCH_LIMIT);
        assert!(activity.dirty);
    }

    #[test]
    fn s4_vehicle_sets_survive_a_save_and_load() {
        let (mut ctx, driving, _) = fixture();
        ctx.g.world.vehicles.get_mut(driving[0]).unwrap().it =
            Itinerary::simple(vec![vec3(400.0, 180.0, 0.0)]);
        let bytes = common::saveload::Bincode::encode(&ctx.g).unwrap();
        let mut loaded: Simulation = common::saveload::Bincode::decode(&bytes).unwrap();
        assert_sets_match_a_scan(&mut loaded.world, "loaded");
        assert_eq!(scanned(&loaded.world, VehicleWork::Moving), [driving[0]]);
    }
}
