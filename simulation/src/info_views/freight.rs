//! Bounded reads of the current freight authorities.

use std::collections::{BTreeMap, BTreeSet};

use prototypes::ItemID;

use super::{
    Completeness, PartialReason, ReadStatus, Resolution, UnavailableReason, ViewStamp, Work,
    WorkKind, WorkMeter,
};
use crate::economy::cargo::{
    owns_truck_assignment, CargoBook, FreightCallKey, FreightFragment, FreightTrace, ItemQuantity,
    LoadId, ShipmentId,
};
use crate::map::BuildingID;
use crate::map_dynamic::{BuildingInfos, ParkingManagement};
use crate::souls::desire::WorkKind as Job;
use crate::transportation::VehicleKind;
use crate::{AnyEntity, CompanyID, HumanID, Simulation, VehicleID, World};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ManifestState {
    Planned,
    Collecting,
    Loaded,
    EmptyReturn,
    #[default]
    Unknown,
    IndexBuilding,
}

pub struct ManifestPage {
    pub stamp: ViewStamp,
    pub status: ReadStatus,
    pub state: ManifestState,
    pub driver: Option<HumanID>,
    pub destination: Option<BuildingID>,
    pub items: Vec<ManifestItem>,
    /// Coverage of the source payload. `next` separately tracks page delivery.
    /// A complete breakdown can contain fragments whose item type is unknown.
    pub breakdown: Completeness,
    pub next: Option<ManifestCursor>,
    pub work: Work,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ManifestItem {
    pub item: Option<ItemID>,
    pub units: u32,
    pub fragment: Option<ShipmentId>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ManifestCursor {
    stamp: ViewStamp,
    owner: AnyEntity,
    offset: usize,
}

/// The trace token on the accepted substep that activated a rail leg.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RailActivation {
    pub call: FreightCallKey,
    pub inbound: bool,
}

#[derive(Clone, Copy, Default)]
pub(crate) enum ManifestItems<'a> {
    #[default]
    None,
    Quantities(&'a [ItemQuantity]),
    Fragments(&'a [FreightFragment]),
}

impl ManifestItems<'_> {
    fn len(self) -> usize {
        match self {
            Self::None => 0,
            Self::Quantities(items) => items.len(),
            Self::Fragments(items) => items.len(),
        }
    }

    fn item(self, offset: usize) -> ManifestItem {
        match self {
            Self::None => unreachable!("an empty manifest has no rows"),
            Self::Quantities(items) => ManifestItem {
                item: Some(items[offset].item),
                units: items[offset].units,
                fragment: None,
            },
            Self::Fragments(items) => ManifestItem {
                item: items[offset].item,
                units: items[offset].units,
                fragment: Some(items[offset].id),
            },
        }
    }
}

#[derive(Default)]
pub(crate) struct ManifestData<'a> {
    pub state: ManifestState,
    pub driver: Option<HumanID>,
    pub destination: Option<BuildingID>,
    pub items: ManifestItems<'a>,
}

#[derive(Default)]
pub(crate) struct LoadIndex {
    pub after: Option<LoadId>,
    pub ready: bool,
    pub seed_driver_next: bool,
    by_truck: BTreeMap<VehicleID, BTreeSet<LoadId>>,
}

impl LoadIndex {
    pub fn insert(&mut self, truck: VehicleID, load: LoadId) -> bool {
        self.by_truck.entry(truck).or_default().insert(load)
    }

    pub fn remove(&mut self, truck: VehicleID, load: LoadId) {
        if let Some(loads) = self.by_truck.get_mut(&truck) {
            loads.remove(&load);
            if loads.is_empty() {
                self.by_truck.remove(&truck);
            }
        }
    }

    pub fn get(&self, truck: VehicleID) -> Option<LoadId> {
        let loads = self.by_truck.get(&truck)?;
        (loads.len() == 1).then(|| *loads.first().unwrap())
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Assignment {
    pub company: CompanyID,
    pub depot: BuildingID,
    pub driver: HumanID,
}

#[derive(Default)]
pub(crate) struct DriverIndex {
    epoch: u64,
    after: Option<CompanyID>,
    company: Option<CompanySeed>,
    ready: bool,
    by_truck: BTreeMap<VehicleID, (u64, Assignment)>,
    by_driver: BTreeMap<HumanID, VehicleID>,
}

struct CompanySeed {
    id: CompanyID,
    offset: usize,
    previous: Option<HumanID>,
}

impl DriverIndex {
    fn sync(&mut self, epoch: u64) {
        if self.epoch != epoch {
            self.epoch = epoch;
            self.after = None;
            self.company = None;
            self.ready = false;
        }
    }

    pub fn assign(&mut self, epoch: u64, truck: VehicleID, assignment: Assignment) -> bool {
        self.sync(epoch);
        if self.get(epoch, truck) == Some(assignment) {
            return false;
        }
        self.forget_driver(assignment.driver);
        self.forget_truck(truck);
        self.by_driver.insert(assignment.driver, truck);
        self.by_truck.insert(truck, (epoch, assignment));
        true
    }

    pub fn forget_driver(&mut self, driver: HumanID) {
        if let Some(truck) = self.by_driver.remove(&driver) {
            self.by_truck.remove(&truck);
        }
    }

    pub fn forget_truck(&mut self, truck: VehicleID) {
        if let Some((_, assignment)) = self.by_truck.remove(&truck) {
            self.by_driver.remove(&assignment.driver);
        }
    }

    pub fn get(&self, epoch: u64, truck: VehicleID) -> Option<Assignment> {
        let &(record_epoch, assignment) = self.by_truck.get(&truck)?;
        (record_epoch == epoch).then_some(assignment)
    }

    pub fn ready(&self, epoch: u64) -> bool {
        self.epoch == epoch && self.ready
    }

    pub fn seed_one(&mut self, epoch: u64, world: &World, infos: &BuildingInfos) -> bool {
        self.sync(epoch);
        if self.ready {
            return false;
        }
        let Some(mut seed) = self.company.take() else {
            if let Some(id) = infos.next_freight_company(self.after) {
                self.after = Some(id);
                self.company = Some(CompanySeed {
                    id,
                    offset: 0,
                    previous: None,
                });
                return false;
            }
            self.ready = true;
            return true;
        };
        let Some(company) = world.companies.get(seed.id) else {
            return false;
        };
        let workers = &company.workers.0;
        if seed.offset > 0 && workers.get(seed.offset - 1).copied() != seed.previous {
            seed.offset = 0;
        }
        let Some(&driver) = workers.get(seed.offset) else {
            return false;
        };
        let id = seed.id;
        seed.offset += 1;
        seed.previous = Some(driver);
        self.company = Some(seed);
        let depot = company.comp.building;
        let Some(work) = world
            .humans
            .get(driver)
            .and_then(|human| human.work.as_ref())
        else {
            return false;
        };
        let Job::Driver { truck, .. } = work.kind else {
            return false;
        };
        work.workplace == depot
            && work.employer.is_none_or(|employer| employer == id)
            && owns_truck_assignment(company, driver, truck)
            && world
                .vehicles
                .get(truck)
                .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Truck))
            && self.assign(
                epoch,
                truck,
                Assignment {
                    company: id,
                    depot,
                    driver,
                },
            )
    }
}

impl Simulation {
    /// Read one live truck or train. Item cursors are bound to the owner and
    /// simulation boundary, and can continue while unrelated views publish.
    pub fn manifest_at(
        &self,
        owner: AnyEntity,
        cursor: Option<ManifestCursor>,
        meter: &mut WorkMeter,
    ) -> ManifestPage {
        let stamp = self.info_view_stamp();
        let before = meter.work();
        let mut page = ManifestPage {
            stamp,
            status: ReadStatus::Loading,
            state: ManifestState::Unknown,
            driver: None,
            destination: None,
            items: Vec::new(),
            breakdown: Completeness::Partial,
            next: None,
            work: Work::default(),
        };
        if !self.info_observation_enabled() {
            page.status = ReadStatus::Unavailable(UnavailableReason::Disabled);
            return page;
        }
        if cursor.is_some_and(|cursor| {
            cursor.owner != owner
                || cursor.stamp.world() != stamp.world()
                || cursor.stamp.boundary() != stamp.boundary()
                || cursor.stamp.topology_revision != stamp.topology_revision
        }) {
            page.status = ReadStatus::Unavailable(UnavailableReason::InvalidKey);
            return page;
        }
        let mut offset = cursor.map_or(0, |cursor| cursor.offset);
        let work_limit = ReadStatus::Partial {
            reason: PartialReason::WorkLimit,
            scope: Resolution::Items,
        };
        if !meter.spend(WorkKind::Membership, 1) {
            page.status = work_limit;
            page.next = Some(ManifestCursor {
                stamp,
                owner,
                offset,
            });
            return page;
        }
        let cargo = self.read::<CargoBook>();
        let trace = self.read::<FreightTrace>();
        let map = self.map();
        let infos = self.read::<BuildingInfos>();
        let parking = self.read::<ParkingManagement>();
        let world = self.world();
        let manifest = match owner {
            AnyEntity::VehicleID(truck)
                if world
                    .vehicles
                    .get(truck)
                    .is_some_and(|v| matches!(v.vehicle.kind, VehicleKind::Truck)) =>
            {
                Some(cargo.live_truck_manifest(
                    &trace,
                    world,
                    &map,
                    &infos,
                    &parking,
                    truck,
                    stamp.world_epoch,
                ))
            }
            AnyEntity::TrainID(train) if world.trains.contains_key(train) => {
                Some(trace.live_rail_manifest(world, &map, &infos, train))
            }
            _ => None,
        };
        if let Some(manifest) = manifest {
            page.state = manifest.state;
            page.driver = manifest.driver;
            page.destination = manifest.destination;
            let end = manifest.items.len();
            if manifest.state != ManifestState::IndexBuilding {
                page.status = ReadStatus::Ready;
                if !matches!(manifest.state, ManifestState::Unknown) {
                    page.breakdown = Completeness::Complete;
                }
            }
            while offset < end && meter.spend(WorkKind::Payload, 1) {
                page.items.push(manifest.items.item(offset));
                offset += 1;
            }
            if offset < end {
                page.status = work_limit;
                page.next = Some(ManifestCursor {
                    stamp,
                    owner,
                    offset,
                });
            }
        } else {
            page.status = ReadStatus::Unavailable(UnavailableReason::InvalidKey);
        }
        page.work = meter.work().since(before);
        page
    }
}
