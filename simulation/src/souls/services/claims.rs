use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, RwLock};

use geom::{Intersect, Segment, Shape, Vec3, AABB, OBB};
use prototypes::ServiceKind;
use serde::{Deserialize, Serialize};

use crate::map::{BuildingID, ParkingSpotID, RoadID};
use crate::map_dynamic::ParkingManagement;
use crate::transportation::{junction_admission::EntryOwner, Location};
use crate::{HumanID, Simulation, VehicleID, World};

use super::kernel::{valid_claim_bounds, ClaimGrid, QueryWork, SweepClaim, SWEEP_RADIUS};

/// Shared with the legacy fire API while downstream callers migrate.
pub(crate) type ClaimRegistry = Arc<RwLock<ServiceClaims>>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct TripId {
    pub site: BuildingID,
    pub serial: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ClaimKey {
    Vehicle(VehicleID),
    Person(HumanID),
    Curb(ParkingSpotID),
    Stop(BuildingID),
    Bed(BuildingID, u16),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum PersonRole {
    Crew { seat: u8 },
    Patient,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ClaimOwner {
    pub fleet: ServiceKind,
    pub site: BuildingID,
    pub bay: u8,
    pub trip: Option<TripId>,
    pub role: Option<PersonRole>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub(crate) enum ServiceCurbOwner {
    Station(BuildingID),
    Scene(BuildingID),
    Bay { site: BuildingID, bay: u8 },
    Stop { site: BuildingID, stop: BuildingID },
}

#[derive(Debug)]
pub enum GeoClaim {
    Sweep {
        vehicle: VehicleID,
        claim: SweepClaim,
    },
    Frontage {
        owner: ClaimOwner,
        shape: OBB,
        /// The walking corridor of a service frontage is the shared
        /// pedestrian approach of the common door: bays of the same clinic
        /// may overlap it, but never their vehicle envelopes or curbs.
        shared: bool,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClaimConflict {
    Key(ClaimKey),
    Sweep,
    Frontage,
    Trip,
    Occupancy,
    WorkLimit,
}

impl ClaimConflict {
    pub(super) fn reason(self) -> &'static str {
        match self {
            Self::Key(_) => "duplicate or invalid service claim",
            Self::Sweep => "overlapping or invalid service sweeps",
            Self::Frontage => "overlapping service frontages",
            Self::Trip => "service claim does not name its owning trip and bay",
            Self::WorkLimit => "service claim query exceeded its allowance",
            Self::Occupancy => "service vehicle occupancy does not match the trip",
        }
    }
}

#[derive(Debug)]
pub struct ClaimTicket {
    keys: Vec<(ClaimKey, ClaimOwner)>,
    sweeps: Vec<(VehicleID, ClaimOwner)>,
    frontages: Vec<ClaimOwner>,
}

impl ClaimTicket {
    pub(super) fn remove_key(&mut self, key: ClaimKey) {
        self.keys.retain(|(claimed, _)| *claimed != key);
    }

    pub(super) fn keys(keys: Vec<(ClaimKey, ClaimOwner)>) -> Self {
        Self {
            keys,
            sweeps: Vec::new(),
            frontages: Vec::new(),
        }
    }

    pub(super) fn frontage(owner: ClaimOwner, keys: Vec<(ClaimKey, ClaimOwner)>) -> Self {
        Self {
            frontages: vec![owner],
            ..Self::keys(keys)
        }
    }
}

struct FrontageClaim {
    bounds: AABB,
    /// Reserved footprints with whether the footprint is the shared
    /// pedestrian approach of the common frontage door.
    shapes: Vec<(OBB, bool)>,
}

struct OwnedSweep {
    owner: ClaimOwner,
    claim: SweepClaim,
}

#[derive(Default)]
pub struct ServiceClaims {
    keys: BTreeMap<ClaimKey, ClaimOwner>,
    people: usize,
    sweeps: BTreeMap<VehicleID, OwnedSweep>,
    sweep_index: ClaimGrid<VehicleID>,
    frontages: BTreeMap<ClaimOwner, FrontageClaim>,
    frontage_index: ClaimGrid<ClaimOwner>,
    sample_sweeps: bool,
    sampled_cells: AtomicU64,
    sampled_claims: AtomicU64,
}

impl ServiceClaims {
    pub fn owner(&self, key: ClaimKey) -> Option<&ClaimOwner> {
        self.keys.get(&key)
    }

    pub(crate) fn deployed(&self, id: HumanID) -> bool {
        self.owner(ClaimKey::Person(id)).is_some()
    }

    pub(crate) fn has_deployed(&self) -> bool {
        self.people != 0
    }

    pub(crate) fn owns_vehicle(&self, id: VehicleID) -> bool {
        self.owner(ClaimKey::Vehicle(id)).is_some()
    }

    pub fn try_claim_all(
        &mut self,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
    ) -> Result<ClaimTicket, ClaimConflict> {
        self.acquire(keys, geo, None, &mut QueryWork::default(), false)
    }

    /// The fleet retains ownership of its commissioned vehicle between trips.
    /// Replace the idle claim atomically with the trip's ownership.
    pub(super) fn assign(
        &mut self,
        vehicle: VehicleID,
        idle: ClaimOwner,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
    ) -> Result<ClaimTicket, ClaimConflict> {
        self.assign_metered(vehicle, idle, keys, geo, &mut QueryWork::default())
    }

    pub(super) fn assign_metered(
        &mut self,
        vehicle: VehicleID,
        idle: ClaimOwner,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
        work: &mut QueryWork,
    ) -> Result<ClaimTicket, ClaimConflict> {
        if self.owner(ClaimKey::Vehicle(vehicle)) != Some(&idle) {
            return Err(ClaimConflict::Key(ClaimKey::Vehicle(vehicle)));
        }
        self.acquire(keys, geo, Some(vehicle), work, false)
    }

    fn acquire(
        &mut self,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
        assigning: Option<VehicleID>,
        work: &mut QueryWork,
        restoring: bool,
    ) -> Result<ClaimTicket, ClaimConflict> {
        let staged = self.stage(keys, geo, assigning, work, restoring, &BTreeSet::new())?;
        let ticket = ClaimTicket {
            keys: keys.to_vec(),
            sweeps: staged
                .sweeps
                .iter()
                .map(|(&vehicle, sweep)| (vehicle, sweep.owner))
                .collect(),
            frontages: staged.frontages.keys().copied().collect(),
        };
        self.people += staged.people;
        self.keys.extend(staged.keys);
        for (vehicle, sweep) in staged.sweeps {
            self.insert_sweep(vehicle, sweep);
        }
        for (owner, frontage) in staged.frontages {
            self.insert_frontage(owner, frontage);
        }
        Ok(ticket)
    }

    pub(super) fn check(
        &self,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
    ) -> Result<(), ClaimConflict> {
        self.check_replacing_frontages(keys, geo, &BTreeSet::new())
    }

    pub(super) fn check_replacing_frontages(
        &self,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
        released: &BTreeSet<ClaimOwner>,
    ) -> Result<(), ClaimConflict> {
        self.stage(keys, geo, None, &mut QueryWork::default(), false, released)
            .map(|_| ())
    }

    fn stage(
        &self,
        keys: &[(ClaimKey, ClaimOwner)],
        geo: &[GeoClaim],
        assigning: Option<VehicleID>,
        work: &mut QueryWork,
        restoring: bool,
        released: &BTreeSet<ClaimOwner>,
    ) -> Result<Self, ClaimConflict> {
        let mut staged = Self::default();
        for &(key, owner) in keys {
            if self.owner(key).is_some_and(|owner| {
                !matches!(key, ClaimKey::Vehicle(id) if assigning == Some(id))
                    && !(matches!(key, ClaimKey::Curb(_)) && released.contains(owner))
            }) || staged.keys.insert(key, owner).is_some()
            {
                return Err(ClaimConflict::Key(key));
            }
            if matches!(key, ClaimKey::Person(_)) {
                staged.people += 1;
            }
        }

        let mut frontages = BTreeMap::<_, Vec<(OBB, bool)>>::new();
        for entry in geo {
            match entry {
                GeoClaim::Frontage {
                    owner,
                    shape,
                    shared,
                } => {
                    frontages.entry(*owner).or_default().push((*shape, *shared));
                }
                GeoClaim::Sweep { vehicle, claim } => {
                    let owner = staged
                        .owner(ClaimKey::Vehicle(*vehicle))
                        .or_else(|| self.owner(ClaimKey::Vehicle(*vehicle)))
                        .filter(|owner| owner.trip.is_some())
                        .ok_or(ClaimConflict::Trip)?;
                    if !valid_claim_bounds(claim.bounds)
                        || claim
                            .path
                            .iter()
                            .chain(claim.pocket.iter())
                            .any(|p| !p.is_finite())
                        || self.sweeps.contains_key(vehicle)
                        || staged.sweeps.contains_key(vehicle)
                        || self.sweep_conflicts(*vehicle, claim, work, restoring)
                        || staged.sweep_conflicts(*vehicle, claim, work, restoring)
                    {
                        return Err(ClaimConflict::Sweep);
                    }
                    if work.exhausted {
                        return Err(ClaimConflict::WorkLimit);
                    }
                    staged.insert_sweep(
                        *vehicle,
                        OwnedSweep {
                            owner: *owner,
                            claim: *claim,
                        },
                    );
                }
            }
        }
        for (owner, shapes) in frontages {
            if (self.frontages.contains_key(&owner) && !released.contains(&owner))
                || shapes.iter().any(|(shape, shared)| {
                    !valid_claim_bounds(shape.bbox())
                        || shape.corners.iter().any(|corner| !corner.is_finite())
                        || self.frontage_conflicts(owner, shape, *shared, work, released)
                        || staged.frontage_conflicts(owner, shape, *shared, work, &BTreeSet::new())
                })
            {
                return Err(ClaimConflict::Frontage);
            }
            let bounds = shapes
                .iter()
                .map(|(shape, _)| Shape::bbox(shape))
                .reduce(|a, b| a.union(b))
                .unwrap();
            if work.exhausted {
                return Err(ClaimConflict::WorkLimit);
            }
            if !valid_claim_bounds(bounds) {
                return Err(ClaimConflict::Frontage);
            }
            staged.insert_frontage(owner, FrontageClaim { bounds, shapes });
        }
        Ok(staged)
    }

    pub fn release_all(&mut self, ticket: ClaimTicket) {
        for (vehicle, owner) in ticket.sweeps {
            self.release_sweep(vehicle, owner);
        }
        for owner in ticket.frontages {
            if let Some(frontage) = self.frontages.remove(&owner) {
                self.frontage_index.remove(owner, frontage.bounds);
            }
        }
        for (key, owner) in ticket.keys {
            if self.owner(key) == Some(&owner) {
                self.keys.remove(&key);
                if matches!(key, ClaimKey::Person(_)) {
                    self.people -= 1;
                }
            }
        }
    }

    pub(super) fn finish_vehicle(
        &mut self,
        vehicle: VehicleID,
        trip: ClaimOwner,
        idle: ClaimOwner,
    ) {
        self.release_sweep(vehicle, trip);
        if self.owner(ClaimKey::Vehicle(vehicle)) == Some(&trip) {
            self.keys.insert(ClaimKey::Vehicle(vehicle), idle);
        }
    }

    fn insert_frontage(&mut self, owner: ClaimOwner, frontage: FrontageClaim) {
        self.frontage_index.insert(owner, frontage.bounds);
        self.frontages.insert(owner, frontage);
    }

    fn frontage_conflicts(
        &self,
        owner: ClaimOwner,
        shape: &OBB,
        shared: bool,
        work: &mut QueryWork,
        released: &BTreeSet<ClaimOwner>,
    ) -> bool {
        self.frontage_index.any(
            shape.bbox(),
            |other| &self.frontages[&other],
            |frontage| frontage.bounds,
            work,
            |other, existing| {
                !released.contains(&other)
                    && existing.shapes.iter().any(|(footprint, footprint_shared)| {
                        footprint.intersects(shape)
                            // Bays of one clinic share the pedestrian
                            // approach of their common door; every other
                            // frontage overlap stays a conflict.
                            && !(shared
                                && *footprint_shared
                                && other.fleet == owner.fleet
                                && other.site == owner.site)
                    })
            },
        )
    }

    fn insert_sweep(&mut self, vehicle: VehicleID, sweep: OwnedSweep) {
        self.sweep_index.insert(vehicle, sweep.claim.bounds);
        self.sweeps.insert(vehicle, sweep);
    }

    pub(super) fn release_sweep(&mut self, vehicle: VehicleID, owner: ClaimOwner) {
        if self
            .sweeps
            .get(&vehicle)
            .is_some_and(|sweep| sweep.owner == owner)
        {
            let sweep = self.sweeps.remove(&vehicle).unwrap();
            self.sweep_index.remove(vehicle, sweep.claim.bounds);
        }
    }

    pub(super) fn activate_sweep(&mut self, vehicle: VehicleID, claim: SweepClaim) -> bool {
        self.try_claim_all(&[], &[GeoClaim::Sweep { vehicle, claim }])
            .is_ok()
    }

    fn sweep_conflicts(
        &self,
        vehicle: VehicleID,
        candidate: &SweepClaim,
        work: &mut QueryWork,
        restoring: bool,
    ) -> bool {
        self.sweep_index.any(
            candidate.bounds,
            |id| &self.sweeps[&id],
            |sweep| sweep.claim.bounds,
            work,
            |id, sweep| {
                let active = &sweep.claim;
                id != vehicle
                    && candidate.bounds.intersects(&active.bounds)
                    && candidate
                        .path
                        .windows(2)
                        .any(|p| active.blocks(p[0], p[1], SWEEP_RADIUS))
                    && (!restoring
                        || active
                            .path
                            .windows(2)
                            .any(|p| candidate.blocks(p[0], p[1], SWEEP_RADIUS)))
            },
        )
    }

    pub(crate) fn has_sweeps(&self) -> bool {
        !self.sweeps.is_empty()
    }

    pub(crate) fn sweep_allows(
        &self,
        owner: EntryOwner,
        from: Vec3,
        to: Vec3,
        radius: f32,
    ) -> bool {
        let mut work = QueryWork::default();
        let allowed = self.sweep_allows_counted(owner, from, to, radius, &mut work);
        if self.sample_sweeps {
            self.sampled_cells
                .fetch_add(work.cells as u64, Ordering::Relaxed);
            self.sampled_claims
                .fetch_add(work.tested as u64, Ordering::Relaxed);
        }
        allowed
    }

    pub(super) fn sweep_allows_counted(
        &self,
        owner: EntryOwner,
        from: Vec3,
        to: Vec3,
        radius: f32,
        work: &mut QueryWork,
    ) -> bool {
        let bounds = Segment::new(from.xy(), to.xy()).bbox().expand(radius);
        !self.sweep_index.any(
            bounds,
            |id| &self.sweeps[&id],
            |sweep| sweep.claim.bounds,
            work,
            |vehicle, sweep| {
                owner != EntryOwner::Vehicle(vehicle)
                    && sweep.claim.blocks(from, to, radius)
            },
        )
    }

    pub(super) fn enable_sweep_work_samples(&mut self, enabled: bool) {
        self.sample_sweeps = enabled;
    }

    pub(super) fn take_sweep_work_counts(&self) -> (u64, u64) {
        (
            self.sampled_cells.swap(0, Ordering::Relaxed),
            self.sampled_claims.swap(0, Ordering::Relaxed),
        )
    }

    #[cfg(test)]
    pub(super) fn sweeps(&self) -> impl Iterator<Item = (VehicleID, &SweepClaim)> {
        self.sweeps.iter().map(|(&id, sweep)| (id, &sweep.claim))
    }

    /// The live sweep claims, for checks that see every swept corridor (tram grants).
    pub(crate) fn sweep_claims(&self) -> impl Iterator<Item = &SweepClaim> {
        self.sweeps.values().map(|owned| &owned.claim)
    }
}

/// Read-only fleet records are collected here before changing any live index.
#[derive(Default)]
pub(super) struct ClaimSet {
    keys: BTreeMap<ClaimKey, ClaimOwner>,
    trips: BTreeMap<(ServiceKind, TripId), TripClaim>,
    geo: Vec<GeoClaim>,
    frontage_sites: BTreeSet<(RoadID, BuildingID, u8)>,
    frontage_owners: BTreeSet<ClaimOwner>,
    frontages: Vec<((RoadID, BuildingID, u8), [OBB; 2])>,
    active_frontages: BTreeSet<(RoadID, BuildingID, u8)>,
    parking: BTreeMap<ParkingSpotID, ServiceCurbOwner>,
}

pub(super) struct TripClaim {
    pub owner: ClaimOwner,
    pub vehicle: VehicleID,
    pub boarded: bool,
    pub patient_transport: Option<PatientTransport>,
    pub crew_seats: u8,
}

pub(super) enum PatientTransport {
    AwaitingPickup,
    Aboard,
}

impl ClaimSet {
    pub fn insert(&mut self, key: ClaimKey, owner: ClaimOwner) -> Result<(), ClaimConflict> {
        match self.keys.entry(key) {
            std::collections::btree_map::Entry::Vacant(entry) => {
                entry.insert(owner);
                Ok(())
            }
            std::collections::btree_map::Entry::Occupied(_) => Err(ClaimConflict::Key(key)),
        }
    }

    pub fn trip(&mut self, trip: TripClaim) -> Result<(), ClaimConflict> {
        let id = (
            trip.owner.fleet,
            trip.owner.trip.ok_or(ClaimConflict::Trip)?,
        );
        if self.trips.contains_key(&id) {
            return Err(ClaimConflict::Trip);
        }
        self.trips.insert(id, trip);
        Ok(())
    }

    pub fn curb(
        &mut self,
        spot: ParkingSpotID,
        owner: ClaimOwner,
        wire_owner: ServiceCurbOwner,
    ) -> Result<(), ClaimConflict> {
        self.insert(ClaimKey::Curb(spot), owner)?;
        self.parking.insert(spot, wire_owner);
        Ok(())
    }

    pub fn frontage(
        &mut self,
        road: RoadID,
        site: BuildingID,
        owner: ClaimOwner,
        shapes: [OBB; 2],
        active: bool,
    ) -> Result<(), ClaimConflict> {
        let key = (road, site, owner.bay);
        if self.frontage_sites.contains(&key) || !self.frontage_owners.insert(owner) {
            return Err(ClaimConflict::Frontage);
        }
        self.frontage_sites.insert(key);
        // The second footprint is the walking corridor: the shared
        // pedestrian approach of the common frontage door.
        self.geo.extend(
            shapes
                .into_iter()
                .enumerate()
                .map(|(index, shape)| GeoClaim::Frontage {
                    owner,
                    shape,
                    shared: index == 1,
                }),
        );
        self.frontages.push((key, shapes));
        if active {
            self.active_frontages.insert(key);
        }
        Ok(())
    }

    pub fn sweep(&mut self, vehicle: VehicleID, claim: SweepClaim) {
        self.geo.push(GeoClaim::Sweep { vehicle, claim });
    }

    fn validate(&self, world: &World) -> Result<(), ClaimConflict> {
        let mut seats = BTreeSet::new();
        let mut patients = BTreeSet::new();
        for trip in self.trips.values() {
            if self.keys.get(&ClaimKey::Vehicle(trip.vehicle)) != Some(&trip.owner)
                || !world.vehicles.contains_key(trip.vehicle)
            {
                return Err(ClaimConflict::Trip);
            }
        }
        for owner in &self.frontage_owners {
            if owner.role.is_some()
                || owner.trip.is_some_and(|id| {
                    self.trips
                        .get(&(owner.fleet, id))
                        .is_none_or(|trip| trip.owner != *owner)
                })
            {
                return Err(ClaimConflict::Trip);
            }
        }
        for (&key, owner) in &self.keys {
            let Some(id) = owner.trip else {
                if owner.role.is_none()
                    && match key {
                        ClaimKey::Vehicle(id) => world.vehicles.contains_key(id),
                        ClaimKey::Curb(_) => true,
                        ClaimKey::Bed(clinic, _) => owner.fleet == ServiceKind::Health
                            && owner.site == clinic && owner.bay == 0,
                        _ => false,
                    }
                {
                    continue;
                }
                return Err(ClaimConflict::Trip);
            };
            let trip = self
                .trips
                .get(&(owner.fleet, id))
                .ok_or(ClaimConflict::Trip)?;
            if (owner.site, owner.bay) != (trip.owner.site, trip.owner.bay) {
                return Err(ClaimConflict::Trip);
            }
            match key {
                ClaimKey::Vehicle(id) if id != trip.vehicle => return Err(ClaimConflict::Trip),
                ClaimKey::Person(id) => {
                    let boarded = match owner.role {
                        Some(PersonRole::Crew { seat })
                            if seat < trip.crew_seats
                                && seats.insert((owner.fleet, trip.owner.trip, seat)) =>
                        {
                            trip.boarded
                        }
                        Some(PersonRole::Patient)
                            if owner.fleet == ServiceKind::Health
                                && patients.insert(trip.owner.trip) =>
                        {
                            match trip.patient_transport {
                                Some(PatientTransport::AwaitingPickup) => false,
                                Some(PatientTransport::Aboard) => true,
                                None => return Err(ClaimConflict::Occupancy),
                            }
                        }
                        _ => return Err(ClaimConflict::Occupancy),
                    };
                    let location = if boarded {
                        Location::Vehicle(trip.vehicle)
                    } else {
                        Location::Outside
                    };
                    if world
                        .humans
                        .get(id)
                        .is_none_or(|human| human.location != location)
                    {
                        return Err(ClaimConflict::Occupancy);
                    }
                }
                _ if owner.role.is_some() => return Err(ClaimConflict::Trip),
                _ => {}
            }
        }
        if self
            .keys
            .keys()
            .any(|key| matches!(key, ClaimKey::Vehicle(_)))
        {
            for (id, human) in world.humans.iter() {
                let Location::Vehicle(vehicle) = human.location else {
                    continue;
                };
                let Some(owner) = self.keys.get(&ClaimKey::Vehicle(vehicle)) else {
                    continue;
                };
                if owner.trip.is_none()
                    || self.keys.get(&ClaimKey::Person(id)).is_none_or(|person| {
                        (person.fleet, person.trip) != (owner.fleet, owner.trip)
                    })
                {
                    return Err(ClaimConflict::Occupancy);
                }
            }
        }
        Ok(())
    }

    pub fn restore(self, sim: &Simulation) -> Result<(), &'static str> {
        self.validate(sim.world()).map_err(ClaimConflict::reason)?;
        let mut scratch = ServiceClaims::default();
        let keys: Vec<_> = self.keys.into_iter().collect();
        scratch
            .acquire(&keys, &self.geo, None, &mut QueryWork::default(), true)
            .map_err(ClaimConflict::reason)?;
        // This is the last fallible step. The parking table validates the entire
        // union before modifying the legacy reservation representation.
        sim.write::<ParkingManagement>()
            .restore_service_curb(self.parking, sim.world())?;
        let mut map = sim.map_mut();
        let previous: Vec<_> = map.service_frontage_keys().collect();
        for key in previous {
            map.release_service_frontage(key);
        }
        for (key, shapes) in self.frontages {
            map.guard_service_frontage(key, shapes);
        }
        map.active_service_frontages = self.active_frontages;
        *sim.read::<ClaimRegistry>().write().unwrap() = scratch;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Transform, Vec2};

    use crate::map::building_parking::BuildingParking;
    use crate::souls::service_dispatch::service_station;
    use crate::tests::p9_fire::{fire_station_on_parking_loop, staffed_fire_at_alarm};
    use crate::transportation::{spawn_fire_truck, DrivewayTraffic, TransportGrid};

    fn owner(fleet: ServiceKind, site: BuildingID, bay: u8) -> ClaimOwner {
        ClaimOwner {
            fleet,
            site,
            bay,
            trip: Some(TripId {
                site,
                serial: u64::from(bay) + 1,
            }),
            role: None,
        }
    }

    fn add_trip(set: &mut ClaimSet, owner: ClaimOwner, vehicle: VehicleID, boarded: bool) {
        set.insert(ClaimKey::Vehicle(vehicle), owner).unwrap();
        set.trip(TripClaim {
            owner,
            vehicle,
            boarded,
            patient_transport: None,
            crew_seats: 2,
        })
        .unwrap();
    }

    #[test]
    fn p9b_claims_duplicate_vehicle_and_cross_role_person_are_rejected() {
        let (mut test, station, _, _) = staffed_fire_at_alarm();
        test.tick_fast();
        let fire = test.g.read::<super::super::fire::FireFleet>();
        let mut claims = ClaimSet::default();
        fire.collect_claims(&test.g, &mut claims).unwrap();
        let truck = service_station(&test.g, station).unwrap().truck;
        let health = owner(ServiceKind::Health, station, 1);
        assert_eq!(
            claims.insert(ClaimKey::Vehicle(truck), health),
            Err(ClaimConflict::Key(ClaimKey::Vehicle(truck)))
        );
        let (&person, &crew) = claims
            .keys
            .iter()
            .find(|(key, _)| matches!(key, ClaimKey::Person(_)))
            .unwrap();
        let patient = ClaimOwner {
            role: Some(PersonRole::Patient),
            ..health
        };
        assert_eq!(
            claims.insert(person, patient),
            Err(ClaimConflict::Key(person))
        );
        assert_eq!(claims.keys[&person], crew);
    }

    #[test]
    fn p9b_claims_boarded_person_must_be_in_the_vehicle_for_their_trip() {
        let (mut test, station, _, crew) = staffed_fire_at_alarm();
        let first = service_station(&test.g, station).unwrap().truck;
        let second = spawn_fire_truck(&mut test.g, Transform::new(vec3(350.0, 110.0, 0.0)));
        let fire = owner(ServiceKind::Fire, station, 0);
        let health = owner(ServiceKind::Health, station, 1);
        let mut set = ClaimSet::default();
        add_trip(&mut set, fire, first, true);
        add_trip(&mut set, health, second, true);
        let human = crew[0];
        let key = ClaimKey::Person(human);
        test.g
            .world
            .edit_human(human, |person| person.location = Location::Vehicle(first));
        assert_eq!(set.validate(test.g.world()), Err(ClaimConflict::Occupancy));
        set.insert(
            key,
            ClaimOwner {
                role: Some(PersonRole::Patient),
                ..health
            },
        )
        .unwrap();
        assert_eq!(set.validate(test.g.world()), Err(ClaimConflict::Occupancy));
        test.g
            .world
            .edit_human(human, |person| person.location = Location::Vehicle(second));
        assert_eq!(set.validate(test.g.world()), Err(ClaimConflict::Occupancy));
        let trip = set
            .trips
            .get_mut(&(health.fleet, health.trip.unwrap()))
            .unwrap();
        trip.patient_transport = Some(PatientTransport::AwaitingPickup);
        assert_eq!(set.validate(test.g.world()), Err(ClaimConflict::Occupancy));
        set.trips
            .get_mut(&(health.fleet, health.trip.unwrap()))
            .unwrap()
            .patient_transport = Some(PatientTransport::Aboard);
        assert_eq!(set.validate(test.g.world()), Ok(()));
        set.keys.get_mut(&key).unwrap().bay = 0;
        assert_eq!(set.validate(test.g.world()), Err(ClaimConflict::Trip));
    }

    #[test]
    fn p9b_fix_restore_two_bays_on_one_frontage_and_release_either() {
        let (test, site) = fire_station_on_parking_loop();
        let road = test.g.map().get(site).unwrap().connected_road.unwrap();
        let mut first = owner(ServiceKind::Garbage, site, 0);
        first.trip = None;
        let second = ClaimOwner { bay: 1, ..first };
        let a = OBB::new(vec2(180.0, 130.0), Vec2::X, 2.0, 2.0);
        let b = OBB::new(vec2(210.0, 130.0), Vec2::X, 2.0, 2.0);
        let mut set = ClaimSet::default();
        set.frontage(road, site, first, [a; 2], true).unwrap();
        assert_eq!(
            set.frontage(
                road,
                site,
                ClaimOwner {
                    fleet: ServiceKind::Health,
                    ..first
                },
                [b; 2],
                true
            ),
            Err(ClaimConflict::Frontage)
        );
        set.frontage(road, site, second, [b; 2], true).unwrap();
        set.restore(&test.g).unwrap();
        let mut map = test.g.map_mut();
        assert_eq!(map.service_frontages[&road].len(), 4);
        map.release_service_frontage((road, site, 0));
        assert_eq!(map.service_frontages[&road].len(), 2);
        assert!(map.active_service_frontages.contains(&(road, site, 1)));
        assert!(!map.active_service_frontages.contains(&(road, site, 0)));
    }

    #[test]
    fn p9b_fix_sweeps_can_move_away_in_legal_acquisition_order() {
        let (mut test, site) = fire_station_on_parking_loop();
        let first = service_station(&test.g, site).unwrap().truck;
        let second = spawn_fire_truck(&mut test.g, Transform::new(vec3(350.0, 110.0, 0.0)));
        let a = owner(ServiceKind::Fire, site, 0);
        let b = owner(ServiceKind::Health, site, 1);
        let across = SweepClaim::new(std::array::from_fn(|i| vec3(i as f32, 0.0, 0.0)), None);
        let away = SweepClaim::new(
            std::array::from_fn(|i| vec3(8.0, 4.0 + i as f32, 0.0)),
            None,
        );

        let mut runtime = ServiceClaims::default();
        let keys = [
            (ClaimKey::Vehicle(first), a),
            (ClaimKey::Vehicle(second), b),
        ];
        runtime
            .try_claim_all(
                &keys,
                &[GeoClaim::Sweep {
                    vehicle: first,
                    claim: across,
                }],
            )
            .unwrap();
        assert!(runtime.activate_sweep(second, away));

        let mut restored = ClaimSet::default();
        add_trip(&mut restored, a, first, true);
        add_trip(&mut restored, b, second, true);
        restored.sweep(second, away);
        restored.sweep(first, across);
        restored.restore(&test.g).unwrap();
        assert_eq!(
            test.g
                .read::<ClaimRegistry>()
                .read()
                .unwrap()
                .sweeps()
                .count(),
            2
        );
    }

    #[test]
    fn p9b_claims_last_bed_conflict_and_foreign_ticket_leave_existing_claims_unchanged() {
        let site = BuildingID::from(slotmapd::KeyData::from_ffi(1));
        let truck = VehicleID::from(slotmapd::KeyData::from_ffi(1));
        let person = ClaimKey::Person(HumanID::from(slotmapd::KeyData::from_ffi(1)));
        let vehicle = ClaimKey::Vehicle(truck);
        let bed = ClaimKey::Bed(site, 0);
        let assigned = owner(ServiceKind::Health, site, 0);
        let other = owner(ServiceKind::Health, site, 1);
        let mut claims = ServiceClaims::default();
        let ticket = claims.try_claim_all(&[(bed, assigned)], &[]).unwrap();

        let keys = [
            (vehicle, other),
            (
                person,
                ClaimOwner {
                    role: Some(PersonRole::Patient),
                    ..other
                },
            ),
            (bed, other),
        ];
        assert_eq!(
            claims.try_claim_all(&keys, &[]).unwrap_err(),
            ClaimConflict::Key(bed)
        );
        assert!(claims.owner(vehicle).is_none());
        assert!(claims.owner(person).is_none());
        assert!(!claims.has_deployed());
        claims.release_all(ClaimTicket::keys(vec![(bed, other)]));
        assert_eq!(claims.owner(bed), Some(&assigned));
        claims.release_all(ticket);
        assert!(claims.owner(bed).is_none());
    }

    #[test]
    fn p9b_claims_mixed_restore_checks_both_geometries_and_publishes_the_union_once() {
        let (mut test, station, _, _) = staffed_fire_at_alarm();
        let first = service_station(&test.g, station).unwrap().truck;
        let second = spawn_fire_truck(&mut test.g, Transform::new(vec3(350.0, 110.0, 0.0)));
        let first_owner = owner(ServiceKind::Fire, station, 0);
        let second_owner = owner(ServiceKind::Health, station, 1);
        let first_path = std::array::from_fn(|i| vec3(i as f32, 0.0, 0.0));
        let second_path = std::array::from_fn(|i| vec3(8.0, i as f32 - 8.0, 0.0));
        let first_site = BuildingID::from(slotmapd::KeyData::from_ffi(10_000));
        let second_site = BuildingID::from(slotmapd::KeyData::from_ffi(10_001));
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        let shape = OBB::new(vec2(300.0, 200.0), Vec2::X, 12.0, 3.0);
        let displaced = OBB::new(vec2(400.0, 200.0), Vec2::X, 12.0, 3.0);

        let mut parking = Vec::new();
        test.g
            .read::<ParkingManagement>()
            .save(&mut parking)
            .unwrap();
        test.g.insert(ParkingManagement::load(&parking).unwrap());
        let fixture = |overlap_sweeps, second_shape| {
            let mut set = ClaimSet::default();
            // The bay resource is collected from the actual fire record. Its active
            // trip registration stands in for a saved moving fire response.
            let fire = test.g.read::<super::super::fire::FireFleet>();
            fire.collect_claims(&test.g, &mut set).unwrap();
            set.keys.remove(&ClaimKey::Vehicle(first));
            add_trip(&mut set, first_owner, first, true);
            add_trip(&mut set, second_owner, second, true);
            set.insert(ClaimKey::Stop(second_site), second_owner)
                .unwrap();
            set.sweep(first, SweepClaim::new(first_path, None));
            let path = if overlap_sweeps {
                second_path
            } else {
                second_path.map(|p| p + 100.0 * Vec3::X)
            };
            set.sweep(second, SweepClaim::new(path, None));
            set.frontage(road, first_site, first_owner, [shape; 2], true)
                .unwrap();
            set.frontage(road, second_site, second_owner, [second_shape; 2], true)
                .unwrap();
            set
        };
        let registry = test.g.read::<ClaimRegistry>();
        fixture(false, displaced).restore(&test.g).unwrap();
        let before = test.g.hashes();
        let frontage_count = test.g.map().service_frontages[&road].len();

        assert_eq!(
            fixture(true, displaced).restore(&test.g),
            Err(ClaimConflict::Sweep.reason())
        );
        assert_eq!(
            fixture(false, shape).restore(&test.g),
            Err(ClaimConflict::Frontage.reason())
        );
        assert_eq!(test.g.hashes(), before);
        assert_eq!(test.g.map().service_frontages[&road].len(), frontage_count);
        assert!(test
            .g
            .map()
            .active_service_frontages
            .contains(&(road, first_site, first_owner.bay)));
        assert!(test
            .g
            .map()
            .active_service_frontages
            .contains(&(road, second_site, second_owner.bay)));
        let live = registry.read().unwrap();
        assert_eq!(live.owner(ClaimKey::Vehicle(first)), Some(&first_owner));
        assert_eq!(live.owner(ClaimKey::Vehicle(second)), Some(&second_owner));
        assert_eq!(live.owner(ClaimKey::Stop(second_site)), Some(&second_owner));
        assert_eq!(live.sweeps().count(), 2);
    }

    #[test]
    fn p9b_claims_driveway_and_service_curb_conflict_in_either_restore_order() {
        use crate::map::{Density, Lot, ZoneCell, ZoneKind};

        let (mut test, station) = fire_station_on_parking_loop();
        let road = test.g.map().get(station).unwrap().connected_road.unwrap();
        let lot = {
            let map = test.g.map();
            map.lots()
                .values()
                .filter(|lot| {
                    lot.parent == road && !Lot::footprint_obstructed(&map, lot.shape, false)
                })
                .min_by_key(|lot| lot.shape.center().distance2(vec2(345.0, 131.0)) as u32)
                .unwrap()
                .id
        };
        let house = test
            .g
            .place_zoned_growable(
                lot,
                ZoneCell {
                    kind: ZoneKind::Residential,
                    density: Density::Low,
                },
            )
            .unwrap()
            .building;
        assert!(test.g.building_parking(house).is_some());
        let spot = test
            .g
            .map()
            .parking
            .all_spots()
            .find_map(|(id, _)| {
                test.g
                    .read::<ParkingManagement>()
                    .is_masked(id)
                    .then_some(id)
            })
            .expect("driveway masks a curb spot");
        let driveway_bytes = Bincode::encode(&test.g.read::<DrivewayTraffic>().properties).unwrap();
        let mut driveway = Bincode::decode(&driveway_bytes).unwrap();
        let owner = ServiceCurbOwner::Station(station);
        let expected = BTreeMap::from([(spot, owner)]);
        let legacy = Bincode::encode(&BTreeSet::from([spot])).unwrap();

        let restore_driveway = |driveway: &mut BuildingParking, parking: &mut ParkingManagement| {
            let mut work = usize::MAX;
            driveway.restore(
                &test.g.map(),
                test.g.world(),
                &test.g.read::<TransportGrid>(),
                parking,
                &mut work,
            )
        };

        // Service first claims the legacy reservation, and the driveway then rejects the mask.
        let mut service_first = ParkingManagement::load(&legacy).unwrap();
        service_first
            .restore_service_curb(expected.clone(), test.g.world())
            .unwrap();
        assert!(restore_driveway(&mut driveway, &mut service_first)
            .unwrap_err()
            .contains("curb"));
        assert!(!service_first.is_unreserved(spot));

        // Driveway first has rebuilt the mask before the service union is installed.
        let mut drive_first = ParkingManagement::default();
        let mut driveway = Bincode::decode(&driveway_bytes).unwrap();
        restore_driveway(&mut driveway, &mut drive_first).unwrap();
        assert!(drive_first.is_masked(spot));
        assert!(drive_first
            .restore_service_curb(expected.clone(), test.g.world())
            .is_err());
        let mut service_second = ParkingManagement::load(&legacy).unwrap();
        service_second.mask(spot);
        assert_eq!(
            service_second.restore_service_curb(expected, test.g.world()),
            Err("service curb conflicts with ordinary parking")
        );
        assert!(service_second.is_masked(spot));
    }
}

#[cfg(test)]
#[test]
fn p9b_2a_case_owned_bed_survives_claim_restore() {
    let city = crate::tests::TestCtx::new_fast();
    let clinic = BuildingID::from(slotmapd::KeyData::from_ffi(0x100000001));
    let mut claims = ClaimSet::default();
    let bed = ClaimKey::Bed(clinic, 1);
    let owner = ClaimOwner { fleet: ServiceKind::Health, site: clinic, bay: 0, trip: None, role: None };
    claims.insert(bed, owner).unwrap();
    claims.restore(&city.g).expect("the case owns its bed independently of a vehicle trip");
    assert_eq!(city.g.read::<ClaimRegistry>().read().unwrap().owner(bed), Some(&owner));
}
