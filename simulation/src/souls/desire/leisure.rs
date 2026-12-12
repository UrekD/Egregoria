use std::cell::RefCell;
use std::collections::BTreeMap;

use geom::Vec3;
use prototypes::{
    try_prototype, GameTime, ServiceID, ServiceKind, TICKS_PER_MINUTE, TICKS_PER_REALTIME_SECOND,
};

use crate::map::{Building, BuildingID, Map, ProjectFilter, ProjectKind};
use crate::map_dynamic::{
    mode_choice, walking_route_distance, BuildingInfos, ElectricityFlow, WalkingReach,
};
use crate::souls::household::{HouseholdClaims, HouseholdStock};
use crate::transportation::Location;
use crate::world::CompanyEnt;
use crate::{CompanyID, HumanID, SoulID};
use slotmapd::{HopSlotMap, Key};

pub(crate) const PARK_DWELL: u64 = 35 * TICKS_PER_MINUTE;
/// A walking budget (real time, one game hour at the old 10× clock).
pub(crate) const PARK_TRAVEL_LIMIT: u64 = 6 * 60 * TICKS_PER_REALTIME_SECOND;
pub(crate) const AFTER_WORK_RADIUS: f32 = 600.0;

pub(crate) fn leisure_score(stock: &HouseholdStock, time: &GameTime, now: u64) -> f32 {
    if now >= stock.next_leisure
        && (12..21).contains(&time.daytime.hour)
        && stock.needs.leisure < 0.59
    {
        0.67
    } else {
        0.0
    }
}

pub(crate) type Companies = HopSlotMap<CompanyID, CompanyEnt>;

/// The base park's capacity (base_mod `service("park", …, radius 300, capacity 200, …)`):
/// a fully staffed base park has Huff attractiveness A = 1 (Q8 256) in the race
/// (MS-B1 addendum). Parks are weighted by their current capacity — design capacity times
/// staffing — so an understaffed park draws proportionally fewer visitors, and a modded
/// larger park draws more.
const PARK_REFERENCE_CAPACITY: usize = 200;

/// The park attractiveness `A` in Q8 for the Huff race (MS-B1 addendum).
pub(crate) fn park_attract_q8(capacity: usize) -> u32 {
    let q8 =
        (u64::try_from(capacity).unwrap_or(u64::MAX) * 256) / PARK_REFERENCE_CAPACITY as u64;
    u32::try_from(q8).unwrap_or(u32::MAX).max(1)
}

fn operating_park(
    id: BuildingID,
    companies: &Companies,
    map: &Map,
    infos: &BuildingInfos,
    electricity: &ElectricityFlow,
) -> Option<(Vec3, usize, f32)> {
    let building = map
        .get(id)
        .filter(|building| map.is_open_site(id) && !building.is_orphaned())?;
    building.connected_road?;
    let proto = try_prototype(ServiceID::from(building.kind.as_goods_company()?))?;
    if proto.service_kind != ServiceKind::Park
        || map
            .electricity
            .net_id(id)
            .is_some_and(|net| electricity.blackout(net))
    {
        return None;
    }
    let SoulID::GoodsCompany(owner) = infos.owner(id)? else {
        return None;
    };
    let company = companies.get(owner)?;
    let capacity =
        (proto.capacity as f32 * company.raw_productivity(proto, building.zone.as_ref())) as usize;
    (capacity > 0).then_some((building.door_pos, capacity, proto.radius_m))
}

pub(crate) struct ParkChoices<'a> {
    pub(crate) companies: &'a Companies,
    pub(crate) map: &'a Map,
    pub(crate) infos: &'a BuildingInfos,
    pub(crate) electricity: &'a ElectricityFlow,
    pub(crate) walk_distances: RefCell<BTreeMap<([u32; 3], BuildingID), Option<f32>>>,
}

impl ParkChoices<'_> {
    pub(crate) fn walk_fits(
        &self,
        origin: Vec3,
        destination: &Building,
        speed: f32,
        travel_ticks: u64,
    ) -> bool {
        let limit = speed * travel_ticks as f32 / TICKS_PER_REALTIME_SECOND as f32;
        if origin.distance2(destination.door_pos) > limit.powi(2) {
            return false;
        }
        // Residents leaving the same building can share the exact route
        // distance during this decision pass, even at different walking speeds.
        let start = [origin.x.to_bits(), origin.y.to_bits(), origin.z.to_bits()];
        self.walk_distances
            .borrow_mut()
            .entry((start, destination.id))
            .or_insert_with(|| walking_route_distance(self.map, origin, destination.door_pos))
            .is_some_and(|distance| distance <= limit)
    }

    pub(crate) fn still_has_slot(
        &self,
        claims: &HouseholdClaims,
        park: BuildingID,
        visitor: HumanID,
    ) -> bool {
        let Some((_, capacity, _)) =
            operating_park(park, self.companies, self.map, self.infos, self.electricity)
        else {
            return false;
        };
        claims.parks.get(&park).is_some_and(|visitors| {
            visitors
                .iter()
                .take(capacity)
                .any(|&(_, _, id)| id == visitor)
        })
    }

    /// The park this household claims now: an exponential race (MS part B1) over the parks
    /// inside the catchment, keyed by `seed`, weighted by the park's Huff attractiveness
    /// (its capacity over the base park's 200, MS-B1 addendum) and decayed by the caller's
    /// `tau_park` (from the saved `ModeCosts`); the park ID stays the tie-break.
    pub(crate) fn claim(
        &self,
        claims: &HouseholdClaims,
        walking: &mut WalkingReach,
        origin: Vec3,
        speed: f32,
        loc: &Location,
        seed: u64,
        tau_park: f32,
    ) -> Option<BuildingID> {
        // The spatial query limits candidates to a viable one-hour walk. Use
        // current staffing and power for each park, as on arrival and at dwell.
        let reach = speed * PARK_TRAVEL_LIMIT as f32 / TICKS_PER_REALTIME_SECOND as f32;
        let mut candidates: Vec<_> = self
            .map
            .spatial_map()
            .query_around(origin.xy(), reach, ProjectFilter::BUILDING)
            .filter_map(|kind| {
                let ProjectKind::Building(id) = kind else {
                    return None;
                };
                if *loc == Location::Building(id) {
                    return None;
                }
                let (pos, capacity, park_radius) =
                    operating_park(id, self.companies, self.map, self.infos, self.electricity)?;
                let distance = pos.distance2(origin);
                if claims
                    .parks
                    .get(&id)
                    .is_some_and(|visitors| visitors.len() >= capacity)
                    || distance > reach.min(park_radius).powi(2)
                {
                    return None;
                }
                Some((
                    mode_choice::race_key_weighted(
                        seed,
                        id.data().as_ffi(),
                        distance.sqrt(),
                        tau_park,
                        park_attract_q8(capacity),
                    ),
                    id,
                ))
            })
            .collect();
        if candidates.is_empty() {
            return None;
        }
        candidates.sort_unstable();
        let start = walking.component_at(self.map, origin)?;
        let (_, id) = candidates.into_iter().find(|&(_, id)| {
            let park = self.map.get(id).unwrap();
            walking.reaches_building(self.map, start, park)
                && self.walk_fits(origin, park, speed, PARK_TRAVEL_LIMIT)
        })?;
        Some(id)
    }
}
