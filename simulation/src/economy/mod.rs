//! Economy module
//!
//! This module contains all the code related to the economy of the game.
//!
//! The economy is divided in 2 parts:
//!
//! - The market, which is the place where goods are exchanged.
//! - The government, which is the entity representing the player
//!
use crate::utils::resources::Resources;
use crate::SoulID;
use crate::World;
use common::FastMap;
use egui_inspect::Inspect;
use geom::Vec3;
use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Debug;
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

pub mod balance;
mod budget;
pub mod cargo;
mod citystats;
mod demand;
mod ecostats;
pub mod goals;
pub mod income;
pub mod jobtiers;
pub mod labor;
mod government;
mod market;
pub mod population;
pub mod progression;
pub mod transit_stats;
mod trip_stats;

use crate::map::{BuildingID, BuildingKind, LaneID, LaneKind, Map, TraverseDirection};
use crate::map_dynamic::transit::elapsed_ticks;
use crate::map_dynamic::BuildingInfos;
use crate::souls::household::settle_local_pickup;
use crate::transportation::Location;
use crate::world::{CompanyID, HumanID};
pub use budget::*;
pub use citystats::*;
pub use demand::*;
pub use ecostats::*;
pub use government::*;
pub use market::*;
pub use transit_stats::TransitStats;
pub use trip_stats::*;
use prototypes::{GameTime, ItemID, Money};

const WORKER_CONSUMPTION_PER_MINUTE: Money = Money::new_cents(10);

#[derive(Inspect, Default, Serialize, Deserialize)]
pub struct Sold(pub Vec<Trade>);

#[derive(Inspect, Default, Serialize, Deserialize)]
pub struct Bought(pub BTreeMap<ItemID, Vec<Trade>>);

#[derive(Inspect, Debug, Default, Serialize, Deserialize)]
pub struct Workers(pub Vec<HumanID>);

/// Walking components and nearest door lanes of the current map. Each road
/// batch revalidates the entries that could have changed.
#[derive(Default)]
pub(crate) struct WalkingComponents {
    /// `(map identity, walking edit revision)` of the cached values.
    key: Option<(u64, u64)>,
    edits: Option<Arc<Mutex<crate::map::WalkingEdits>>>,
    labels: FastMap<LaneID, LaneID>,
    members: FastMap<LaneID, Vec<LaneID>>,
    doors: FastMap<BuildingID, DoorComponent>,
    door_index: market::DoorIndex,
    pending_doors: BTreeSet<BuildingID>,
    /// Last residence whose door was resolved ahead of the demand sample.
    warm_cursor: Option<BuildingID>,
    /// Residence generation the running warm-up pass started at.
    warm_pass: Option<u64>,
    /// Residence generation a finished pass covered. Edits queue their own doors.
    warm_done: Option<u64>,
    /// Door lookups that ran `Map::nearest_lane`.
    #[cfg(test)]
    pub(crate) door_scans: u64,
    /// Door entries tested against changed roads.
    #[cfg(test)]
    pub(crate) door_candidates: u64,
    /// Lanes labelled by flood fills.
    #[cfg(test)]
    pub(crate) flooded_lanes: u64,
}

/// The walking lane nearest to a door, and how near, for the door position the
/// lookup ran at.
#[derive(Clone, Copy)]
pub(super) struct DoorComponent {
    pub(super) pos: Vec3,
    pub(super) lane: Option<LaneID>,
    pub(super) distance2: f32,
    pub(super) ring: usize,
}

static NEXT_STAMP: AtomicU64 = AtomicU64::new(1);

/// A value with a process-unique stamp, renewed on every mutable access.
/// A cache keyed by the stamp stays valid while the value is unchanged.
/// Serializes as the bare value.
pub(crate) struct Stamped<T> {
    value: T,
    stamp: u64,
}

impl<T> Stamped<T> {
    fn new(value: T) -> Self {
        Self {
            value,
            stamp: NEXT_STAMP.fetch_add(1, Ordering::Relaxed),
        }
    }

    pub(crate) fn stamp(&self) -> u64 {
        self.stamp
    }
}

impl<T: Default> Default for Stamped<T> {
    fn default() -> Self {
        Self::new(T::default())
    }
}

impl<T> Deref for Stamped<T> {
    type Target = T;

    fn deref(&self) -> &T {
        &self.value
    }
}

impl<T> DerefMut for Stamped<T> {
    fn deref_mut(&mut self) -> &mut T {
        self.stamp = NEXT_STAMP.fetch_add(1, Ordering::Relaxed);
        &mut self.value
    }
}

impl<'a, T> IntoIterator for &'a Stamped<T>
where
    &'a T: IntoIterator,
{
    type Item = <&'a T as IntoIterator>::Item;
    type IntoIter = <&'a T as IntoIterator>::IntoIter;

    fn into_iter(self) -> Self::IntoIter {
        self.value.into_iter()
    }
}

impl<T: Serialize> Serialize for Stamped<T> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.value.serialize(serializer)
    }
}

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Stamped<T> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        T::deserialize(deserializer).map(Self::new)
    }
}

/// Sorted set of every worker on a company roster, rebuilt only when a roster changes.
/// Also keeps the job applicants found for one state of the job buy orders.
#[derive(Default)]
pub(crate) struct JobRosters {
    flat: Vec<HumanID>,
    sorted: Vec<HumanID>,
    /// Stamp of the job buy orders that `applicants` and `stale` were collected from.
    orders: Option<u64>,
    applicants: Vec<HumanID>,
    stale: Vec<SoulID>,
    /// Rosters whose every worker was seen holding `Work`, by company, with the
    /// `HumanStorage::work_released` value they were seen at.
    staffed: FastMap<CompanyID, (u64, Vec<HumanID>)>,
    /// The job orders and `HumanStorage::work_engaged` value at which every
    /// applicant was last seen able to apply.
    probed: Option<(u64, u64)>,
    /// Eligibility passes over the applicants.
    #[cfg(test)]
    pub(crate) probes: usize,
}

/// Whether two rosters hold the same workers in the same order. Rosters are
/// nearly always unchanged, so every entry is compared without an early exit,
/// which keeps the loop straight-line.
fn same_roster(a: &[HumanID], b: &[HumanID]) -> bool {
    use slotmapd::Key;
    a.len() == b.len()
        && a.iter().zip(b).fold(0_u64, |diff, (x, y)| {
            diff | (x.data().as_ffi() ^ y.data().as_ffi())
        }) == 0
}

impl JobRosters {
    /// Whether `roster` is exactly the roster whose workers were all seen holding
    /// `Work`, and nobody has lost `Work` since (`released` is the current
    /// `HumanStorage::work_released`).
    pub(crate) fn is_staffed(&self, company: CompanyID, roster: &[HumanID], released: u64) -> bool {
        self.staffed.get(&company).is_some_and(|(seen, staffed)| {
            *seen == released && same_roster(staffed, roster)
        })
    }

    /// Records that every worker on `roster` holds `Work`.
    pub(crate) fn mark_staffed(&mut self, company: CompanyID, roster: &[HumanID], released: u64) {
        let (seen, staffed) = self.staffed.entry(company).or_default();
        *seen = released;
        staffed.clear();
        staffed.extend_from_slice(roster);
    }

    /// Forgets the rosters of companies that no longer exist.
    pub(crate) fn forget_removed_companies(&mut self, world: &World) {
        if self.staffed.len() > world.companies.len() {
            self.staffed
                .retain(|company, _| world.companies.contains_key(*company));
        }
    }

    /// Returns the sorted, deduplicated workers. The second value is true when rebuilt.
    pub(crate) fn refresh(&mut self, world: &World) -> (&[HumanID], bool) {
        // The snapshot is the rosters in company order, so each roster is one
        // slice of it.
        let mut covered = 0;
        let unchanged = world.companies.values().all(|company| {
            let roster = company.workers.0.as_slice();
            let same = self
                .flat
                .get(covered..covered + roster.len())
                .is_some_and(|snapshot| same_roster(snapshot, roster));
            covered += roster.len();
            same
        }) && covered == self.flat.len();
        let rebuilt = !unchanged;
        if rebuilt {
            self.flat.clear();
            self.flat.extend(
                world
                    .companies
                    .values()
                    .flat_map(|company| company.workers.0.iter().copied()),
            );
            self.sorted.clone_from(&self.flat);
            self.sorted.sort_unstable();
            self.sorted.dedup();
        }
        (&self.sorted, rebuilt)
    }
}

impl EcoStats {
    /// Returns the retail units collected by residents in the longest history window.
    pub fn retail_fulfilled(&self) -> i64 {
        let retail = ItemID::new("retail-goods");
        self.internal_trade
            .iter_histories(LEVEL_FREQS.len() - 1)
            .find(|(id, _)| *id == retail)
            .map_or(0, |(_, history)| history.past_ring_items.iter().sum())
    }
}

/// Resolves what the demand sample and the shoppers ask of the walking
/// components, for a game that was just loaded.
pub(crate) fn warm_walking_components(world: &World, resources: &Resources) {
    let (Ok(residences), Ok(map)) = (
        resources.try_read::<crate::souls::residence::Residences>(),
        resources.try_read::<Map>(),
    ) else {
        return;
    };
    resources
        .write::<WalkingComponents>()
        .warm_all(world, &map, &residences);
}

pub fn market_update(world: &mut World, resources: &mut Resources) {
    let tiered = resources.read::<jobtiers::JobTiers>().indexed;
    settle_market(world, resources, tiered);
}

/// P10-A schedules this market entry point after activating the lifecycle writers.
pub fn market_update_tiered(world: &mut World, resources: &mut Resources) {
    settle_market(world, resources, true);
}

fn settle_market(world: &mut World, resources: &Resources, tiered: bool) {
    profiling::scope!("economy::market_update");
    let mut m = resources.write::<Market>();
    let job_opening = ItemID::new("job-opening");
    let tick = resources.read::<GameTime>().tick;

    let mut tiers = tiered.then(|| resources.write::<jobtiers::JobTiers>());
    let mut trades = match tiers.as_deref_mut() {
        Some(tiers) => m.prepare_job_matches(world, resources, job_opening, tick, tiers),
        None => m.prepare_legacy_job_matches(world, resources, job_opening, tick),
    };
    let freights = &world.freight_stations;
    let map = resources.read::<Map>();
    let infos = resources.read::<BuildingInfos>();
    let mut components = resources.write::<WalkingComponents>();
    components.warm_homes(
        &map,
        &resources.read::<crate::souls::residence::Residences>(),
    );
    let mut freight_policy = resources.write::<cargo::FreightTrace>();
    let mut buyer_lanes = BTreeMap::new();
    let mut seller_lanes = BTreeMap::new();
    trades.extend_from_slice(m.make_trades_filtered(
        |pos, units| {
            let station = freights
                .iter()
                .filter_map(|(id, freight)| {
                    let building = map.get(freight.f.building)?;
                    let terminal = cargo::Endpoint {
                        soul: SoulID::FreightStation(id),
                        building: building.id,
                    };
                    (matches!(building.kind, BuildingKind::RailFreightStation(_))
                        && infos.owner(building.id) == Some(terminal.soul)
                        && freight_policy.admit_export(terminal)
                        && freight_policy.export_units_fit(
                            terminal,
                            freight.f.waiting_cargo,
                            u64::from(units),
                        ))
                    .then_some((OrderedFloat(building.door_pos.xy().distance2(pos)), id))
                })
                .min()
                .map(|(_, id)| id)?;
            let freight = &freights[station].f;
            let terminal = cargo::Endpoint {
                soul: SoulID::FreightStation(station),
                building: freight.building,
            };
            freight_policy
                .reserve_export_space(terminal, freight.waiting_cargo, u64::from(units), 1)
                .then_some(terminal.soul)
        },
        |buyer, seller| {
            let SoulID::Human(buyer) = buyer else {
                return true;
            };
            let buyer_route = *buyer_lanes.entry(buyer).or_insert_with(|| {
                let human = world.humans.get(buyer)?;
                let pos = match human.location {
                    Location::Outside => human.trans.pos,
                    Location::RailTransit(id) => world.trains.get(id)?.trans.pos,
                    Location::TransitHeld => return None,
                    Location::Building(id) => map.get(id)?.door_pos,
                    Location::Vehicle(id) | Location::Transit(id) => {
                        world.vehicles.get(id)?.trans.pos
                    }
                };
                let lane = map.nearest_lane(pos, LaneKind::Walking, None)?;
                Some((lane, human.goods.excluded_seller()))
            });
            let Some((buyer_lane, excluded_seller)) = buyer_route else {
                return false;
            };
            if excluded_seller == Some(seller) {
                return false;
            }
            let seller_lane = *seller_lanes.entry(seller).or_insert_with(|| {
                // A closed site sells nothing and hires nobody, however long it keeps its owner.
                let store = map
                    .get(infos.building_owned_by(seller)?)
                    .filter(|store| map.is_open_site(store.id))?;
                let road = map.get(store.connected_road?)?;
                road.lanes_iter()
                    .filter(|&(_, kind)| kind == LaneKind::Walking)
                    .map(|(id, _)| id)
                    .min_by_key(|&id| {
                        let distance = map.lanes()[id].points.project_dist2(store.door_pos);
                        (OrderedFloat(distance), id)
                    })
            });
            seller_lane.is_some_and(|seller_lane| {
                components.lane_component(&map, buyer_lane)
                    == components.lane_component(&map, seller_lane)
            })
        },
        tiered,
    ));
    drop((m, map, infos, components, freight_policy));

    let retail = ItemID::new("retail-goods");
    // A hook that returns true owns the whole settlement: budget, stock and the
    // trade's EcoStats entry via `EcoStats::record_trade` when it completes.
    // Recording here as well would count the trade twice.
    trades.retain(|&trade| {
        if trade.kind == job_opening {
            return true;
        }
        if matches!(trade.buyer.0, SoulID::Human(_)) {
            return !settle_local_pickup(world, resources, trade);
        }
        !cargo::settle_physical_match(world, resources, trade)
    });

    for &trade in &trades {
        log::debug!("A trade was made! {:?}", trade);

        if trade.kind == job_opening {
            if let SoulID::GoodsCompany(id) = trade.seller.0 {
                let comp = world.companies.get_mut(id).unwrap();
                let human = trade.buyer.0.try_into().unwrap();
                comp.workers.0.push(human);
                if let Some(tiers) = tiers.as_deref_mut() {
                    jobtiers::on_hired(tiers, id, human);
                }
                crate::info_views::fields::regional_address_changed(resources, comp.comp.building);
            }
        }
        let category = if trade.money_delta < Money::ZERO {
            BudgetCategory::TradeImport
        } else {
            BudgetCategory::TradeExport
        };
        Budget::apply(resources, category, trade.money_delta);

        if let SoulID::GoodsCompany(id) = trade.seller.0 {
            if trade.kind != job_opening {
                world.companies.get_mut(id).unwrap().sold.0.push(trade);
            }
        }

        match trade.buyer.0 {
            SoulID::Human(id) => {
                world.edit_human(id, |h| {
                    h.bought.0.entry(trade.kind).or_default().push(trade);
                });
            }
            SoulID::GoodsCompany(id) => {
                if let Some(c) = world.companies.get_mut(id) {
                    c.bought.0.entry(trade.kind).or_default().push(trade)
                }
            }
            SoulID::FreightStation(_) => {}
        }
    }
    if let Some(tiers) = tiers.as_deref() {
        tiers.assert_settled(world);
    }
    trades.retain(|trade| trade.kind != retail || !matches!(trade.buyer.0, SoulID::Human(_)));
    resources.write::<EcoStats>().advance(tick.0, &trades);

    let open_day = elapsed_ticks(resources).0 / TICKS_PER_BUDGET_DAY;
    resources
        .write::<DailyEconomyMetrics>()
        .retain_recent(open_day);
}

/// Labels walking lanes connected by sidewalk corners and crossings for the current topology.
fn walking_component(
    map: &Map,
    components: &mut FastMap<LaneID, LaneID>,
    members: &mut FastMap<LaneID, Vec<LaneID>>,
    start: LaneID,
) -> LaneID {
    if let Some(&component) = components.get(&start) {
        return component;
    }
    let mut pending = vec![start];
    let mut group = Vec::new();
    components.insert(start, start);
    while let Some(id) = pending.pop() {
        group.push(id);
        let lane = &map.lanes()[id];
        for intersection in [lane.src, lane.dst] {
            for (turn, direction) in map.intersections()[intersection].turns_from(id) {
                let adjacent = match direction {
                    TraverseDirection::Forward => turn.dst,
                    TraverseDirection::Backward => turn.src,
                };
                if map.lanes()[adjacent].kind == LaneKind::Walking {
                    if let std::collections::hash_map::Entry::Vacant(entry) =
                        components.entry(adjacent)
                    {
                        entry.insert(start);
                        pending.push(adjacent);
                    }
                }
            }
        }
    }
    members.insert(start, group);
    start
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::souls::goods_company::GoodsCompanyState;
    use crate::tests::TestCtx;
    use crate::world::CompanyEnt;
    use geom::Transform;
    use prototypes::GoodsCompanyID;
    use slotmapd::KeyData;

    fn worker(id: u64) -> HumanID {
        HumanID::from(KeyData::from_ffi((1 << 32) | id))
    }

    fn company(ctx: &mut TestCtx, roster: &[u64]) -> CompanyID {
        ctx.g.world_mut_unchecked().insert(CompanyEnt {
            trans: Transform::new(Vec3::ZERO),
            comp: GoodsCompanyState {
                proto: GoodsCompanyID::new("commercial-l1"),
                building: BuildingID::default(),
                max_workers: 12,
                progress: 0.0,
                driver: None,
                trucks: vec![],
            },
            workers: Workers(roster.iter().map(|&id| worker(id)).collect()),
            sold: Default::default(),
            bought: Default::default(),
        })
    }

    #[test]
    fn scale_s2_roster_snapshot_compares_like_the_flattened_rosters() {
        let mut ctx = TestCtx::new_fast();
        let a = company(&mut ctx, &[3, 1]);
        let b = company(&mut ctx, &[2, 1]);
        let mut rosters = JobRosters::default();
        let flattened = |ctx: &TestCtx| -> Vec<HumanID> {
            ctx.g
                .world()
                .companies
                .values()
                .flat_map(|company| company.workers.0.iter().copied())
                .collect()
        };
        // (edit, whether the snapshot of the flattened rosters changes)
        type Edit = Box<dyn Fn(&mut TestCtx)>;
        let edits: Vec<(&str, Edit, bool)> = vec![
            ("first sight", Box::new(|_| {}), true),
            ("unchanged", Box::new(|_| {}), false),
            (
                "in place",
                Box::new(move |ctx| ctx.g.world.companies[b].workers.0[1] = worker(4)),
                true,
            ),
            (
                // [3,1],[2,4] -> [3],[1,2,4]: the same sequence in another split.
                "boundary moves",
                Box::new(move |ctx| {
                    let moved = ctx.g.world.companies[a].workers.0.pop().unwrap();
                    ctx.g.world.companies[b].workers.0.insert(0, moved);
                }),
                false,
            ),
            (
                "roster grows",
                Box::new(move |ctx| ctx.g.world.companies[a].workers.0.push(worker(9))),
                true,
            ),
            (
                "roster shrinks",
                Box::new(move |ctx| {
                    ctx.g.world.companies[b].workers.0.pop();
                }),
                true,
            ),
            (
                "new empty company",
                Box::new(|ctx| {
                    company(ctx, &[]);
                }),
                false,
            ),
            (
                "new staffed company",
                Box::new(|ctx| {
                    company(ctx, &[7, 8]);
                }),
                true,
            ),
            (
                "company removed",
                Box::new(move |ctx| {
                    ctx.g.world_mut_unchecked().companies.remove(a);
                }),
                true,
            ),
            (
                "last roster emptied",
                Box::new(move |ctx| ctx.g.world.companies[b].workers.0.clear()),
                true,
            ),
        ];
        let mut previous = Vec::new();
        for (name, edit, changes) in edits {
            edit(&mut ctx);
            let now = flattened(&ctx);
            assert_eq!(previous != now, changes, "{name}: fixture");
            let (sorted, rebuilt) = rosters.refresh(ctx.g.world());
            assert_eq!(rebuilt, changes, "{name}");
            let mut expected = now.clone();
            expected.sort_unstable();
            expected.dedup();
            // A rebuild is only skipped when the sorted roster is already right.
            assert_eq!(sorted, &expected[..], "{name}");
            previous = now;
        }
    }
}
