use std::collections::{BTreeMap, BTreeSet};

use common::saveload::{Bincode, Encoder, WireDecode, WireError, WireReader};
use geom::Vec2;
use prototypes::{try_prototype, GrowableCompanyID};
use serde::de::{Error as _, SeqAccess, Visitor};
use serde::ser::SerializeTuple;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use super::market::{PipeMatching, PipeNetwork, PipeScanQueue};
use crate::economy::{HiringPriority, Market};
use crate::map::{Building, BuildingID, Map, ZoneKind};
use crate::map_dynamic::BuildingInfos;
use crate::souls::demography::{slot_key, Demography, EduLevel, MIN_SLOT_KEY_BYTES};
use crate::world::CompanyEnt;
use crate::{CompanyID, HumanID, Simulation, SoulID, World};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum JobTier {
    Basic = 0,
    Skilled = 1,
    Professional = 2,
}

impl JobTier {
    pub(super) const ASCENDING: [Self; 3] = [Self::Basic, Self::Skilled, Self::Professional];
    pub(super) const DESCENDING: [Self; 3] = [Self::Professional, Self::Skilled, Self::Basic];
}

pub const MIN_EDU: [EduLevel; 3] = [EduLevel::None, EduLevel::Secondary, EduLevel::Tertiary];

/// P10-8: walk radius (m) of the tiered matcher's locality term. One block.
///
/// The matcher scores candidates by `distance² + LOCALITY_WEIGHT · excess`
/// (`excess` = tiers above the opening's minimum), so an overqualified
/// applicant beats a minimum-tier rival only inside roughly this radius of
/// the rival; beyond it the least-overqualified applicant always wins.
/// This restores local pairing that the first-tier-wins rule lost; note the
/// zones2 Mixed Use shopping benefit additionally needs the overqualified
/// residents to still be in the applicant pool when the in-building openings
/// are queried, which the Skilled window undermines (see the ShoppingGate
/// comment in scenarios/src/builtin/zones2.rs).
pub const LOCALITY_RADIUS: f32 = 150.0;
/// Penalty weight `W = R_local²` traded against squared distance per excess tier.
pub const LOCALITY_WEIGHT: f32 = LOCALITY_RADIUS * LOCALITY_RADIUS;

pub const fn natural_tier(edu: EduLevel) -> JobTier {
    match edu {
        EduLevel::None | EduLevel::Primary => JobTier::Basic,
        EduLevel::Secondary => JobTier::Skilled,
        EduLevel::Tertiary => JobTier::Professional,
    }
}

pub fn professional_enabled() -> bool {
    false
}

pub fn tier_split(kind: ZoneKind, _level: u8, professional: bool) -> [u8; 3] {
    match kind {
        ZoneKind::Industrial => [10, 6, 0],
        ZoneKind::Commercial => [11, 5, 0],
        ZoneKind::Office if professional => [0, 7, 9],
        ZoneKind::Office => [0, 16, 0],
        _ => [16, 0, 0],
    }
}

/// Allocates sixteenths by largest remainder, breaking ties in tier order.
pub fn tier_slots(max_workers: u32, split: [u8; 3]) -> [u32; 3] {
    assert_eq!(split.into_iter().map(u32::from).sum::<u32>(), 16);
    let products = split.map(|share| u64::from(max_workers) * u64::from(share));
    let mut slots = products.map(|product| (product / 16) as u32);
    let mut tiers = [0, 1, 2];
    tiers.sort_by_key(|&tier| std::cmp::Reverse(products[tier] % 16));
    let unallocated = max_workers - slots.iter().sum::<u32>();
    for tier in tiers.into_iter().take(unallocated as usize) {
        slots[tier] += 1;
    }
    slots
}

pub fn wage_index(tier: JobTier) -> u32 {
    [700, 1100, 1900][tier as usize]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct JobAssign {
    pub company: CompanyID,
    pub tier: JobTier,
}

#[derive(Debug, Default, PartialEq, Eq)]
pub struct JobTiers {
    pub assign: BTreeMap<HumanID, JobAssign>,
    pub match_cursor: Option<CompanyID>,
    pub(crate) continuation: Option<MatchContinuation>,
    pub(crate) reverse_due: bool,
    pub(crate) pipes: PipeMatching,
    pub occupied: BTreeMap<CompanyID, [u32; 3]>,
    pub slots: BTreeMap<CompanyID, [u32; 3]>,
    pub matched: BTreeMap<HumanID, JobAssign>,
    pub(crate) reserved: BTreeMap<CompanyID, [u32; 3]>,
    pub(crate) indexed: bool,
    pub(crate) priority_openings: [BTreeSet<CompanyID>; 5],
    pub(crate) utility_vacancies: UtilityVacancies,
    pub(crate) utility_companies: BTreeSet<CompanyID>,
    pub(crate) standard_companies: BTreeSet<CompanyID>,
    pub(crate) openings_by_tier: [BTreeSet<CompanyID>; 3],
}

#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct UtilityVacancies {
    context: Option<(u64, u64)>,
    companies: BTreeMap<CompanyID, (usize, BuildingID)>,
    pub(super) grids: [BTreeMap<BuildingID, BTreeSet<CompanyID>>; HiringPriority::UTILITY.len()],
}

impl UtilityVacancies {
    fn context(map: &Map) -> (u64, u64) {
        (map.identity(), map.electricity.generation())
    }

    fn update(&mut self, company: CompanyID, grid: Option<(usize, BuildingID)>) {
        if self.companies.get(&company).copied() == grid {
            return;
        }
        if let Some((class, first)) = self.companies.remove(&company) {
            let grid = self.grids[class].get_mut(&first).unwrap();
            grid.remove(&company);
            if grid.is_empty() {
                self.grids[class].remove(&first);
            }
        }
        if let Some((class, first)) = grid {
            self.companies.insert(company, (class, first));
            self.grids[class].entry(first).or_default().insert(company);
        }
    }
}

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct MatchContinuation {
    pub priority: [Option<CompanyID>; 5],
    pub reverse: [Option<CompanyID>; 3],
    pub forward_donor: DonorCursor,
    pub reverse_donor: DonorCursor,
    pub applicant: Option<ApplicantSearch>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct DonorCursor {
    pub company: Option<CompanyID>,
    pub worker_offset: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct ApplicantSearch {
    pub company: CompanyID,
    pub minimum: JobTier,
    pub x: u32,
    pub y: u32,
    pub book: u64,
    pub last: Option<HumanID>,
    pub best: Option<HumanID>,
}

impl Serialize for JobTiers {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        JobTiersSave {
            tiers: self,
            pipes: self.pipes.checkpoint(),
        }
        .serialize(serializer)
    }
}

struct JobTiersSave<'a> {
    tiers: &'a JobTiers,
    pipes: BTreeMap<BuildingID, PipeNetwork>,
}

impl Serialize for JobTiersSave<'_> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let tiers = self.tiers;
        let queued = !tiers.pipes.queue.pending.is_empty();
        let extended = tiers.reverse_due || !self.pipes.is_empty() || queued;
        // Null company IDs mark the staged continuation, the extended pipe
        // fields, and the scan queue, in that order.
        let mut tuple = serializer.serialize_tuple(if queued {
            9
        } else if extended {
            7
        } else if tiers.continuation.is_some() {
            4
        } else {
            2
        })?;
        tuple.serialize_element(&tiers.assign)?;
        if let Some(continuation) = &tiers.continuation {
            tuple.serialize_element(&Some(CompanyID::default()))?;
            if extended {
                tuple.serialize_element(&Some(CompanyID::default()))?;
            }
            if queued {
                tuple.serialize_element(&Some(CompanyID::default()))?;
            }
            tuple.serialize_element(&tiers.match_cursor)?;
            tuple.serialize_element(continuation)?;
            if extended {
                tuple.serialize_element(&tiers.reverse_due)?;
                tuple.serialize_element(&self.pipes)?;
            }
            if queued {
                tuple.serialize_element(&tiers.pipes.queue)?;
            }
        } else {
            tuple.serialize_element(&tiers.match_cursor)?;
        }
        tuple.end()
    }
}

impl<'de> Deserialize<'de> for JobTiers {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct JobTiersVisitor;

        impl<'de> Visitor<'de> for JobTiersVisitor {
            type Value = JobTiers;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("a job-tier record")
            }

            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<JobTiers, A::Error> {
                let mut tiers = JobTiers::default();
                tiers.assign = seq
                    .next_element()?
                    .ok_or_else(|| A::Error::invalid_length(0, &self))?;
                tiers.match_cursor = seq
                    .next_element()?
                    .ok_or_else(|| A::Error::invalid_length(1, &self))?;
                if tiers.match_cursor == Some(CompanyID::default()) {
                    tiers.match_cursor = seq
                        .next_element()?
                        .ok_or_else(|| A::Error::invalid_length(2, &self))?;
                    let extended = tiers.match_cursor == Some(CompanyID::default());
                    let mut queued = false;
                    if extended {
                        tiers.match_cursor = seq
                            .next_element()?
                            .ok_or_else(|| A::Error::invalid_length(3, &self))?;
                        queued = tiers.match_cursor == Some(CompanyID::default());
                        if queued {
                            tiers.match_cursor = seq
                                .next_element()?
                                .ok_or_else(|| A::Error::invalid_length(4, &self))?;
                        }
                    }
                    tiers.continuation = seq.next_element()?;
                    if tiers.continuation.is_none() {
                        return Err(A::Error::invalid_length(
                            3 + usize::from(extended) + usize::from(queued),
                            &self,
                        ));
                    }
                    if extended {
                        tiers.reverse_due = seq.next_element()?.ok_or_else(|| {
                            A::Error::invalid_length(5 + usize::from(queued), &self)
                        })?;
                        let pipes = seq.next_element()?.ok_or_else(|| {
                            A::Error::invalid_length(6 + usize::from(queued), &self)
                        })?;
                        tiers.pipes = PipeMatching::from_checkpoint(pipes);
                    }
                    if queued {
                        tiers.pipes.queue = seq
                            .next_element()?
                            .ok_or_else(|| A::Error::invalid_length(8, &self))?;
                    }
                }
                Ok(tiers)
            }
        }

        deserializer.deserialize_tuple(9, JobTiersVisitor)
    }
}

/// Derived matching work from the most recent market pass.
#[derive(Default)]
pub struct JobMatchWork {
    pub inspections: usize,
    pub scan_budget: usize,
    pub applicant_inspections: usize,
    pub network_buildings: usize,
    pub network_budget: usize,
    pub donor_companies: usize,
    pub donor_workers: usize,
    pub donor_comparisons: usize,
    pub hires: usize,
    pub hire_budget: usize,
}

impl JobMatchWork {
    pub(super) fn inspect_applicant(&mut self) -> Result<(), ()> {
        if self.applicant_inspections >= self.scan_budget {
            return Err(());
        }
        self.applicant_inspections += 1;
        self.inspections += 1;
        Ok(())
    }
}

pub fn on_hired(tiers: &mut JobTiers, company: CompanyID, human: HumanID) {
    let assignment = tiers
        .matched
        .remove(&human)
        .expect("hire must have a reserved tier");
    assert_eq!(assignment.company, company);
    decrement(&mut tiers.reserved, assignment);
    assert!(tiers.assign.insert(human, assignment).is_none());
    tiers.occupied.entry(company).or_default()[assignment.tier as usize] += 1;
    tiers.pipes.on_workers_changed(company, 1);
}

pub fn transfer_reserve(tiers: &mut JobTiers, human: HumanID, to: CompanyID, tier: JobTier) {
    on_released(tiers, human);
    tiers.reserve(human, to, tier);
}

/// Removes the assignment. The caller removes the roster entry and then synchronizes the opening.
pub fn on_released(tiers: &mut JobTiers, human: HumanID) {
    if let Some(assignment) = tiers.assign.remove(&human) {
        decrement(&mut tiers.occupied, assignment);
        tiers.pipes.on_workers_changed(assignment.company, -1);
    }
}

fn decrement(counts: &mut BTreeMap<CompanyID, [u32; 3]>, assignment: JobAssign) {
    let count = counts.get_mut(&assignment.company).expect("counted job");
    count[assignment.tier as usize] -= 1;
    if *count == [0; 3] {
        counts.remove(&assignment.company);
    }
}

/// Call after changing the planned slots or removing a worker from the roster.
pub fn on_slots_changed(sim: &Simulation, company: CompanyID, max_workers: u32) -> bool {
    let mut tiers = sim.write::<JobTiers>();
    if !tiers.indexed {
        return false;
    }
    let map = sim.map();
    let Some((entity, building)) = sim.world().companies.get(company).and_then(|entity| {
        map.get(entity.comp.building)
            .map(|building| (entity, building))
    }) else {
        return false;
    };
    debug_assert_eq!(max_workers, entity.comp.max_workers);
    tiers.set_company(company, entity, building, &map);
    tiers
        .pipes
        .sync_provider(&map, &sim.read::<BuildingInfos>(), company, entity);
    let offered = tiers.offered(company, entity).into_iter().sum();
    sync_openings(
        &mut sim.write::<Market>(),
        company,
        building.door_pos.xy(),
        offered,
    );
    true
}

/// Drop the derived company entry when the lifecycle removes its market account.
pub fn on_company_removed(tiers: &mut JobTiers, company: CompanyID) {
    tiers.slots.remove(&company);
    tiers.openings_by_tier.iter_mut().for_each(|companies| {
        companies.remove(&company);
    });
    tiers.priority_openings.iter_mut().for_each(|companies| {
        companies.remove(&company);
    });
    tiers.utility_vacancies.update(company, None);
    tiers.utility_companies.remove(&company);
    tiers.standard_companies.remove(&company);
    tiers.pipes.remove_provider(company);
}

pub fn sync_openings(market: &mut Market, company: CompanyID, door: Vec2, offered: u32) {
    market.sync_job_openings(company, door, offered);
}

fn slots_for(entity: &CompanyEnt, building: &Building) -> [u32; 3] {
    let split = if HiringPriority::for_company(entity.comp.proto) != HiringPriority::Standard {
        [16, 0, 0]
    } else if let Some(site) = building.development() {
        tier_split(site.zone.kind, site.level, professional_enabled())
    } else if let Some(proto) =
        try_prototype(GrowableCompanyID::from(entity.comp.proto)).filter(|proto| proto.growable)
    {
        tier_split(proto.zone_kind, proto.level, professional_enabled())
    } else {
        [16, 0, 0]
    };
    tier_slots(entity.comp.max_workers, split)
}

/// Eager legacy migration: seats every rostered worker in a fresh job book, over-capacity
/// workers as Basic. No production path calls it (a load validates the book and calls
/// `rebuild_after_load`); fixtures use it to staff by hand (`tests::reseat`) and to
/// walk a legacy city through activation.
pub fn migrate_filled_jobs(sim: &Simulation) {
    let mut tiers = sim.write::<JobTiers>();
    let demo = sim.read::<Demography>();
    let map = sim.map();
    *tiers = JobTiers {
        continuation: Some(MatchContinuation::default()),
        ..JobTiers::default()
    };
    let companies: BTreeMap<_, _> = sim.world().companies.iter().collect();
    for (company, entity) in companies {
        let slots = map
            .get(entity.comp.building)
            .map_or([0; 3], |b| slots_for(entity, b));
        for &human in &entity.workers.0 {
            let natural = demo
                .lives
                .get(&human)
                .map_or(JobTier::Basic, |life| natural_tier(life.edu));
            let counts = tiers.occupied.entry(company).or_default();
            let tier = JobTier::DESCENDING
                .into_iter()
                .find(|&tier| tier <= natural && counts[tier as usize] < slots[tier as usize])
                .unwrap_or(JobTier::Basic);
            counts[tier as usize] += 1;
            tiers.assign.insert(human, JobAssign { company, tier });
        }
    }
    drop((tiers, demo, map));
    rebuild_after_load(sim);
    let mut market = sim.write::<Market>();
    let tiers = sim.read::<JobTiers>();
    let map = sim.map();
    let infos = sim.read::<crate::map_dynamic::BuildingInfos>();
    for (company, entity) in &sim.world().companies {
        if let Some(building) = map.get(entity.comp.building).filter(|building| {
            !building.is_orphaned()
                && crate::map_dynamic::active_business(building, &infos, sim.world())
                    .is_some_and(|business| business.company == company)
        }) {
            let offered = tiers.offered(company, entity).into_iter().sum();
            sync_openings(&mut market, company, building.door_pos.xy(), offered);
        }
    }
}

/// Call after validating the active checkpoint and company prototypes.
pub fn rebuild_after_load(sim: &Simulation) {
    sim.write::<JobTiers>().rebuild_indexes(sim);
}

pub(crate) const MIN_ASSIGN_ENTRY_BYTES: usize = MIN_SLOT_KEY_BYTES * 2 + 1;

impl WireDecode for JobTiers {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        let assign = r.map_entries(MIN_ASSIGN_ENTRY_BYTES, |r| {
            let human = slot_key(r)?;
            let company = slot_key(r)?;
            let tier = JobTier::ASCENDING[r.enum_tag(3)? as usize];
            Ok((human, JobAssign { company, tier }))
        })?;
        let mut match_cursor = r.option(slot_key)?;
        let mut extended = false;
        let mut queued = false;
        let continuation = if match_cursor == Some(CompanyID::default()) {
            match_cursor = r.option(slot_key)?;
            extended = match_cursor == Some(CompanyID::default());
            if extended {
                match_cursor = r.option(slot_key)?;
                queued = match_cursor == Some(CompanyID::default());
                if queued {
                    match_cursor = r.option(slot_key)?;
                }
            }
            let mut priority = [None; 5];
            for cursor in &mut priority {
                *cursor = r.option(slot_key)?;
            }
            let mut reverse = [None; 3];
            for cursor in &mut reverse {
                *cursor = r.option(slot_key)?;
            }
            Some(MatchContinuation {
                priority,
                reverse,
                forward_donor: DonorCursor::decode(r)?,
                reverse_donor: DonorCursor::decode(r)?,
                applicant: r.option(|r| {
                    Ok(ApplicantSearch {
                        company: slot_key(r)?,
                        minimum: JobTier::ASCENDING[r.enum_tag(3)? as usize],
                        x: r.u32()?,
                        y: r.u32()?,
                        book: r.u64()?,
                        last: r.option(slot_key)?,
                        best: r.option(slot_key)?,
                    })
                })?,
            })
        } else {
            None
        };
        let (reverse_due, mut pipes) = if extended {
            let due = r.bool()?;
            let networks = r.map_entries(MIN_SLOT_KEY_BYTES + 6, |r| {
                Ok((
                    slot_key(r)?,
                    PipeNetwork {
                        last: r.option(slot_key)?,
                        demand: r.u64()?,
                        supply: [r.u64()?, r.u64()?],
                        producing: [r.u32()?, r.u32()?],
                    },
                ))
            })?;
            (due, PipeMatching::from_checkpoint(networks))
        } else {
            (false, PipeMatching::default())
        };
        if queued {
            pipes.queue = PipeScanQueue {
                pending: r.set_entries(MIN_SLOT_KEY_BYTES, slot_key)?,
                after: r.option(slot_key)?,
            };
        }
        Ok(Self {
            assign,
            match_cursor,
            continuation,
            reverse_due,
            pipes,
            ..Self::default()
        })
    }
}

impl DonorCursor {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            company: r.option(slot_key)?,
            worker_offset: r.u32()?,
        })
    }
}

impl JobTiers {
    pub(crate) fn save_staged(
        sim: &Simulation,
        output: &mut crate::SlotBuffer,
    ) -> std::io::Result<()> {
        let tiers = sim.read::<Self>();
        Bincode::encode_writer(
            &JobTiersSave {
                pipes: tiers.pipes.saved(sim),
                tiers: &tiers,
            },
            output,
        )
    }

    /// Validate and restore the decoded checkpoint after validating its prototypes.
    pub(crate) fn restore_staged(&mut self, sim: &Simulation) -> std::io::Result<()> {
        self.pipes.restore(sim)
    }

    /// Whether the checkpoint comes from a city that ran the tiered matcher. Only
    /// such a city is validated and re-indexed on load; others stay on the legacy matcher.
    pub(crate) fn is_tiered_checkpoint(&self) -> bool {
        self.continuation.is_some() || !self.assign.is_empty() || self.match_cursor.is_some()
    }

    /// Index an empty city: companies register as they are created.
    pub(crate) fn activate(&mut self) {
        self.indexed = true;
        self.continuation.get_or_insert_with(Default::default);
    }

    fn rebuild_indexes(&mut self, sim: &Simulation) {
        self.rebuild(sim.world(), &sim.map());
        sim.write::<Market>()
            .rebuild_job_applicants(&sim.read::<Demography>());
    }

    pub(super) fn rebuild(&mut self, world: &World, map: &Map) {
        self.occupied.clear();
        self.slots.clear();
        self.utility_companies.clear();
        self.standard_companies.clear();
        self.priority_openings.iter_mut().for_each(BTreeSet::clear);
        self.openings_by_tier.iter_mut().for_each(BTreeSet::clear);
        self.utility_vacancies = UtilityVacancies {
            context: Some(UtilityVacancies::context(map)),
            ..UtilityVacancies::default()
        };
        for &assignment in self.assign.values() {
            self.occupied.entry(assignment.company).or_default()[assignment.tier as usize] += 1;
        }
        for (company, entity) in &world.companies {
            if let Some(building) = map.get(entity.comp.building) {
                self.set_company(company, entity, building, map);
            }
        }
        self.indexed = true;
        // Only a saved continuation marks a reloaded city as tiered, so an
        // indexed city must always carry one, even with no assignments yet.
        self.continuation.get_or_insert_with(Default::default);
    }

    fn set_company(
        &mut self,
        company: CompanyID,
        entity: &CompanyEnt,
        building: &Building,
        map: &Map,
    ) {
        self.slots.insert(company, slots_for(entity, building));
        self.index_openings(company, entity, map);
        match HiringPriority::for_company(entity.comp.proto) {
            HiringPriority::Power | HiringPriority::Water | HiringPriority::Sewage => {
                if building.is_orphaned() {
                    self.utility_companies.remove(&company);
                } else {
                    self.utility_companies.insert(company);
                }
            }
            HiringPriority::Standard => {
                self.standard_companies.insert(company);
            }
            _ => {}
        }
    }

    pub(super) fn refresh_utility_vacancies(
        &mut self,
        world: &World,
        map: &Map,
        work: &mut JobMatchWork,
    ) {
        let context = UtilityVacancies::context(map);
        if self.utility_vacancies.context == Some(context) {
            return;
        }
        self.utility_vacancies = UtilityVacancies {
            context: Some(context),
            ..UtilityVacancies::default()
        };
        // Grid membership can change on a road edit without changing any job slots.
        for priority in HiringPriority::UTILITY {
            let class = priority as usize;
            for &company in &self.priority_openings[class] {
                work.inspections += 1;
                if let Some(first) = world
                    .companies
                    .get(company)
                    .and_then(|entity| Self::vacancy_grid(entity, map))
                {
                    self.utility_vacancies.update(company, Some((class, first)));
                }
            }
        }
    }

    fn vacancy_grid(entity: &CompanyEnt, map: &Map) -> Option<BuildingID> {
        let building = map.get(entity.comp.building)?;
        if building.is_orphaned() {
            return None;
        }
        PipeMatching::network_first(map, building.id)
    }

    pub(super) fn index_openings(&mut self, company: CompanyID, entity: &CompanyEnt, map: &Map) {
        let offered = self.offered(company, entity);
        let priority = HiringPriority::for_company(entity.comp.proto);
        let grid = if priority <= HiringPriority::Sewage && offered[JobTier::Basic as usize] > 0 {
            Self::vacancy_grid(entity, map).map(|first| (priority as usize, first))
        } else {
            None
        };
        self.utility_vacancies.update(company, grid);
        if let Some(companies) = self.priority_openings.get_mut(priority as usize) {
            let wants_first_worker =
                matches!(priority, HiringPriority::Civic | HiringPriority::Freight);
            if offered[JobTier::Basic as usize] > 0
                && (!wants_first_worker
                    || (entity.workers.0.is_empty() && !self.reserved.contains_key(&company)))
            {
                companies.insert(company);
            } else {
                companies.remove(&company);
            }
        }
        for (index, open) in self.openings_by_tier.iter_mut().zip(offered) {
            if open > 0 {
                index.insert(company);
            } else {
                index.remove(&company);
            }
        }
    }

    pub(super) fn reserve(&mut self, human: HumanID, company: CompanyID, tier: JobTier) {
        assert!(!self.assign.contains_key(&human));
        assert!(self
            .matched
            .insert(human, JobAssign { company, tier })
            .is_none());
        self.reserved.entry(company).or_default()[tier as usize] += 1;
    }

    pub(super) fn offered(&self, company: CompanyID, entity: &CompanyEnt) -> [u32; 3] {
        let reserved = self.reserved.get(&company).copied().unwrap_or_default();
        let occupied = self.occupied.get(&company).copied().unwrap_or_default();
        let slots = self.slots.get(&company).copied().unwrap_or_default();
        let headroom = entity
            .comp
            .max_workers
            .saturating_sub(entity.workers.0.len() as u32)
            .saturating_sub(reserved.into_iter().sum());
        offered_slots(slots, occupied, reserved, headroom)
    }

    pub(super) fn assert_settled(&self, world: &World) {
        assert!(
            self.matched.is_empty() && self.reserved.is_empty(),
            "unsettled job matches"
        );
        #[cfg(debug_assertions)]
        {
            let mut workers = BTreeSet::new();
            for (company, entity) in &world.companies {
                let mut counts = [0; 3];
                for &human in &entity.workers.0 {
                    assert!(workers.insert(human));
                    let job = self.assign[&human];
                    assert_eq!(job.company, company);
                    counts[job.tier as usize] += 1;
                }
                assert_eq!(
                    self.occupied.get(&company).copied().unwrap_or_default(),
                    counts
                );
            }
            assert_eq!(workers.len(), self.assign.len());
        }
        let _ = world;
    }

    pub(crate) fn validate(&self, sim: &Simulation, demo: &Demography) -> Result<(), String> {
        if !self.matched.is_empty() || !self.reserved.is_empty() {
            return Err("unsettled job matches".into());
        }
        let mut roster = BTreeSet::new();
        let map = sim.map();
        let infos = sim.read::<crate::map_dynamic::BuildingInfos>();
        let market = sim.read::<Market>();
        let jobs = market
            .inner()
            .get(&prototypes::ItemID::new("job-opening"))
            .ok_or("missing job market")?;
        for (company, entity) in &sim.world().companies {
            if entity.comp.max_workers > i32::MAX as u32 {
                return Err(format!("invalid job capacity for {company:?}"));
            }
            let mut occupied = [0; 3];
            for &human in &entity.workers.0 {
                let eligible = self.assign.get(&human).is_some_and(|job| {
                    job.company == company
                        && (job.tier != JobTier::Professional || professional_enabled())
                        && demo
                            .lives
                            .get(&human)
                            .is_some_and(|life| life.edu >= MIN_EDU[job.tier as usize])
                });
                if !eligible || sim.world().humans.get(human).is_none() || !roster.insert(human) {
                    return Err(format!(
                        "invalid job assignment for rostered worker {human:?}"
                    ));
                }
                occupied[self.assign[&human].tier as usize] += 1;
            }
            if let Some(building) = super::market::open_employer(sim.world(), &map, &infos, company)
            {
                let headroom = entity
                    .comp
                    .max_workers
                    .saturating_sub(entity.workers.0.len() as u32);
                let offered =
                    offered_slots(slots_for(entity, building), occupied, [0; 3], headroom);
                let seller = SoulID::GoodsCompany(company);
                if !jobs.has_openings(seller, offered.into_iter().sum()) {
                    return Err(format!("invalid job market account for {company:?}"));
                }
            }
        }
        if roster.len() != self.assign.len() {
            return Err("job assignment without a matching roster entry".into());
        }
        Ok(())
    }
}

fn offered_slots(
    slots: [u32; 3],
    occupied: [u32; 3],
    reserved: [u32; 3],
    mut headroom: u32,
) -> [u32; 3] {
    let mut offered = [0; 3];
    for tier in JobTier::DESCENDING {
        let index = tier as usize;
        offered[index] = slots[index]
            .saturating_sub(occupied[index].saturating_add(reserved[index]))
            .min(headroom);
        headroom -= offered[index];
    }
    offered
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map_dynamic::accounting_site;
    use crate::SoulID;
    use geom::vec2;
    use prototypes::ItemID;

    #[test]
    fn p10_jobs_matching_continuation_roundtrips_with_legacy_prefix_compatibility() {
        use common::saveload::{Bincode, Encoder};
        use slotmapd::KeyData;

        let stock = JobTiers::default();
        let old_bytes = Bincode::encode(&(&stock.assign, stock.match_cursor)).unwrap();
        assert_eq!(Bincode::encode(&stock).unwrap(), old_bytes);
        assert_eq!(WireReader::decode::<JobTiers>(&old_bytes).unwrap(), stock);

        let company = CompanyID::from(KeyData::from_ffi(1 << 32 | 3));
        let human = HumanID::from(KeyData::from_ffi(1 << 32 | 7));
        let mut continuation = MatchContinuation::default();
        continuation.priority[HiringPriority::Water as usize] = Some(company);
        continuation.reverse[JobTier::Skilled as usize] = Some(company);
        continuation.forward_donor = DonorCursor {
            company: Some(company),
            worker_offset: 2,
        };
        continuation.applicant = Some(ApplicantSearch {
            company,
            minimum: JobTier::Skilled,
            x: 100.0_f32.to_bits(),
            y: 200.0_f32.to_bits(),
            book: 12,
            last: Some(human),
            best: Some(human),
        });
        let active = JobTiers {
            continuation: Some(continuation),
            ..JobTiers::default()
        };
        let bytes = Bincode::encode(&active).unwrap();
        assert_eq!(Bincode::decode::<JobTiers>(&bytes).unwrap(), active);
        assert_eq!(WireReader::decode::<JobTiers>(&bytes).unwrap(), active);
        for end in 0..bytes.len() {
            assert!(WireReader::decode::<JobTiers>(&bytes[..end]).is_err());
        }

        let building = BuildingID::from(KeyData::from_ffi(1 << 32 | 3));
        let mut extended = JobTiers {
            reverse_due: true,
            pipes: PipeMatching::from_checkpoint(BTreeMap::from([(
                building,
                PipeNetwork {
                    last: Some(building),
                    demand: 30.0_f64.to_bits(),
                    ..PipeNetwork::default()
                },
            )])),
            ..active
        };
        let bytes = Bincode::encode(&extended).unwrap();
        assert_eq!(Bincode::decode::<JobTiers>(&bytes).unwrap(), extended);
        assert_eq!(WireReader::decode::<JobTiers>(&bytes).unwrap(), extended);
        for end in 0..bytes.len() {
            assert!(WireReader::decode::<JobTiers>(&bytes[..end]).is_err());
        }

        extended.pipes.queue = PipeScanQueue {
            pending: BTreeSet::from([building]),
            after: Some(building),
        };
        let bytes = Bincode::encode(&extended).unwrap();
        assert_eq!(Bincode::decode::<JobTiers>(&bytes).unwrap(), extended);
        assert_eq!(WireReader::decode::<JobTiers>(&bytes).unwrap(), extended);
        for end in 0..bytes.len() {
            assert!(WireReader::decode::<JobTiers>(&bytes[..end]).is_err());
        }
    }

    #[test]
    fn p10_jobs_tier_slots_sum_to_max_workers() {
        for kind in [
            ZoneKind::Residential,
            ZoneKind::Industrial,
            ZoneKind::Commercial,
            ZoneKind::Office,
            ZoneKind::MixedUse,
        ] {
            for professional in [false, true] {
                for max in (0..256).chain([i32::MAX as u32, u32::MAX]) {
                    let slots = tier_slots(max, tier_split(kind, 1, professional));
                    assert_eq!(slots.into_iter().sum::<u32>(), max);
                    if !professional {
                        assert_eq!(slots[2], 0);
                    }
                }
            }
        }
    }

    #[test]
    fn p10_jobs_mixed_use_keeps_twelve_basic_slots() {
        let (ctx, building, company) = accounting_site(true);
        assert_eq!(
            slots_for(
                &ctx.g.world.companies[company],
                ctx.g.map().get(building).unwrap()
            ),
            [12, 0, 0]
        );
    }

    #[test]
    fn p10_jobs_sync_openings_is_idempotent_and_zero_removes_the_order() {
        let (ctx, _, company) = accounting_site(false);
        let mut market = ctx.g.write::<Market>();
        let seller = SoulID::GoodsCompany(company);
        let item = ItemID::new("job-opening");
        let door = vec2(20.0, 30.0);
        for offered in [3, 3, 0, 0, 2] {
            sync_openings(&mut market, company, door, offered);
            assert_eq!(market.capital(seller, item), offered as i32);
            assert_eq!(
                market.inner()[&item]
                    .sell_order(seller)
                    .map(|order| order.qty),
                (offered != 0).then_some(offered)
            );
        }
    }

    #[test]
    fn p10_jobs_tier_survives_match_to_settlement() {
        let mut tiers = JobTiers::default();
        let human = HumanID::default();
        let company = CompanyID::default();
        let job = JobAssign {
            company,
            tier: JobTier::Skilled,
        };
        tiers.reserve(human, company, JobTier::Skilled);
        on_hired(&mut tiers, company, human);
        assert_eq!(tiers.assign.get(&human), Some(&job));
        assert!(tiers.matched.is_empty());
        assert_eq!(tiers.occupied[&company], [0, 1, 0]);
        on_released(&mut tiers, human);
        assert!(tiers.assign.is_empty());
        assert!(!tiers.occupied.contains_key(&company));
    }
}
