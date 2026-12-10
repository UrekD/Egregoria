use crate::economy::balance::{periodic_tick, CITY_UPDATE_INTERVAL_TICKS};
use crate::economy::{Budget, ZoneDemand};
use crate::map::import::growable_shell::{self, housing_slots, job_slots, realized_floors};
pub use crate::map::import::growable_shell::{
    FrozenGrowableShell, GrowableForm, GrowableFormFit, ShellGeometry,
};
pub use crate::map::GrowableLotError;
use crate::map::{
    Building, BuildingID, BuildingKind, Density, GrowableBusinessState, GrowableDevelopment,
    GrowableSiteState, Lot, LotID, Map, PreparedGrowableAppearance, RoadID, SpatialMap, ZoneCell,
    ZoneGrid, ZoneKind, BUILDING_CENTER_BLOCK,
};
use crate::map_dynamic::{BuildingInfos, EnvGrid};
use crate::souls::{lifecycle, residence};
use crate::{GrowablePlan, Simulation};
use common::saveload::{Bincode, Encoder};
use common::FastMap;
use geom::{Vec2, AABB, OBB};
use ordered_float::OrderedFloat;
use prototypes::{
    BuildingGen, GrowableChainKey, GrowableCompanyPrototype, GrowableMassing, GrowableMassingStyle,
    GrowableZoneKind, ResidencePrototype, Tick,
};
use serde::{Deserialize, Serialize};
use std::collections::hash_map::Entry;
use std::io;

#[cfg(test)]
thread_local! {
    static SCORE_VISITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    static SEARCH_VISITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

pub(crate) const GROWTH_INTERVAL: u64 = CITY_UPDATE_INTERVAL_TICKS;
const COHORTS: u8 = 14;

#[derive(Default)]
pub(crate) struct GrowthCache {
    map_identity: u64,
    zones: FastMap<LotID, (u64, Option<ZoneCell>)>,
    distances: FastMap<LotID, (u64, CenterDistance)>,
    center_index: CenterIndex,
    forms: FastMap<LotID, CachedForm>,
    scoring: GrowthScoring,
    warm: GrowthWarm,
    pub(crate) pending_pass: bool,
    /// Forms built by the warm-up and by the pass, for tests.
    #[cfg(test)]
    pub(crate) warmed_forms: u64,
    #[cfg(test)]
    pub(crate) cold_forms: u64,
}

#[derive(Serialize, Deserialize)]
struct GrowthProgress {
    pending_pass: bool,
    indexed_blocks: Vec<u32>,
}

pub(crate) fn save_progress(sim: &Simulation, output: &mut crate::SlotBuffer) -> io::Result<()> {
    let map = sim.map();
    let cache = sim.read::<GrowthCache>();
    let indexed_blocks: Vec<_> = if cache.map_identity == map.identity() {
        map.spatial_map()
            .center_blocks()
            .filter(|&(id, block)| cache.center_index.chunk(id, block.revision).is_some())
            .map(|(id, _)| id)
            .collect()
    } else {
        Vec::new()
    };
    let zones = sim.read::<ZoneGrid>();
    let scoring = cache.scoring_snapshot(&map, &zones);
    if cache.pending_pass || !indexed_blocks.is_empty() || scoring.is_some() {
        Bincode::encode_writer(
            &GrowthProgress {
                pending_pass: cache.pending_pass,
                indexed_blocks,
            },
            &mut *output,
        )?;
        if let Some(scoring) = scoring {
            scoring.write(output)?;
        }
    }
    Ok(())
}

pub(crate) fn checkpoint_progress(
    sim: &Simulation,
    output: &mut crate::SlotBuffer,
) -> io::Result<()> {
    let map = sim.map();
    let zones = sim.read::<ZoneGrid>();
    let cache = sim.read::<GrowthCache>();
    let scoring = cache.scoring_snapshot(&map, &zones);
    if cache.pending_pass || scoring.is_some() {
        Bincode::encode_writer(&cache.pending_pass, &mut *output)?;
        if let Some(scoring) = scoring {
            scoring.write(output)?;
        }
    }
    Ok(())
}

pub(crate) fn load_progress(sim: &Simulation, mut bytes: &[u8]) -> io::Result<()> {
    if bytes.is_empty() {
        return Ok(());
    }
    let GrowthProgress {
        pending_pass,
        indexed_blocks,
    } = Bincode::decode_reader(&mut bytes)?;
    let map = sim.map();
    let zones = sim.read::<ZoneGrid>();
    let mut cache = sim.write::<GrowthCache>();
    cache.bind_map(&map);
    cache.pending_pass = pending_pass;
    // Block IDs survive reload. Rebuild only the trees that were current in
    // the snapshot, so the same number of warm ticks remains before growth.
    let mut indexed = indexed_blocks.into_iter().peekable();
    for (id, block) in map.spatial_map().center_blocks() {
        if indexed.next_if_eq(&id).is_some() {
            cache.center_index.index(id, block.revision, &block.points);
        }
    }
    if indexed.next().is_some() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid growth block list",
        ));
    }
    if !bytes.is_empty() {
        let mut scoring: GrowthScoring = Bincode::decode(bytes)?;
        let spatial = map.spatial_map();
        if pending_pass != scoring.quota.is_some()
            || scoring
                .quota
                .is_some_and(|quota| quota == [0; 4] || quota.into_iter().any(|q| q > 4))
            || (scoring.ready
                && (pending_pass
                    || scoring.search.pending()
                    || spatial.lots_after(scoring.after).next().is_some()))
            || scoring.after.is_some_and(|id| map.get(id).is_none())
            || scoring.candidates.iter().any(|candidate| {
                scoring.after.is_none_or(|after| candidate.lot > after)
                    || map.get(candidate.lot).is_none()
                    || !(candidate.distance >= 0.0)
                    || candidate.cohort != cohort(candidate.cell)
            })
            || scoring
                .candidates
                .windows(2)
                .any(|pair| pair[0].lot >= pair[1].lot)
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "invalid growth scoring progress",
            ));
        }
        if scoring.search.pending() {
            if spatial.lots_after(scoring.after).next().is_none()
                || !cache.center_index.sync(spatial)
                || !scoring.search.valid(&cache.center_index)
            {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "invalid growth search progress",
                ));
            }
        }
        scoring.revision = Some(scoring_revision(&map, &zones));
        cache.scoring = scoring;
    }
    Ok(())
}

/// The lots still to be looked at ahead of the next growth pass.
#[derive(Default)]
struct GrowthWarm {
    /// Lot revision, zone generation and center generation for this walk.
    key: Option<(u64, u64, u64)>,
    after: Option<LotID>,
    search: NearestSearch,
    done: bool,
}

#[derive(Default, Serialize, Deserialize)]
struct GrowthScoring {
    // Revisions are local to the loaded map. The save writer checks them
    // against the live map and the loader binds the cursor to its own values.
    #[serde(skip)]
    revision: Option<ScoringRevision>,
    quota: Option<[u8; 4]>,
    after: Option<LotID>,
    search: NearestSearch,
    candidates: Vec<GrowthCandidate>,
    ready: bool,
}

enum GrowthScoringSnapshot<'a> {
    Current(&'a GrowthScoring),
    Restart(Option<[u8; 4]>),
}

impl GrowthScoringSnapshot<'_> {
    fn write(self, output: &mut crate::SlotBuffer) -> io::Result<()> {
        match self {
            Self::Current(scoring) => Bincode::encode_writer(scoring, output),
            Self::Restart(quota) => Bincode::encode_writer(
                &GrowthScoring {
                    quota,
                    ..GrowthScoring::default()
                },
                output,
            ),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct ScoringRevision {
    lots: u64,
    zones: u64,
    centers: u64,
    grade: (u64, u64, u64),
    land: usize,
    buildings: u64,
    topology: u64,
}

fn scoring_revision(map: &Map, zones: &ZoneGrid) -> ScoringRevision {
    ScoringRevision {
        lots: map.lots_revision(),
        zones: zones.generation(),
        centers: map.spatial_map().center_revision(),
        grade: growable_shell::grade_revision(map),
        land: map.land_ownership().revision(),
        buildings: map.buildings_revision(),
        topology: map.walking_topology_generation,
    }
}

impl GrowthScoring {
    fn reset(&mut self, revision: Option<ScoringRevision>) {
        self.revision = revision;
        self.after = None;
        self.search.reset();
        self.candidates.clear();
        self.ready = false;
    }
}

impl GrowthCache {
    fn scoring_snapshot<'a>(
        &'a self,
        map: &Map,
        zones: &ZoneGrid,
    ) -> Option<GrowthScoringSnapshot<'a>> {
        let scoring = &self.scoring;
        if scoring.revision.is_some()
            && self.map_identity == map.identity()
            && scoring.revision == Some(scoring_revision(map, zones))
        {
            return Some(GrowthScoringSnapshot::Current(scoring));
        }
        // An edit already invalidated this ranking. The live pass and the
        // reload both start from the first lot, with the original quota.
        (self.pending_pass && scoring.quota.is_some())
            .then(|| GrowthScoringSnapshot::Restart(scoring.quota))
    }

    fn bind_map(&mut self, map: &Map) {
        if self.map_identity != map.identity() {
            self.map_identity = map.identity();
            self.zones.clear();
            self.distances.clear();
            self.forms.clear();
            self.center_index = CenterIndex::default();
            self.warm = GrowthWarm::default();
            self.scoring.reset(None);
        }
    }
}

fn cached_for_generation<T: Copy>(
    entry: Entry<'_, LotID, (u64, T)>,
    generation: u64,
    compute: impl FnOnce() -> T,
) -> (T, bool) {
    let (cached_generation, value) = match entry {
        Entry::Occupied(entry) => entry.into_mut(),
        Entry::Vacant(entry) => return (entry.insert((generation, compute())).1, true),
    };
    if *cached_generation == generation {
        return (*value, false);
    }
    *value = compute();
    *cached_generation = generation;
    (*value, true)
}

struct CachedForm {
    zone: ZoneCell,
    frontage: RoadID,
    style: GrowableMassingStyle,
    revision: (u64, u64, u64),
    nodes: Vec<u32>,
    fit: Result<GrowableFormFit, GrowableLotError>,
}

impl CachedForm {
    fn for_site(
        entry: Entry<'_, LotID, Self>,
        map: &Map,
        site: GrowableSite,
        profile: GrowableMassing,
        revision: (u64, u64, u64),
    ) -> (Result<GrowableFormFit, GrowableLotError>, bool) {
        match entry {
            Entry::Occupied(mut form) => form.get_mut().check(map, site, profile, revision),
            Entry::Vacant(form) => (
                form.insert(Self::new(map, site, profile, revision)).fit,
                true,
            ),
        }
    }

    fn new(
        map: &Map,
        site: GrowableSite,
        profile: GrowableMassing,
        revision: (u64, u64, u64),
    ) -> Self {
        Self {
            zone: site.zone,
            frontage: site.frontage,
            style: profile.style,
            revision,
            nodes: growable_shell::grade_nodes(map.environment(), site.shape).collect(),
            fit: initial_form(map, site, profile, 0),
        }
    }

    fn check(
        &mut self,
        map: &Map,
        site: GrowableSite,
        profile: GrowableMassing,
        revision: (u64, u64, u64),
    ) -> (Result<GrowableFormFit, GrowableLotError>, bool) {
        let mut rebuilt = false;
        if (self.zone, self.frontage, self.style) != (site.zone, site.frontage, profile.style) {
            *self = Self::new(map, site, profile, revision);
            rebuilt = true;
        } else if self.revision != revision {
            self.revision = revision;
            let nodes = growable_shell::grade_nodes(map.environment(), site.shape);
            if !nodes.eq(self.nodes.iter().copied()) {
                self.nodes.clear();
                self.nodes
                    .extend(growable_shell::grade_nodes(map.environment(), site.shape));
                self.fit = initial_form(map, site, profile, 0);
                rebuilt = true;
            }
        }
        (self.fit, rebuilt)
    }
}

#[derive(Serialize, Deserialize)]
struct GrowthCandidate {
    cohort: u8,
    distance: f32,
    lot: LotID,
    cell: ZoneCell,
}

pub(crate) const fn due(tick: u64) -> bool {
    tick >= GROWTH_INTERVAL && tick % GROWTH_INTERVAL == 0
}

pub fn growth_update(sim: &mut Simulation) {
    let tick = periodic_tick(&sim.read::<Budget>(), Tick(sim.get_tick()));
    let scheduled = due(tick);
    if !scheduled && !sim.read::<GrowthCache>().pending_pass {
        warm_growth_caches(sim);
        return;
    }
    profiling::scope!("souls::growth_pass");
    if scheduled {
        sim.zone_grid_mut().advance_growth_cohort();
        settle_orphaned_sites(sim);
    }

    let (cursor, quota, mut candidates) = {
        let map = sim.map();
        let zones = sim.read::<ZoneGrid>();
        let mut cache = sim.write::<GrowthCache>();
        cache.bind_map(&map);
        let mut scoring = std::mem::take(&mut cache.scoring);
        if scheduled && cache.pending_pass {
            scoring.reset(None);
            scoring.quota = None;
        }
        // Older pending snapshots have no captured quota. A save from before
        // staggering can also reach the first growth phase without a sample.
        let quota = scoring.quota.or_else(|| {
            let demand = sim.read::<ZoneDemand>();
            demand.has_sample().then(|| sector_quotas(&demand))
        });
        cache.pending_pass = false;
        let Some(quota) = quota.filter(|quota| *quota != [0; 4]) else {
            cache.scoring = scoring;
            return;
        };
        scoring.quota = Some(quota);
        if zones.cells().is_empty() || map.lots().is_empty() {
            scoring.reset(None);
            scoring.quota = None;
            cache.scoring = scoring;
            return;
        }

        let revision = scoring_revision(&map, &zones);
        if scoring.revision != Some(revision) {
            scoring.reset(Some(revision));
        }
        if scheduled {
            // A lot's shape is immutable for its ID, even when frontage changes.
            cache.zones.retain(|&id, _| map.get(id).is_some());
            cache.distances.retain(|&id, _| map.get(id).is_some());
            cache.forms.retain(|&id, _| map.get(id).is_some());
        }
        // Rank all lots against one live set of centers before spending quota.
        if !scoring.ready
            && (!cache.center_index.sync(map.spatial_map())
                || !cache.score_lots(&map, &zones, &mut scoring, quota))
        {
            cache.pending_pass = true;
            cache.scoring = scoring;
            return;
        }
        let candidates = std::mem::take(&mut scoring.candidates);
        scoring.reset(None);
        scoring.quota = None;
        cache.scoring = scoring;
        let cursor = (zones.growth_cohort() + COHORTS - 1) % COHORTS;
        (cursor, quota, candidates)
    };
    place_ranked_lots(sim, cursor, quota, &mut candidates);
    sim.write::<GrowthCache>().scoring.candidates = candidates;
}

fn settle_orphaned_sites(sim: &mut Simulation) {
    let mut orphaned_companies = Vec::new();
    let mut orphaned_homes = Vec::new();
    let mut orphaned_profiled = Vec::new();
    {
        let map = sim.map();
        for (id, building) in map.buildings().iter() {
            if !building.is_orphaned() || map.lot_origin(id).is_none() {
                continue;
            }
            if building.development().is_some() {
                orphaned_profiled.push(id);
                orphaned_homes.push((id, building.door_pos));
                continue;
            }
            match building.kind {
                BuildingKind::House => orphaned_homes.push((id, building.door_pos)),
                BuildingKind::GoodsCompany(_) => orphaned_companies.push(id),
                _ => {}
            }
        }
    }
    orphaned_profiled.sort_unstable();
    for id in orphaned_profiled {
        lifecycle::mark_site_abandoned(sim, id);
    }
    residence::abandon_orphaned_growables(sim, orphaned_homes);
    orphaned_companies.sort_unstable();
    for id in orphaned_companies {
        remove_growable(sim, id);
    }
}

/// Cache entries rebuilt per tick ahead of a growth pass.
const WARM_LOTS_PER_TICK: usize = 32;
/// Lots looked at per tick, cached or not.
const WARM_VISITS_PER_TICK: usize = 2048;
/// Scale the warm-up budget when a large city cannot be covered in this many ticks.
const WARM_PASS_TICKS: usize = 256;
/// A scoring tick can inspect up to eight warm batches of zoned parcels.
const SCORE_LOTS_PER_TICK: usize = 8 * WARM_LOTS_PER_TICK;
/// Meter both block bounds and building points. Scale the allowance by two
/// point blocks per lot in a city's warm-up batch so search can keep up with
/// the lot walk, including after a large city's scheduled placements.
fn search_budget(lots: usize) -> usize {
    let visits_per_lot = 2 * BUILDING_CENTER_BLOCK as usize;
    WARM_VISITS_PER_TICK.max(visits_per_lot * lots.div_ceil(WARM_PASS_TICKS))
}

/// Fills the caches the growth pass reads, a few lots per tick, so that the
/// pass finds them filled instead of building them for every lot at once. The
/// pass checks every cached value against the lot and the map when it uses it,
/// and builds what is missing, so what is filled here changes nothing it decides.
fn warm_growth_caches(sim: &Simulation) {
    let resources = &sim.resources;
    let map = resources.read::<Map>();
    let zones = resources.read::<ZoneGrid>();
    if zones.cells().is_empty() {
        return;
    }
    let mut cache = resources.write::<GrowthCache>();
    cache.bind_map(&map);
    let spatial = map.spatial_map();
    if !cache.center_index.sync(spatial) {
        return;
    }
    // When the lot walk itself needs several ticks, prepare the ranking
    // ahead of the scheduled phase. Demand still controls placement then.
    if map.lots().len() > WARM_VISITS_PER_TICK {
        let revision = scoring_revision(&map, &zones);
        if cache.scoring.revision != Some(revision) {
            cache.scoring.reset(Some(revision));
        }
        if !cache.scoring.ready {
            let mut scoring = std::mem::take(&mut cache.scoring);
            scoring.ready = cache.score_lots(&map, &zones, &mut scoring, [4; 4]);
            cache.scoring = scoring;
        }
        return;
    }
    let key = (
        map.lots_revision(),
        zones.generation(),
        spatial.center_revision(),
    );
    if cache.warm.key != Some(key) {
        cache.warm = GrowthWarm {
            key: Some(key),
            ..GrowthWarm::default()
        };
    }
    if cache.warm.done {
        return;
    }
    let budget = WARM_LOTS_PER_TICK.max(map.lots().len().div_ceil(WARM_PASS_TICKS));
    let revision = growable_shell::grade_revision(&map);
    let GrowthCache {
        zones: lot_zones,
        forms,
        distances,
        center_index,
        warm,
        #[cfg(test)]
        warmed_forms,
        ..
    } = &mut *cache;
    let mut lots = map.spatial_map().lots_after(warm.after);
    let (mut built, mut visited) = (0, 0);
    let mut search_remaining = search_budget(map.lots().len());
    while built < budget && visited < WARM_VISITS_PER_TICK {
        let Some(id) = lots.next() else {
            warm.done = true;
            break;
        };
        visited += 1;
        let lot = &map.lots()[id];
        let (cell, voted) = cached_for_generation(lot_zones.entry(id), zones.generation(), || {
            zones.lot_zone(&lot.shape)
        });
        built += usize::from(voted);
        let Some(cell) = cell else {
            warm.after = Some(id);
            continue;
        };
        let form = forms.entry(id);
        let needs_form = match &form {
            Entry::Vacant(_) => true,
            Entry::Occupied(form) => (form.get().zone, form.get().frontage) != (cell, lot.parent),
        };
        if needs_form {
            if let Ok(site) = check_site(&map, lot, cell) {
                if let Some(profile) = site.profile {
                    let (_, rebuilt) = CachedForm::for_site(form, &map, site, profile, revision);
                    built += usize::from(rebuilt);
                    #[cfg(test)]
                    {
                        *warmed_forms += u64::from(rebuilt);
                    }
                }
            }
        }
        let Some((_, measured)) = center_index.distance(
            spatial,
            distances.entry(id),
            lot.shape.center(),
            &mut warm.search,
            &mut search_remaining,
        ) else {
            break;
        };
        built += usize::from(measured);
        warm.after = Some(id);
    }
}

impl GrowthCache {
    fn score_lots(
        &mut self,
        map: &Map,
        zones: &ZoneGrid,
        scoring: &mut GrowthScoring,
        quota: [u8; 4],
    ) -> bool {
        let spatial = map.spatial_map();
        let scale = map.lots().len().div_ceil(WARM_PASS_TICKS);
        let visit_budget = WARM_VISITS_PER_TICK.max(scale);
        let mut scores_remaining = SCORE_LOTS_PER_TICK.max(scale);
        let mut search_remaining = search_budget(map.lots().len());
        let grade = growable_shell::grade_revision(map);
        let mut lots = spatial.lots_after(scoring.after);
        for id in lots.by_ref().take(visit_budget) {
            let lot = &map.lots()[id];
            let (cell, _) = cached_for_generation(self.zones.entry(id), zones.generation(), || {
                zones.lot_zone(&lot.shape)
            });
            if let Some(cell) = cell {
                if scores_remaining == 0 {
                    return false;
                }
                scores_remaining -= 1;
                #[cfg(test)]
                SCORE_VISITS.with(|visits| visits.set(visits.get() + 1));
                if !self.score_lot(map, lot, cell, quota, grade, scoring, &mut search_remaining) {
                    return false;
                }
            }
            scoring.after = Some(id);
        }
        lots.next().is_none()
    }

    fn score_lot(
        &mut self,
        map: &Map,
        lot: &Lot,
        cell: ZoneCell,
        quota: [u8; 4],
        grade: (u64, u64, u64),
        scoring: &mut GrowthScoring,
        search_remaining: &mut usize,
    ) -> bool {
        if !scoring.search.pending() {
            if growth_cost(cell)
                .iter()
                .zip(quota)
                .any(|(&cost, credits)| cost > 0 && credits == 0)
            {
                return true;
            }
            let Ok(site) = check_site(map, lot, cell) else {
                return true;
            };
            if let Some(profile) = site.profile {
                let (fit, _rebuilt) =
                    CachedForm::for_site(self.forms.entry(lot.id), map, site, profile, grade);
                #[cfg(test)]
                {
                    self.cold_forms += u64::from(_rebuilt);
                }
                if fit.is_err() {
                    return true;
                }
            }
        }
        let Some((distance, _)) = self.center_index.distance(
            map.spatial_map(),
            self.distances.entry(lot.id),
            lot.shape.center(),
            &mut scoring.search,
            search_remaining,
        ) else {
            return false;
        };
        scoring.candidates.push(GrowthCandidate {
            cohort: cohort(cell),
            distance,
            lot: lot.id,
            cell,
        });
        true
    }
}

fn place_ranked_lots(
    sim: &mut Simulation,
    cursor: u8,
    quota: [u8; 4],
    candidates: &mut Vec<GrowthCandidate>,
) {
    arbitrate(candidates, cursor, quota, |lot, cell| {
        let live_vote = {
            let map = sim.map();
            map.get(lot)
                .and_then(|lot| sim.read::<ZoneGrid>().lot_zone(&lot.shape))
        };
        live_vote == Some(cell) && sim.place_zoned_growable(lot, cell).is_ok()
    });
}

fn sector_quotas(demand: &ZoneDemand) -> [u8; 4] {
    ZoneKind::TAXABLE.map(|zone| {
        let score = demand.values.get(&zone).copied().unwrap_or_default();
        if score.is_finite() && score > 5.0 {
            (score / 20.0).ceil().min(4.0) as u8
        } else {
            0
        }
    })
}

fn cohort(cell: ZoneCell) -> u8 {
    let ordinal = cell.kind.ordinal() * 3 + cell.density.ordinal();
    ordinal - u8::from(cell.kind == ZoneKind::MixedUse)
}

fn growth_cost(cell: ZoneCell) -> [u8; 4] {
    let mut cost = [0; 4];
    let housing = match cell.density {
        Density::Low => 1,
        Density::Medium => 2,
        Density::High => 4,
    };
    match cell.kind {
        ZoneKind::MixedUse => {
            cost[0] = housing;
            cost[1] = 1;
        }
        ZoneKind::Residential => cost[0] = housing,
        workplace => {
            cost[usize::from(workplace.ordinal())] = 1 + u8::from(cell.density == Density::High)
        }
    }
    cost
}

fn arbitrate(
    candidates: &mut Vec<GrowthCandidate>,
    cursor: u8,
    quota: [u8; 4],
    mut commit: impl FnMut(LotID, ZoneCell) -> bool,
) {
    candidates.sort_unstable_by_key(|candidate| {
        let priority = (candidate.cohort + COHORTS - cursor) % COHORTS;
        (priority, OrderedFloat(candidate.distance), candidate.lot)
    });
    let mut remaining = quota;
    let mut mixed_placed = false;
    for GrowthCandidate { lot, cell, .. } in candidates.drain(..) {
        let mixed = cell.kind == ZoneKind::MixedUse;
        if mixed && mixed_placed {
            continue;
        }
        let cost = growth_cost(cell);
        let funded = cost
            .iter()
            .zip(remaining)
            .zip(quota)
            .all(|((&cost, left), initial)| cost <= left || (left > 0 && left == initial));
        if funded && commit(lot, cell) {
            for (left, cost) in remaining.iter_mut().zip(cost) {
                *left = left.saturating_sub(cost);
            }
            mixed_placed |= mixed;
        }
    }
}

type Center = (BuildingID, Vec2);

#[derive(Clone, Copy)]
struct CenterDistance {
    value: f32,
    visits: usize,
}

#[derive(Default)]
struct CenterIndex {
    chunks: Vec<Option<CenterChunk>>,
    bounds: Vec<CenterBounds>,
    checked_revision: Option<u64>,
}

struct CenterChunk {
    revision: u64,
    tree: Vec<Center>,
}

struct CenterBounds {
    bounds: AABB,
    kind: BoundsKind,
}

enum BoundsKind {
    Block(u32),
    Split { right: usize, axis: u8, split: f32 },
}

impl CenterIndex {
    fn chunk(&self, id: u32, revision: u64) -> Option<&CenterChunk> {
        self.chunks
            .get(id as usize)
            .and_then(Option::as_ref)
            .filter(|chunk| chunk.revision == revision)
    }

    fn index(&mut self, id: u32, revision: u64, points: &[Center]) {
        let slot = id as usize;
        if slot >= self.chunks.len() {
            self.chunks.resize_with(slot + 1, || None);
        }
        let mut tree = points.to_vec();
        index_building_centers(&mut tree, 0);
        self.chunks[slot] = Some(CenterChunk { revision, tree });
    }

    /// Build a few trees per tick. Building edits only invalidate their own
    /// blocks, so checking current block metadata spends no tree work.
    fn sync(&mut self, spatial: &SpatialMap) -> bool {
        let revision = Some(spatial.center_revision());
        if self.checked_revision == revision {
            return true;
        }
        let mut remaining = spatial.center_block_count().div_ceil(WARM_PASS_TICKS);
        for (id, block) in spatial.center_blocks() {
            if self.chunk(id, block.revision).is_none() {
                if remaining == 0 {
                    return false;
                }
                self.index(id, block.revision, &block.points);
                remaining -= 1;
            }
        }
        // Stable median tie breaks reproduce node indices when a snapshot
        // rebuilds the hierarchy from its live block bounds.
        self.bounds.clear();
        let mut blocks: Vec<_> = spatial
            .center_blocks()
            .map(|(id, block)| (id, block.bounds))
            .collect();
        if !blocks.is_empty() {
            index_center_bounds(&mut self.bounds, &mut blocks);
        }
        self.checked_revision = revision;
        true
    }

    fn distance(
        &self,
        spatial: &SpatialMap,
        entry: Entry<'_, LotID, (u64, CenterDistance)>,
        target: Vec2,
        search: &mut NearestSearch,
        remaining: &mut usize,
    ) -> Option<(f32, bool)> {
        let revision = spatial.center_revision();
        debug_assert_eq!(self.checked_revision, Some(revision));
        // Charge cached queries the same as cold queries so the tick where
        // arbitration happens does not depend on derived caches surviving load.
        if !search.pending() {
            if let Entry::Occupied(entry) = &entry {
                let (generation, distance) = *entry.get();
                if generation == revision && distance.visits <= *remaining {
                    *remaining -= distance.visits;
                    return Some((distance.value, false));
                }
            }
            if !self.bounds.is_empty() {
                search.stack.push(CenterVisit::Bounds(0));
            }
        }
        let distance = search.advance(self, target, remaining)?;
        search.reset();
        match entry {
            Entry::Occupied(mut entry) => {
                entry.insert((revision, distance));
            }
            Entry::Vacant(entry) => {
                entry.insert((revision, distance));
            }
        }
        Some((distance.value, true))
    }
}

/// A balanced AABB hierarchy over blocks, with a k-d tree in each leaf.
fn index_center_bounds(nodes: &mut Vec<CenterBounds>, blocks: &mut [(u32, AABB)]) {
    let bounds = blocks
        .iter()
        .map(|&(_, bounds)| bounds)
        .reduce(AABB::union)
        .unwrap();
    let index = nodes.len();
    nodes.push(CenterBounds {
        bounds,
        kind: BoundsKind::Block(blocks[0].0),
    });
    if blocks.len() == 1 {
        return;
    }
    let size = bounds.size();
    let axis = u8::from(size.y > size.x);
    let middle = blocks.len() / 2;
    let (_, &mut (_, middle_bounds), _) = blocks
        .select_nth_unstable_by_key(middle, |&(id, bounds)| {
            (OrderedFloat(coordinate(bounds.center(), axis)), id)
        });
    let (left, right) = blocks.split_at_mut(middle);
    index_center_bounds(nodes, left);
    let right_index = nodes.len();
    index_center_bounds(nodes, right);
    nodes[index].kind = BoundsKind::Split {
        right: right_index,
        axis,
        split: coordinate(middle_bounds.center(), axis),
    };
}

/// Lay out a balanced k-d tree in place using stable tie ordering at each median.
fn index_building_centers(centers: &mut [Center], axis: u8) {
    if centers.len() > 1 {
        let (left, _, right) = centers
            .select_nth_unstable_by_key(centers.len() / 2, |&(id, pos)| {
                (OrderedFloat(coordinate(pos, axis)), id)
            });
        index_building_centers(left, axis ^ 1);
        index_building_centers(right, axis ^ 1);
    }
}

fn coordinate(point: Vec2, axis: u8) -> f32 {
    if axis == 0 {
        point.x
    } else {
        point.y
    }
}

#[derive(Clone, Copy, Serialize, Deserialize)]
enum CenterVisit {
    Bounds(usize),
    Points {
        block: u32,
        start: u16,
        len: u16,
        axis: u8,
        cutoff: f32,
    },
}

#[derive(Serialize, Deserialize)]
struct NearestSearch {
    stack: Vec<CenterVisit>,
    best: f32,
    visits: usize,
}

impl Default for NearestSearch {
    fn default() -> Self {
        Self {
            stack: Vec::new(),
            best: f32::INFINITY,
            visits: 0,
        }
    }
}

impl NearestSearch {
    fn pending(&self) -> bool {
        !self.stack.is_empty()
    }

    fn reset(&mut self) {
        self.stack.clear();
        self.best = f32::INFINITY;
        self.visits = 0;
    }

    fn valid(&self, index: &CenterIndex) -> bool {
        self.best >= 0.0
            && !self.stack.is_empty()
            && self.stack.iter().all(|&visit| match visit {
                CenterVisit::Bounds(node) => node < index.bounds.len(),
                CenterVisit::Points {
                    block,
                    start,
                    len,
                    axis,
                    cutoff,
                } => {
                    cutoff >= 0.0
                        && axis < 2
                        && len > 0
                        && index
                            .chunks
                            .get(block as usize)
                            .and_then(Option::as_ref)
                            .is_some_and(|chunk| {
                                usize::from(start) + usize::from(len) <= chunk.tree.len()
                            })
                }
            })
    }

    fn advance(
        &mut self,
        index: &CenterIndex,
        target: Vec2,
        remaining: &mut usize,
    ) -> Option<CenterDistance> {
        while let Some(&next) = self.stack.last() {
            if *remaining == 0 {
                return None;
            }
            self.stack.pop();
            *remaining -= 1;
            self.visits += 1;
            #[cfg(test)]
            SEARCH_VISITS.with(|visits| visits.set(visits.get() + 1));
            match next {
                CenterVisit::Bounds(node) => self.visit_bounds(index, node, target),
                CenterVisit::Points {
                    block,
                    start,
                    len,
                    axis,
                    cutoff,
                } => {
                    if cutoff < self.best {
                        self.visit_points(index, block, start, len, axis, target);
                    }
                }
            }
        }
        Some(CenterDistance {
            value: self.best,
            visits: self.visits,
        })
    }

    fn visit_bounds(&mut self, index: &CenterIndex, node: usize, target: Vec2) {
        let CenterBounds { bounds, kind } = &index.bounds[node];
        let delta = (bounds.ll - target).max(target - bounds.ur).max(Vec2::ZERO);
        if delta.mag2() >= self.best {
            return;
        }
        match *kind {
            BoundsKind::Block(block) => {
                let len = index.chunks[block as usize].as_ref().unwrap().tree.len() as u16;
                self.stack.push(CenterVisit::Points {
                    block,
                    start: 0,
                    len,
                    axis: 0,
                    cutoff: 0.0,
                });
            }
            BoundsKind::Split { right, axis, split } => {
                let left = node + 1;
                let (near, far) = if coordinate(target, axis) < split {
                    (left, right)
                } else {
                    (right, left)
                };
                self.stack.push(CenterVisit::Bounds(far));
                self.stack.push(CenterVisit::Bounds(near));
            }
        }
    }

    fn visit_points(
        &mut self,
        index: &CenterIndex,
        block: u32,
        start: u16,
        len: u16,
        axis: u8,
        target: Vec2,
    ) {
        let chunk = index.chunks[block as usize].as_ref().unwrap();
        let middle = start + len / 2;
        let center = chunk.tree[usize::from(middle)].1;
        self.best = self.best.min(center.distance2(target));
        let delta = coordinate(target, axis) - coordinate(center, axis);
        let left = (start, middle - start);
        let right = (middle + 1, start + len - middle - 1);
        let (near, far) = if delta < 0.0 {
            (left, right)
        } else {
            (right, left)
        };
        let axis = axis ^ 1;
        let cutoff = delta * delta;
        if far.1 > 0 && cutoff < self.best {
            self.stack.push(CenterVisit::Points {
                block,
                start: far.0,
                len: far.1,
                axis,
                cutoff,
            });
        }
        if near.1 > 0 && self.best > 0.0 {
            self.stack.push(CenterVisit::Points {
                block,
                start: near.0,
                len: near.1,
                axis,
                cutoff: 0.0,
            });
        }
    }
}

/// Resolved roles and frontage for an existing lot.
#[non_exhaustive]
#[derive(Clone, Copy, Debug)]
pub struct GrowableSite {
    pub lot: LotID,
    pub shape: OBB,
    pub frontage: RoadID,
    pub zone: ZoneCell,
    pub kind: BuildingKind,
    pub home: Option<&'static ResidencePrototype>,
    pub company: Option<&'static GrowableCompanyPrototype>,
    pub generator: BuildingGen,
    profile: Option<GrowableMassing>,
    initial_form: Option<GrowableFormFit>,
}

impl GrowableSite {
    /// Guaranteed feasible profiled form at the base value band.
    pub fn initial_form(&self) -> Option<GrowableFormFit> {
        self.initial_form
    }
}

pub fn growable_for_lot(
    map: &Map,
    lot: &Lot,
    cell: ZoneCell,
) -> Option<(BuildingKind, Option<&'static ResidencePrototype>)> {
    if cell.kind == ZoneKind::MixedUse {
        return None;
    }
    let site = check_growable_lot(map, lot, cell).ok()?;
    Some((site.kind, site.home))
}

/// Resolve the level-one roles and check the reserved parcel against live frontage and water.
pub fn check_growable_lot(
    map: &Map,
    lot: &Lot,
    zone: ZoneCell,
) -> Result<GrowableSite, GrowableLotError> {
    with_initial_form(map, check_site(map, lot, zone)?)
}

fn with_initial_form(map: &Map, mut site: GrowableSite) -> Result<GrowableSite, GrowableLotError> {
    if let Some(profile) = site.profile {
        site.initial_form = Some(initial_form(map, site, profile, 0)?);
    }
    Ok(site)
}

fn check_site(map: &Map, lot: &Lot, zone: ZoneCell) -> Result<GrowableSite, GrowableLotError> {
    if !zone.kind.supports_density(zone.density) {
        return Err(GrowableLotError::UnsupportedDensity);
    }
    if map.get(lot.parent).is_none() {
        return Err(GrowableLotError::MissingRoad);
    }
    check_site_footprint(map, lot, growable_that_fits(lot, zone)?)
}

fn check_site_footprint(
    map: &Map,
    lot: &Lot,
    site: GrowableSite,
) -> Result<GrowableSite, GrowableLotError> {
    lot.check_growable_footprint(map, site.generator)?;
    if let Some(home) = site.home.filter(|_| site.company.is_some()) {
        if !Building::valid_footprint(&lot.shape, home.base.bgen) {
            return Err(GrowableLotError::Obstructed);
        }
    }
    Ok(site)
}

fn growable_that_fits(lot: &Lot, zone: ZoneCell) -> Result<GrowableSite, GrowableLotError> {
    check_dimensions(resolve_site(lot, zone, None)?)
}

fn resolve_site(
    lot: &Lot,
    zone: ZoneCell,
    requested_kind: Option<BuildingKind>,
) -> Result<GrowableSite, GrowableLotError> {
    let registry = prototypes::prototypes();
    let (home, company) = match zone.kind {
        ZoneKind::Residential => (
            Some(
                if requested_kind == Some(BuildingKind::House) {
                    residence::legacy_prototype(zone.density, 1)
                } else {
                    residence::prototype(zone.density, 1)
                }
                .ok_or(GrowableLotError::MissingPrototype)?,
            ),
            None,
        ),
        ZoneKind::MixedUse => {
            let pair = registry
                .mixed_use_pair(zone.density)
                .ok_or(GrowableLotError::MissingPrototype)?;
            (Some(pair.home), Some(pair.shop))
        }
        pure => {
            let key = GrowableChainKey {
                zone_kind: GrowableZoneKind::Pure(pure),
                density: zone.density,
                level: 1,
            };
            let company = if let Some(requested) = requested_kind {
                requested
                    .as_goods_company()
                    .and_then(|id| {
                        prototypes::try_prototype(prototypes::GrowableCompanyID::from(id))
                    })
                    .filter(|proto| proto.growable && proto.chain_key() == key)
            } else {
                registry.growable_company_for_chain(key).or_else(|| {
                    GrowableCompanyPrototype::iter().find(|proto| {
                        proto.growable && proto.massing.is_none() && proto.chain_key() == key
                    })
                })
            }
            .ok_or(GrowableLotError::MissingPrototype)?;
            (None, Some(company))
        }
    };
    let home_generator = home.map_or(BuildingGen::House, |proto| proto.base.bgen);
    let (kind, generator) = company.map_or((BuildingKind::House, home_generator), |proto| {
        (BuildingKind::GoodsCompany(proto.base.id), proto.base.bgen)
    });

    if requested_kind.is_some_and(|requested| requested != kind) {
        return Err(GrowableLotError::MissingPrototype);
    }
    Ok(GrowableSite {
        lot: lot.id,
        shape: lot.shape,
        frontage: lot.parent,
        zone,
        kind,
        home,
        company,
        generator,
        profile: home
            .and_then(|home| home.massing)
            .or_else(|| company.and_then(|firm| firm.massing)),
        initial_form: None,
    })
}

fn check_dimensions(site: GrowableSite) -> Result<GrowableSite, GrowableLotError> {
    let fits = |minimum, profile| parcel_fits(site.shape, minimum, profile);
    if site
        .home
        .is_some_and(|proto| !fits(proto.lot_size_min, proto.massing))
        || site
            .company
            .is_some_and(|proto| !fits(proto.lot_size_min, proto.massing))
    {
        return Err(GrowableLotError::TooSmall);
    }
    Ok(site)
}

fn parcel_fits(shape: OBB, minimum: f32, profile: Option<GrowableMassing>) -> bool {
    let [frontage, depth_axis] = shape.axis();
    let (width, depth) = (frontage.mag(), depth_axis.mag());
    let area = frontage.cross(depth_axis).abs();
    // Stored corners have already been rounded by the stock parcel builder.
    // Bound that error in world coordinates, keeping the actual axes for fit.
    let coordinate = shape.corners.iter().fold(1.0_f32, |maximum, point| {
        maximum.max(point.x.abs()).max(point.y.abs())
    });
    let axis_epsilon = 2.0 * f32::EPSILON * coordinate;
    let area_epsilon = axis_epsilon * (width + depth + axis_epsilon);
    area + area_epsilon >= minimum
        && profile.is_none_or(|profile| {
            let axis_range = 0.1..=f32::from(u16::MAX) / 10.0;
            axis_range.contains(&width)
                && axis_range.contains(&depth)
                && width + axis_epsilon >= profile.min_plot_width_m
                && depth + axis_epsilon >= profile.min_plot_depth_m
        })
}

fn initial_form(
    map: &Map,
    site: GrowableSite,
    profile: GrowableMassing,
    band: u8,
) -> Result<GrowableFormFit, GrowableLotError> {
    GrowableFormFit::check(
        map.environment(),
        site.shape,
        site.zone,
        profile.style,
        band,
    )
    .ok_or(GrowableLotError::InfeasibleGrade)
}

pub(crate) fn plan_growable(
    sim: &Simulation,
    lot: LotID,
    zone: ZoneCell,
) -> Result<GrowablePlan, GrowableLotError> {
    if !zone.kind.supports_density(zone.density) {
        return Err(GrowableLotError::UnsupportedDensity);
    }
    if zone.kind == ZoneKind::MixedUse
        && prototypes::prototypes()
            .mixed_use_pair(zone.density)
            .is_none()
    {
        return Err(GrowableLotError::MixedUseDisabled);
    }
    let map = sim.map();
    let lot = map.get(lot).ok_or(GrowableLotError::MissingLot)?;
    let site = check_growable_lot(&map, lot, zone)?;
    sample_and_prepare(sim, &map, lot, site)
}

pub(crate) fn plan_imported_growable(
    sim: &Simulation,
    lot: LotID,
    zone: ZoneCell,
    kind: BuildingKind,
) -> Result<GrowablePlan, GrowableLotError> {
    if zone.kind == ZoneKind::MixedUse || !zone.kind.supports_density(zone.density) {
        return Err(GrowableLotError::UnsupportedDensity);
    }
    let map = sim.map();
    let lot = map.get(lot).ok_or(GrowableLotError::MissingLot)?;
    let site = resolve_site(lot, zone, Some(kind))?;
    // Explicit legacy seeds use the established generator fit. Profiled seeds
    // reserve the same minimum plot and checked shell as zoned growth.
    let site = if site.profile.is_some() {
        check_dimensions(site)?
    } else {
        site
    };
    let site = with_initial_form(&map, check_site_footprint(&map, lot, site)?)?;
    sample_and_prepare(sim, &map, lot, site)
}

fn sample_and_prepare(
    sim: &Simulation,
    map: &Map,
    lot: &Lot,
    site: GrowableSite,
) -> Result<GrowablePlan, GrowableLotError> {
    let value = site
        .profile
        .map_or(0, |_| sim.read::<EnvGrid>()
            .initial_lot_value(map, lot, &sim.read::<crate::garbage::WasteBook>()));
    prepare_site(map, site, value)
}

fn prepare_site(
    map: &Map,
    site: GrowableSite,
    value: u8,
) -> Result<GrowablePlan, GrowableLotError> {
    let mut home = site.home.map(residence::Residence::from);
    let mut jobs = site.company.map_or(0, |company| company.n_workers);
    let appearance = if let Some(profile) = site.profile {
        let band = match value {
            0..=49 => 0,
            50..=69 => 1,
            _ => 2,
        };
        let mut fit = site.initial_form.ok_or(GrowableLotError::InfeasibleGrade)?;
        for candidate_band in (1..=band).rev() {
            if let Ok(form) = initial_form(map, site, profile, candidate_band) {
                fit = form;
                break;
            }
        }
        let nominal = profile
            .nominal_floors(1)
            .ok_or(GrowableLotError::MissingPrototype)?;
        let floors = realized_floors(profile, site.zone.density, 1, fit.form(), band)
            .filter(|&floors| floors > 0)
            .ok_or(GrowableLotError::MissingPrototype)?;
        if let Some(home) = &mut home {
            home.capacity = housing_slots(
                home.capacity,
                floors,
                nominal,
                site.zone.kind == ZoneKind::MixedUse,
            )
            .ok_or(GrowableLotError::MissingPrototype)?;
        }
        if site.company.is_some() {
            jobs = job_slots(site.zone.kind, jobs, floors, nominal)
                .ok_or(GrowableLotError::MissingPrototype)?;
        }
        let frozen_shell = fit
            .freeze(map.environment(), profile.style)
            .ok_or(GrowableLotError::InfeasibleGrade)?;
        let (mesh, roof_z) = frozen_shell
            .mesh(site.zone, floors, 1)
            .ok_or(GrowableLotError::InfeasibleGrade)?;
        Some(PreparedGrowableAppearance {
            development: GrowableDevelopment {
                zone: site.zone,
                level: 1,
                floors,
                roof_z,
                approved_value_band: band,
                home: home.as_ref().map(|home| home.prototype),
                planned_jobs: jobs,
                site: GrowableSiteState::Active,
                business: site.company.map(|_| GrowableBusinessState::AwaitingSpawn),
                frozen_shell: Some(frozen_shell),
            },
            base_z: fit.base_z(),
            door: fit.door(),
            mesh,
        })
    } else {
        None
    };
    GrowablePlan::prepare(map, site, appearance, home, jobs)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GrowableLandValue {
    pub measured: Option<u8>,
    pub approved_band: u8,
}

impl Simulation {
    pub fn growable_land_value(&self, id: BuildingID) -> Option<GrowableLandValue> {
        let map = self.map();
        let development = map.get(id)?.development()?;
        Some(GrowableLandValue {
            measured: self.read::<EnvGrid>().land_value_sample(id),
            approved_band: development.approved_value_band,
        })
    }
}

/// Registers simulation state after successful map placement.
pub fn on_growable_placed(sim: &Simulation, building: BuildingID, kind: BuildingKind) {
    sim.write::<BuildingInfos>().insert(building);
    if kind == BuildingKind::House {
        residence::on_house_built(sim, building);
    }
}

/// Clears residence metadata after successful map removal.
pub fn on_growable_removed(sim: &mut Simulation, building: BuildingID) {
    residence::on_building_removed(sim, building);
}

pub(crate) fn remove_growable(sim: &mut Simulation, id: BuildingID) {
    lifecycle::remove_site(sim, id);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::economy::{Market, ZoneDemand};
    use crate::map::{Density, LanePatternBuilder, Map, MapProject, RoadID};
    use crate::map_dynamic::{
        BuildingInfos, CoverageGrid, Destination, ParkingManagement, SpotReservation, UtilityFlow,
    };
    use crate::souls::desire::{Work, WorkKind};
    use crate::souls::{add_souls_to_empty_buildings, lifecycle};
    use crate::tests::TestCtx;
    use crate::{SoulID, WorldCommand};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, OBB};
    use prototypes::{GameTime, GoodsCompanyID, ItemID, ServiceKind, TICKS_PER_HOUR};

    fn street() -> TestCtx {
        let test = TestCtx::new();
        test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        test
    }

    fn grow_zoned_lots(
        sim: &mut Simulation,
        cursor: u8,
        zoned_lots: impl IntoIterator<Item = (LotID, ZoneCell)>,
    ) {
        let quota = sector_quotas(&sim.read::<ZoneDemand>());
        let mut scoring = GrowthScoring::default();
        {
            let map = sim.map();
            let mut cache = sim.write::<GrowthCache>();
            cache.bind_map(&map);
            while !cache.center_index.sync(map.spatial_map()) {}
            let grade = growable_shell::grade_revision(&map);
            let mut remaining = usize::MAX;
            for (id, cell) in zoned_lots {
                if let Some(lot) = map.get(id) {
                    assert!(cache.score_lot(
                        &map,
                        lot,
                        cell,
                        quota,
                        grade,
                        &mut scoring,
                        &mut remaining
                    ));
                }
            }
        }
        place_ranked_lots(sim, cursor, quota, &mut scoring.candidates);
    }

    fn legacy_street(test_name: &str) -> Option<TestCtx> {
        if !crate::tests::in_prototype_fixture_process(module_path!(), test_name) {
            return None;
        }
        let test = street();
        crate::tests::load_unprofiled_prototypes();
        Some(test)
    }

    #[test]
    fn zones2_z1_fix_profiled_area_and_frontage_use_measured_axes() {
        let profile = GrowableMassing {
            style: prototypes::GrowableMassingStyle::Tower,
            floors_by_level: [12, 15, 18, 21, 24],
            max_floors: 28,
            min_plot_width_m: 20.0,
            min_plot_depth_m: 20.0,
        };
        let center = vec2(278.1, 349.4);
        let axis = vec2(1.0, 0.4).normalize();
        let stock = OBB::new(center, axis, 30.0, 30.0);
        assert!(parcel_fits(stock, 900.0, Some(profile)));

        let undersized = OBB::new(center, axis, 29.96, 29.96);
        assert!(!parcel_fits(undersized, 900.0, Some(profile)));
        let narrow = OBB::new(center, axis, 35.0, 19.96);
        assert!(!parcel_fits(narrow, 400.0, Some(profile)));
    }

    #[test]
    fn zones2_z1_fix_replacement_ranks_lots_again_with_identical_buildings() {
        let _test = TestCtx::new();
        let street_map = |ys: [f32; 2]| {
            let sim = Simulation::new_authored_flat(1, 0).unwrap();
            {
                let mut map = sim.map_mut();
                map.lot_layout = crate::map::LotLayout::Uniform;
                for y in ys {
                    map.make_connection(
                        MapProject::ground(vec3(100.0, y, 0.0)),
                        MapProject::ground(vec3(400.0, y, 0.0)),
                        None,
                        &LanePatternBuilder::default().build(),
                    )
                    .unwrap();
                }
                let anchor = OBB::new(vec2(200.0, 40.0), Vec2::Y, 12.0, 12.0);
                map.build_special_building(
                    &anchor,
                    BuildingKind::House,
                    BuildingGen::House,
                    None,
                    None,
                )
                .unwrap();
            }
            sim
        };
        let mut sim = street_map([300.0, 100.0]);
        let replacement = street_map([100.0, 300.0]);
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::Low,
        };
        residential_demand(&sim, 10.0);
        let shortlist = |map: &Map| {
            map.roads()
                .keys()
                .map(|road| {
                    map.lots()
                        .values()
                        .find(|lot| lot.parent == road)
                        .unwrap()
                        .id
                })
                .map(|id| (id, zone))
                .collect::<Vec<_>>()
        };
        let before = shortlist(&sim.map());
        let after = shortlist(&replacement.map());
        assert_eq!(before, after, "fixture must reuse the same lot keys");
        assert!(sim.map().get(before[0].0).unwrap().shape.center().y > 200.0);
        assert!(replacement.map().get(after[0].0).unwrap().shape.center().y < 200.0);

        // With no live vote, the first pass fills the rank cache without consuming lots.
        grow_zoned_lots(&mut sim, cohort(zone), before);
        *sim.map_mut() = replacement.map().clone();
        let near = after[0].0;
        let far = after[1].0;
        {
            let map = sim.map();
            let mut grid = sim.write::<ZoneGrid>();
            for (id, _) in &after {
                grid.paint_on_map(
                    &map,
                    &map.get(*id).unwrap().shape,
                    Some(zone.kind),
                    zone.density,
                )
                .unwrap();
            }
        }
        grow_zoned_lots(&mut sim, cohort(zone), after);
        let map = sim.map();
        assert!(
            map.get(near).is_none(),
            "the nearer lot must win after map replacement"
        );
        assert!(map.get(far).is_some());
    }

    #[test]
    fn zones2_z1_fix_remote_construction_cut_preserves_cached_forms() {
        let test = street();
        test.g.map_mut().update();
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::High,
        };
        let id = front_lot(&test.g);
        let profile = GrowableMassing {
            style: GrowableMassingStyle::Tower,
            floors_by_level: [12, 15, 18, 21, 24],
            max_floors: 28,
            min_plot_width_m: 20.0,
            min_plot_depth_m: 20.0,
        };
        let (site, revision, mut cached) = {
            let map = test.g.map();
            let lot = map.get(id).unwrap();
            let site = check_site(&map, lot, zone).unwrap();
            let revision = growable_shell::grade_revision(&map);
            let cached = CachedForm::new(&map, site, profile, revision);
            assert!(cached.fit.is_ok());
            (site, revision, cached)
        };
        {
            let mut map = test.g.map_mut();
            let distant = OBB::new(vec2(400.0, 400.0), Vec2::Y, 12.0, 12.0);
            map.build_special_building(
                &distant,
                BuildingKind::House,
                BuildingGen::House,
                None,
                None,
            )
            .unwrap();
            map.update();
        }

        // A sentinel makes a redundant fit visible even if it returns the same shape.
        cached.fit = Err(GrowableLotError::InfeasibleGrade);
        {
            let map = test.g.map();
            let next_revision = growable_shell::grade_revision(&map);
            assert_ne!(next_revision, revision);
            assert!(cached.check(&map, site, profile, next_revision).0.is_err());
            assert_eq!(cached.revision, next_revision);
        }

        {
            let mut map = test.g.map_mut();
            use geom::Shape;
            map.environment_mut_for_test()
                .terrain_apply(site.shape.bbox().expand(32.0), |_| -1.0);
            let next_revision = growable_shell::grade_revision(&map);
            assert!(cached.check(&map, site, profile, next_revision).0.is_ok());
        }
    }

    #[test]
    fn zones2_z1_due_pass_advances_cursor_without_zones() {
        let mut test = street();
        for pass in 1..=15 {
            test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL * pass;
            growth_update(&mut test.g);
            let grid = test.g.read::<ZoneGrid>();
            assert_eq!(grid.growth_cohort(), (pass % 14) as u8);
            assert_eq!(grid.generation(), 0);
        }
    }

    #[test]
    fn zones2_z1_oversized_candidate_spends_a_single_remaining_credit() {
        let mut test = street();
        residential_demand(&test.g, 21.0);
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::High,
        };
        let lots = {
            let map = test.g.map();
            map.lots().keys().map(|id| (id, zone)).collect::<Vec<_>>()
        };
        paint_growth_area(&test.g, zone);
        grow_zoned_lots(&mut test.g, 0, lots);
        assert_eq!(test.g.read::<residence::Residences>().by_building.len(), 1);
    }

    #[test]
    fn zones2_z1_repeated_contention_starts_every_cohort_across_reload() {
        let mut grid = ZoneGrid::default();
        let mut cohort_turns = [0; COHORTS as usize];
        for pass in 0..28 {
            if pass == 6 {
                grid = Bincode::decode(&Bincode::encode(&grid).unwrap()).unwrap();
            }
            let cursor = grid.growth_cohort();
            assert_eq!(cursor, pass % COHORTS);
            grid.advance_growth_cohort();

            let mut candidates = Vec::new();
            for kind in ZoneKind::ALL {
                for density in [Density::Low, Density::Medium, Density::High] {
                    if !kind.supports_density(density) {
                        continue;
                    }
                    let cell = ZoneCell { kind, density };
                    for distance in 0..32 {
                        candidates.push(GrowthCandidate {
                            cohort: cohort(cell),
                            distance: distance as f32,
                            lot: LotID::default(),
                            cell,
                        });
                    }
                }
            }
            let mut attempts = 0;
            let mut placements = Vec::new();
            arbitrate(&mut candidates, cursor, [1; 4], |_, cell| {
                if attempts == 0 {
                    attempts += 1;
                    assert_eq!(cohort(cell), cursor);
                    false
                } else {
                    placements.push(cohort(cell));
                    true
                }
            });
            assert_eq!(placements[0], cursor, "failed first attempt consumed quota");
            assert!(placements.iter().filter(|&&c| c >= 12).count() <= 1);
            cohort_turns[usize::from(placements[0])] += 1;
        }
        assert_eq!(cohort_turns, [2; COHORTS as usize]);
    }

    #[test]
    fn zones2_z1_rechecks_the_vote_before_spending_a_credit() {
        let mut test = street();
        residential_demand(&test.g, 10.0);
        let high = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::High,
        };
        let low = ZoneCell {
            density: Density::Low,
            ..high
        };
        paint_growth_area(&test.g, low);
        let (old, live) = {
            let map = test.g.map();
            let mut lots = map.lots().keys();
            (lots.next().unwrap(), lots.next().unwrap())
        };
        grow_zoned_lots(&mut test.g, cohort(high), [(old, high), (live, low)]);
        let map = test.g.map();
        assert!(map.get(old).is_some());
        assert!(map.get(live).is_none());
    }

    #[test]
    fn zones2_z1_profiled_commit_records_a_tower_and_its_realized_slots() {
        let mut test = street();
        test.g.map_mut().update();
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::High,
        };
        let (plan, parcel, nominal_capacity) = {
            let map = test.g.map();
            let mut site =
                check_growable_lot(&map, map.get(front_lot(&test.g)).unwrap(), zone).unwrap();
            // The integration gate keeps the shipped registry unprofiled during Z1.
            let profile = GrowableMassing {
                style: prototypes::GrowableMassingStyle::Tower,
                floors_by_level: [12, 15, 18, 21, 24],
                max_floors: 28,
                min_plot_width_m: 20.0,
                min_plot_depth_m: 20.0,
            };
            site.profile = Some(profile);
            site.initial_form = Some(initial_form(&map, site, profile, 0).unwrap());
            (
                prepare_site(&map, site, 85).unwrap(),
                site.shape,
                site.home.unwrap().capacity,
            )
        };
        let placed = test.g.commit_prepared_growable(plan).unwrap();
        let hashes = test.g.hashes();
        let original = std::mem::take(&mut test.g.map_mut().buildings[placed.building].mesh.faces);
        assert_eq!(
            test.g.hashes(),
            hashes,
            "derived shell faces affected the simulation hash"
        );
        let reloaded: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        {
            let map = reloaded.map();
            let building = map.get(placed.building).unwrap();
            assert_eq!(
                Bincode::encode(&building.mesh.faces).unwrap(),
                Bincode::encode(&original).unwrap(),
                "load must rebuild the frozen appearance",
            );
            let development = building.development().unwrap();
            let frozen = development.frozen_shell.as_ref().unwrap();
            assert_eq!(frozen.fit().door(), building.door_pos);
            assert_eq!(frozen.fit().base_z(), building.height);
            let (_, upgraded_roof) = frozen
                .mesh(development.zone, development.floors, 2)
                .unwrap();
            assert!(upgraded_roof > development.roof_z);
        }
        test.g.map_mut().buildings[placed.building].mesh.faces = original;

        let summary = test.g.growable_summary(placed.building).unwrap();
        assert!(summary.floors >= 14);
        assert!(summary.height_above_base > 40.0);
        assert_eq!(summary.housing_slots, placed.housing_slots);
        assert_eq!(
            placed.housing_slots,
            (nominal_capacity * u32::from(summary.floors) + 6) / 12
        );
        assert!(test
            .g
            .read::<BuildingInfos>()
            .get(placed.building)
            .is_some());
        assert_eq!(
            test.g.growable_land_value(placed.building),
            Some(GrowableLandValue {
                measured: None,
                approved_band: 2
            })
        );

        let mut loaded: Simulation = Bincode::decode(&Bincode::encode(&test.g).unwrap()).unwrap();
        for sim in [&mut test.g, &mut loaded] {
            let map = sim.map();
            let building = map.get(placed.building).unwrap();
            assert_eq!(building.obb.corners, parcel.corners);
            let shell = building.growable_shell().unwrap();
            assert_eq!(shell.roof_z(), summary.roof_z);
            assert_eq!(shell.door(), building.door_pos);
            assert_eq!(shell.bounds().ur.z, summary.roof_z);
            assert!(shell.faces().map(|(face, _)| face.len()).sum::<usize>() <= 1536);
            assert!(shell.triangles().count() * 3 <= 2304);
            let ray = geom::Ray3::new(parcel.center().z(summary.roof_z + 20.0), -geom::Vec3::Z);
            assert!((shell.ray_depth(ray, 30.0).unwrap() - 20.0).abs() < 0.001);
            assert_eq!(shell.ray_depth(ray, 10.0), None);
        }
    }

    #[test]
    fn zones2_z1_import_reports_committed_jobs_and_checks_density() {
        if !crate::tests::in_prototype_fixture_process(
            module_path!(),
            "zones2_z1_import_reports_committed_jobs_and_checks_density",
        ) {
            return;
        }
        let mut test = street();
        crate::tests::load_staged_prototypes();
        let lot = front_lot(&test.g);
        let shop = BuildingKind::GoodsCompany(GoodsCompanyID::new("commercial-medium-l1"));
        assert!(test
            .g
            .seed_imported_growable_with_slots(lot, shop, Density::Low)
            .is_none());
        assert!(test.g.map().get(lot).is_some());
        let placed = test
            .g
            .seed_imported_growable_with_slots(lot, shop, Density::Medium)
            .unwrap();
        assert_eq!((placed.housing_slots, placed.job_slots), (0, 27));
        add_souls_to_empty_buildings(&mut test.g);
        let Some(SoulID::GoodsCompany(company)) =
            test.g.read::<BuildingInfos>().owner(placed.building)
        else {
            panic!("expected a company at the imported site");
        };
        assert_eq!(
            test.g.get(company).unwrap().comp.max_workers,
            placed.job_slots
        );
    }

    fn paint_growth_area(sim: &Simulation, zone: ZoneCell) {
        sim.write::<ZoneGrid>()
            .paint_on_map(
                &sim.map(),
                &OBB::new(vec2(250.0, 100.0), Vec2::X, 380.0, 180.0),
                Some(zone.kind),
                zone.density,
            )
            .unwrap();
    }

    fn residential_demand(sim: &Simulation, demand: f32) {
        sim.write::<ZoneDemand>()
            .values
            .insert(ZoneKind::Residential, demand);
    }

    fn hourly_check(sim: &mut Simulation) {
        let tick = sim.get_tick();
        let mut next = tick - tick % TICKS_PER_HOUR + residence::UPDATE_OFFSET;
        if next <= tick {
            next += TICKS_PER_HOUR;
        }
        assert!(residence::due(next));
        sim.write::<GameTime>().tick.0 = next;
        residence::residence_update(sim);
        crate::utils::scheduler::drain_commands(sim);
    }

    fn serve_house(sim: &mut Simulation, house: BuildingID) {
        let road = sim.map().get(house).unwrap().connected_road.unwrap();
        for (name, x) in [
            ("coal-power-plant", 160.0),
            ("water-pump", 230.0),
            ("sewage-outlet", 300.0),
        ] {
            let proto = GoodsCompanyID::new(name).prototype();
            let site = sim
                .map_mut()
                .build_special_building(
                    &OBB::new(vec2(x, 70.0), geom::Vec2::X, 20.0, 20.0),
                    BuildingKind::GoodsCompany(proto.id),
                    proto.bgen,
                    None,
                    Some(road),
                )
                .unwrap();
            sim.write::<BuildingInfos>().insert(site);
            let Some(SoulID::GoodsCompany(owner)) =
                crate::souls::goods_company::company_soul(sim, site, proto.id)
            else {
                panic!("could not start {name}");
            };
            // The fixture only runs residence checks. Model staffing for the
            // utility snapshots without adding residents or running the labor market.
            sim.world.companies[owner]
                .workers
                .0
                .push(crate::HumanID::default());
        }
        let (world, resources) = sim.world_res();
        crate::map_dynamic::electricity_flow_system(world, resources);
        let tick = sim.get_tick();
        sim.write::<GameTime>().tick.0 = GROWTH_INTERVAL + UtilityFlow::UPDATE_OFFSET;
        assert!(UtilityFlow::due(sim.get_tick()));
        crate::map_dynamic::utility_flow_update(sim);
        sim.write::<GameTime>().tick.0 = tick;
        let utilities = sim.read::<UtilityFlow>();
        assert!(utilities.has_water(house) && utilities.has_sewage(house));
    }

    fn place_store(sim: &Simulation, lot: LotID) -> BuildingID {
        let kind = BuildingKind::GoodsCompany(prototypes::GoodsCompanyID::new("commercial-l1"));
        let building = sim.map_mut().place_growable(lot, kind).unwrap();
        on_growable_placed(sim, building, kind);
        building
    }

    fn staff_store(sim: &mut Simulation, store: BuildingID) {
        let proto = sim
            .map()
            .get(store)
            .unwrap()
            .kind
            .as_goods_company()
            .unwrap();
        let owner = sim.read::<BuildingInfos>().owner(store);
        let Some(SoulID::GoodsCompany(company)) =
            owner.or_else(|| crate::souls::goods_company::company_soul(sim, store, proto))
        else {
            panic!("test store has no company");
        };
        let workers: Vec<_> = sim.world().humans.keys().collect();
        for &id in &workers {
            sim.world.edit_human(id, |human| {
                let mut work = Work::new(store, WorkKind::Worker, 0.0);
                work.employer = Some(company);
                human.work = Some(work);
            });
        }
        sim.world.companies[company].workers.0 = workers;
    }

    /// A street with zones painted, demand sampled and a growth pass due; `ahead`
    /// says how the ticks before the pass are spent, and `edit` what happens to the
    /// city between them.
    fn growth_after(warm_ticks: u64, edit: impl Fn(&mut TestCtx)) -> (TestCtx, u64, u64) {
        let mut test = street();
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::High,
        };
        paint_growth_area(&test.g, zone);
        for tick in 1..=warm_ticks {
            test.g.write::<GameTime>().tick.0 = tick;
            growth_update(&mut test.g);
        }
        // Zones painted and the city edited after the lots were looked at.
        test.g
            .write::<ZoneGrid>()
            .paint_on_map(
                &test.g.map(),
                &OBB::new(vec2(180.0, 100.0), Vec2::X, 120.0, 180.0),
                Some(ZoneKind::Commercial),
                Density::High,
            )
            .unwrap();
        for tick in warm_ticks + 1..=2 * warm_ticks {
            test.g.write::<GameTime>().tick.0 = tick;
            growth_update(&mut test.g);
        }
        edit(&mut test);
        for tick in 2 * warm_ticks + 1..=3 * warm_ticks {
            test.g.write::<GameTime>().tick.0 = tick;
            growth_update(&mut test.g);
        }
        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
        let (world, resources) = test.g.world_res();
        crate::economy::demand_update(world, resources);
        residential_demand(&test.g, 40.0);
        test.g.write::<ZoneDemand>().values.insert(ZoneKind::Commercial, 40.0);
        let (warmed, before) = {
            let cache = test.g.read::<GrowthCache>();
            (cache.warmed_forms, cache.cold_forms)
        };
        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
        growth_update(&mut test.g);
        let built_by_the_pass = test.g.read::<GrowthCache>().cold_forms - before;
        (test, warmed, built_by_the_pass)
    }

    #[test]
    fn scale_s2b_warm_growth_caches_leave_the_pass_with_nothing_to_build_and_decide_the_same() {
        let edits: [(&str, fn(&mut TestCtx)); 3] = [
            ("nothing", |_| {}),
            ("a house between the warm-up and the pass", |test| {
                test.build_house_near(vec2(250.0, 125.0));
            }),
            ("a second street", |test| {
                test.build_roads(&[vec3(100.0, 300.0, 0.0), vec3(400.0, 300.0, 0.0)]);
            }),
        ];
        for (name, edit) in edits {
            let (cold, cold_warmed, cold_built) = growth_after(0, edit);
            let (warm, warmed, warm_built) = growth_after(40, edit);
            assert_eq!(cold_warmed, 0, "{name}: no warm-up, no warmed forms");
            assert!(cold_built > 0, "{name}: the pass builds the forms itself");
            assert!(warmed > 0, "{name}: the warm-up builds forms");
            assert!(
                warm_built < cold_built,
                "{name}: the pass built {warm_built} of the {cold_built} forms"
            );
            assert!(
                warm.g.map().buildings().len() > 0,
                "{name}: the pass grew nothing, so it decided nothing"
            );
            assert_eq!(
                cold.g.hashes(),
                warm.g.hashes(),
                "{name}: the warm-up changed what the pass decided"
            );
        }
    }

    #[test]
    fn scale16b_building_only_edit_warms_distances_again() {
        let mut test = TestCtx::new_fast();
        test.g = Simulation::new_authored_flat(1, 0).unwrap();
        test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let sim = &test.g;
        paint_growth_area(
            sim,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        );
        let building = sim
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(250.0, 230.0), Vec2::X, 12.0, 12.0),
                BuildingKind::House,
                BuildingGen::House,
                None,
                None,
            )
            .unwrap();
        for _ in 0..10 {
            warm_growth_caches(sim);
        }
        let before = sim.read::<GrowthCache>().distances.clone();
        assert!(
            !before.is_empty()
                && before
                    .values()
                    .all(|(_, distance)| distance.value.is_finite())
        );
        let lots_revision = sim.map().lots_revision();
        assert!(sim.map_mut().remove_building(building).is_some());
        assert_eq!(sim.map().lots_revision(), lots_revision);
        for _ in 0..10 {
            warm_growth_caches(sim);
        }
        let cache = sim.read::<GrowthCache>();
        let center_revision = sim.map().spatial_map().center_revision();
        assert_eq!(cache.distances.len(), before.len());
        assert!(cache
            .distances
            .values()
            .all(|&(generation, distance)| generation == center_revision
                && distance.value == f32::INFINITY));
    }

    #[test]
    fn scale16b_building_index_warmup_spans_ticks_on_a_large_map() {
        let mut test = TestCtx::new_fast();
        test.g = Simulation::new_authored_flat(4, 0).unwrap();
        test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let sim = &test.g;
        paint_growth_area(
            sim,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        );
        {
            let mut map = sim.map_mut();
            for y in 0..10 {
                for x in 0..32 {
                    let center = vec2(80.0 + x as f32 * 25.0, 250.0 + y as f32 * 25.0);
                    map.build_special_building(
                        &OBB::new(center, Vec2::X, 12.0, 12.0),
                        BuildingKind::House,
                        BuildingGen::House,
                        None,
                        None,
                    )
                    .unwrap();
                }
            }
        }
        let before = sim.map().spatial_map().center_revision();
        warm_growth_caches(sim);
        assert_ne!(
            sim.read::<GrowthCache>().center_index.checked_revision,
            Some(before)
        );
        for _ in 0..10 {
            warm_growth_caches(sim);
        }
        assert_eq!(
            sim.read::<GrowthCache>().center_index.checked_revision,
            Some(before)
        );
        let generation = {
            let map = sim.map();
            let cache = sim.read::<GrowthCache>();
            assert!(!cache.distances.is_empty());
            for (&lot, &(_, distance)) in &cache.distances {
                let center = map.lots()[lot].shape.center();
                let direct = map
                    .buildings()
                    .values()
                    .map(|building| building.obb.center().distance2(center))
                    .fold(f32::INFINITY, f32::min);
                assert_eq!(distance.value, direct);
            }
            map.spatial_map().center_revision()
        };

        let last = sim.map().buildings().keys().last().unwrap();
        sim.map_mut().close_building(last).unwrap();
        assert_eq!(sim.map().spatial_map().center_revision(), generation);
        warm_growth_caches(sim);
        let cache = sim.read::<GrowthCache>();
        assert_eq!(cache.center_index.checked_revision, Some(generation));
    }

    #[test]
    fn scale16c_single_late_block_scores_exact_distances() {
        let mut test = TestCtx::new_fast();
        test.g = Simulation::new_authored_flat(4, 0).unwrap();
        test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let sim = &mut test.g;
        paint_growth_area(
            sim,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        );
        {
            let mut map = sim.map_mut();
            for y in 0..10 {
                for x in 0..32 {
                    map.build_special_building(
                        &OBB::new(
                            vec2(80.0 + x as f32 * 25.0, 250.0 + y as f32 * 25.0),
                            Vec2::X,
                            12.0,
                            12.0,
                        ),
                        BuildingKind::House,
                        BuildingGen::House,
                        None,
                        None,
                    )
                    .unwrap();
                }
            }
        }
        for _ in 0..10 {
            warm_growth_caches(sim);
        }
        sim.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
        let (world, resources) = sim.world_res();
        crate::economy::demand_update(world, resources);
        residential_demand(sim, 40.0);
        let first = sim.map().buildings().keys().next().unwrap();
        assert!(sim.map_mut().remove_building(first).is_some());
        let (revision, expected) = {
            let map = sim.map();
            let distances = map
                .lots()
                .iter()
                .map(|(id, lot)| {
                    let target = lot.shape.center();
                    let distance = map
                        .buildings()
                        .values()
                        .map(|building| building.obb.center().distance2(target))
                        .fold(f32::INFINITY, f32::min);
                    (id, distance)
                })
                .collect::<FastMap<_, _>>();
            (map.spatial_map().center_revision(), distances)
        };
        sim.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
        growth_update(sim);
        {
            let cache = sim.read::<GrowthCache>();
            assert_eq!(cache.center_index.checked_revision, Some(revision));
            assert!(cache
                .distances
                .values()
                .any(|&(generation, _)| generation == revision));
            for (&id, &(generation, distance)) in &cache.distances {
                if generation == revision {
                    assert_eq!(distance.value, expected[&id]);
                }
            }
        }
        assert_eq!(sim.read::<ZoneGrid>().growth_cohort(), 1);
        assert!(sim.map().buildings().len() > 319);
        for _ in 0..10 {
            warm_growth_caches(sim);
        }
        assert_eq!(
            sim.read::<GrowthCache>().center_index.checked_revision,
            Some(sim.map().spatial_map().center_revision())
        );
    }

    #[test]
    fn scale16e_prepared_ranking_survives_reload_and_places_on_schedule() {
        let mut test = TestCtx::new_fast();
        test.g = Simulation::new_authored_flat(8, 0).unwrap();
        for row in 0..24 {
            let y = 100.0 + row as f32 * 105.0;
            test.build_roads(&[
                vec3(100.0, y, 0.0),
                vec3(800.0, y, 0.0),
                vec3(1500.0, y, 0.0),
                vec3(2200.0, y, 0.0),
            ]);
        }
        let sim = &mut test.g;
        assert!(sim.map().lots().len() > WARM_VISITS_PER_TICK);
        paint_growth_area(
            sim,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        );
        warm_growth_caches(sim);
        {
            let cache = sim.read::<GrowthCache>();
            assert!(!cache.scoring.ready);
            assert!(!cache.scoring.candidates.is_empty());
        }
        let mut reloaded: Simulation = Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap();
        for _ in 0..WARM_PASS_TICKS {
            assert_eq!(sim.hashes(), reloaded.hashes());
            if sim.read::<GrowthCache>().scoring.ready {
                break;
            }
            warm_growth_caches(sim);
            warm_growth_caches(&reloaded);
        }
        for run in [&mut *sim, &mut reloaded] {
            assert!(run.read::<GrowthCache>().scoring.ready);
            run.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
            let (world, resources) = run.world_res();
            crate::economy::demand_update(world, resources);
            residential_demand(run, 40.0);
            SCORE_VISITS.with(|visits| visits.set(0));
            run.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
            growth_update(run);
            assert_eq!(SCORE_VISITS.with(|visits| visits.get()), 0);
            assert_eq!(run.map().buildings().len(), 2);
        }
        assert_eq!(sim.hashes(), reloaded.hashes());
    }

    #[test]
    fn scale16e_center_search_yields_and_prunes_distant_blocks() {
        let mut index = CenterIndex::default();
        let mut bounds = Vec::new();
        for block in 0..64 {
            let point = vec2(block as f32 * 128.0, 0.0);
            index.index(block, 1, &[(BuildingID::default(), point)]);
            bounds.push((block, AABB::new_ll_ur(point, point)));
        }
        index_center_bounds(&mut index.bounds, &mut bounds);
        let mut search = NearestSearch::default();
        search.stack.push(CenterVisit::Bounds(0));
        let target = vec2(5.0, 3.0);
        let mut spent = 0;
        loop {
            let mut remaining = 1;
            let result = search.advance(&index, target, &mut remaining);
            spent += 1 - remaining;
            if let Some(result) = result {
                assert_eq!(result.value, target.mag2());
                assert_eq!(result.visits, spent);
                assert!(spent > 1 && spent < bounds.len());
                break;
            }
            assert!(spent < bounds.len());
            search = Bincode::decode(&Bincode::encode(&search).unwrap()).unwrap();
            assert!(search.valid(&index));
        }
    }

    #[test]
    fn scale16e_scores_late_edit_and_cold_load_within_tick_budget() {
        let mut test = TestCtx::new_fast();
        test.g = Simulation::new_authored_flat(4, 0).unwrap();
        let zone = ZoneCell {
            kind: ZoneKind::Residential,
            density: Density::Low,
        };
        for row in 0..8 {
            let y = 100.0 + row as f32 * 105.0;
            test.build_roads(&[vec3(100.0, y, 0.0), vec3(880.0, y, 0.0)]);
            for x in [220.0, 480.0, 740.0] {
                test.g
                    .zone_grid_mut()
                    .paint_on_map(
                        &test.g.map(),
                        &OBB::new(vec2(x, y), Vec2::X, 260.0, 96.0),
                        Some(zone.kind),
                        zone.density,
                    )
                    .unwrap();
            }
        }
        let sim = &mut test.g;
        {
            let mut map = sim.map_mut();
            for y in 0..11 {
                for x in 0..32 {
                    map.build_special_building(
                        &OBB::new(
                            vec2(80.0 + x as f32 * 25.0, 1000.0 + y as f32 * 25.0),
                            Vec2::X,
                            12.0,
                            12.0,
                        ),
                        BuildingKind::House,
                        BuildingGen::House,
                        None,
                        None,
                    )
                    .unwrap();
                }
            }
        }
        assert!(sim.map().lots().len() > SCORE_LOTS_PER_TICK);
        sim.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
        let (world, resources) = sim.world_res();
        crate::economy::demand_update(world, resources);
        residential_demand(sim, 40.0);
        let fresh = Bincode::encode(sim).unwrap();
        let mut cold: Simulation = Bincode::decode(&fresh).unwrap();
        assert!(cold.read::<GrowthCache>().center_index.chunks.is_empty());
        for _ in 0..32 {
            warm_growth_caches(sim);
        }

        for (case, run) in [("single-block edit", sim), ("cold load", &mut cold)] {
            if case == "single-block edit" {
                let first = run.map().buildings().keys().next().unwrap();
                assert!(run.map_mut().remove_building(first).is_some());
            }
            let mut reference: Simulation =
                Bincode::decode(&Bincode::encode(run).unwrap()).unwrap();
            let quota = sector_quotas(&reference.read::<ZoneDemand>());
            reference.zone_grid_mut().advance_growth_cohort();
            let mut candidates: Vec<_> = {
                let map = reference.map();
                let zones = reference.read::<ZoneGrid>();
                map.lots()
                    .iter()
                    .filter_map(|(id, lot)| {
                        let cell = zones.lot_zone(&lot.shape)?;
                        check_growable_lot(&map, lot, cell).ok()?;
                        let target = lot.shape.center();
                        let distance = map
                            .buildings()
                            .values()
                            .map(|building| building.obb.center().distance2(target))
                            .fold(f32::INFINITY, f32::min);
                        Some(GrowthCandidate {
                            cohort: cohort(cell),
                            lot: id,
                            cell,
                            distance,
                        })
                    })
                    .collect()
            };
            assert!(candidates.len() > SCORE_LOTS_PER_TICK);
            arbitrate(&mut candidates, 0, quota, |lot, cell| {
                reference.place_zoned_growable(lot, cell).is_ok()
            });
            assert_eq!(
                reference.map().buildings().len(),
                run.map().buildings().len() + 2
            );

            let mut reloaded: Option<Simulation> = None;
            let mut finished = false;
            for tick in GROWTH_INTERVAL..GROWTH_INTERVAL + WARM_PASS_TICKS as u64 {
                for instance in std::iter::once(&mut *run).chain(reloaded.iter_mut()) {
                    SCORE_VISITS.with(|visits| visits.set(0));
                    SEARCH_VISITS.with(|visits| visits.set(0));
                    instance.write::<GameTime>().tick.0 = tick;
                    growth_update(instance);
                    let lots = SCORE_VISITS.with(|visits| visits.get());
                    let nodes = SEARCH_VISITS.with(|visits| visits.get());
                    let lot_count = instance.map().lots().len();
                    let scale = lot_count.div_ceil(WARM_PASS_TICKS);
                    assert!(
                        lots <= SCORE_LOTS_PER_TICK.max(scale),
                        "{case} tick {tick}: scored {lots} lots"
                    );
                    assert!(
                        nodes <= search_budget(lot_count),
                        "{case} tick {tick}: searched {nodes} nodes"
                    );
                }
                if let Some(reloaded) = &reloaded {
                    assert_eq!(run.hashes(), reloaded.hashes(), "{case} tick {tick}");
                } else if SCORE_VISITS.with(|visits| visits.get()) > 0
                    && run.read::<GrowthCache>().pending_pass
                {
                    reloaded = Some(Bincode::decode(&Bincode::encode(run).unwrap()).unwrap());
                    assert_eq!(run.hashes(), reloaded.as_ref().unwrap().hashes());
                }
                if !run.read::<GrowthCache>().pending_pass {
                    reference.write::<GameTime>().tick.0 = tick;
                    assert_eq!(run.hashes(), reference.hashes(), "{case} outcome");
                    finished = true;
                    break;
                }
            }
            assert!(
                finished && reloaded.is_some(),
                "{case} must span ticks and reload mid-score"
            );
        }
    }

    #[test]
    fn scale16d_due_growth_waits_for_late_edit_and_cold_load() {
        let mut test = TestCtx::new_fast();
        test.g = Simulation::new_authored_flat(4, 0).unwrap();
        test.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let sim = &mut test.g;
        paint_growth_area(
            sim,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        );
        {
            let mut map = sim.map_mut();
            for y in 0..11 {
                for x in 0..32 {
                    map.build_special_building(
                        &OBB::new(
                            vec2(80.0 + x as f32 * 25.0, 250.0 + y as f32 * 25.0),
                            Vec2::X,
                            12.0,
                            12.0,
                        ),
                        BuildingKind::House,
                        BuildingGen::House,
                        None,
                        None,
                    )
                    .unwrap();
                }
            }
        }
        for _ in 0..10 {
            warm_growth_caches(sim);
        }
        sim.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
        let (world, resources) = sim.world_res();
        crate::economy::demand_update(world, resources);
        residential_demand(sim, 40.0);
        let (first, last) = {
            let map = sim.map();
            (
                map.buildings().keys().next().unwrap(),
                map.buildings().keys().last().unwrap(),
            )
        };
        assert!(sim.map_mut().remove_building(first).is_some());
        assert!(sim.map_mut().remove_building(last).is_some());

        let saved = Bincode::encode(sim).unwrap();
        let mut cold: Simulation = Bincode::decode(&saved).unwrap();
        assert!(cold.read::<GrowthCache>().center_index.chunks.is_empty());
        let mut reference: Simulation = Bincode::decode(&saved).unwrap();
        for _ in 0..10 {
            warm_growth_caches(&reference);
        }
        reference.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
        growth_update(&mut reference);
        assert_eq!(reference.map().buildings().len(), 352);

        for (case, run) in [("late edit", sim), ("cold load", &mut cold)] {
            let before = run.map().spatial_map().center_revision();
            run.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
            growth_update(run);
            assert!(
                run.read::<GrowthCache>()
                    .distances
                    .values()
                    .all(|&(generation, _)| generation != before),
                "{case}: due tick scored lots before the budgeted tree refresh finished"
            );
            {
                let map = run.map();
                let spatial = map.spatial_map();
                let cache = run.read::<GrowthCache>();
                let rebuilt = spatial
                    .center_blocks()
                    .filter(|&(id, block)| cache.center_index.chunk(id, block.revision).is_some())
                    .count();
                assert_eq!(
                    rebuilt,
                    spatial.center_block_count().div_ceil(WARM_PASS_TICKS)
                );
                assert!(cache.pending_pass, "{case}");
                assert_eq!(map.buildings().len(), 350, "{case}");
            }
            let mut resumed: Simulation = Bincode::decode(&Bincode::encode(run).unwrap()).unwrap();
            for tick in GROWTH_INTERVAL + 1..=GROWTH_INTERVAL + 4 {
                for run in [&mut *run, &mut resumed] {
                    run.write::<GameTime>().tick.0 = tick;
                    growth_update(run);
                }
                assert_eq!(run.hashes(), resumed.hashes(), "{case} at tick {tick}");
            }
            reference.write::<GameTime>().tick.0 = run.get_tick();
            assert_eq!(run.hashes(), reference.hashes(), "{case}");
        }
    }

    #[test]
    fn scale_s2c_repaint_refreshes_warmed_forms_before_the_growth_pass() {
        let (cold, _, cold_built) = growth_after(0, |_| {});
        let (test, warmed, built_by_the_pass) = growth_after(40, |_| {});
        let lots = test.g.map().lots().len();
        assert!(cold_built > 0 && warmed > 0 && lots > 0);
        assert_eq!(cold.g.hashes(), test.g.hashes());
        assert_eq!(
            built_by_the_pass, 0,
            "rebuilt forms on a street with {lots} lots"
        );
    }

    #[test]
    fn p1bce_grows_high_density_company_zones() {
        for zone in [ZoneKind::Commercial, ZoneKind::Industrial, ZoneKind::Office] {
            let mut test = street();
            test.apply(&[WorldCommand::ZonePaint {
                area: OBB::new(vec2(250.0, 100.0), geom::Vec2::X, 320.0, 140.0),
                kind: Some(zone),
                density: Density::High,
            }]);
            test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
            let (world, resources) = test.g.world_res();
            crate::economy::demand_update(world, resources);
            test.g.write::<ZoneDemand>().values.insert(zone, 40.0);
            assert!(due(GROWTH_INTERVAL));
            test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
            growth_update(&mut test.g);
            let map = test.g.map();
            assert!(
                map.buildings().values().any(|building| {
                    let Some(company) = building.kind.as_goods_company() else {
                        return false;
                    };
                    let proto = prototypes::GrowableCompanyID::from(company).prototype();
                    proto.density == Density::High && proto.zone_kind == zone && proto.level == 1
                }),
                "high-density {zone:?} lot did not grow"
            );
        }
    }

    fn grow_medium_zone(test: &mut TestCtx, kind: ZoneKind) {
        test.apply(&[WorldCommand::ZonePaint {
            area: OBB::new(vec2(250.0, 100.0), Vec2::X, 320.0, 140.0),
            kind: Some(kind),
            density: Density::Medium,
        }]);
        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
        let (world, resources) = test.g.world_res();
        crate::economy::demand_update(world, resources);
        test.g.write::<ZoneDemand>().values.insert(kind, 15.0);
        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
        growth_update(&mut test.g);
    }

    #[test]
    fn u1_zone_medium_companies_fit_twenty_metres_and_high_needs_thirty() {
        let test = street();
        let map = test.g.map();
        let mut lot = map.lots().values().next().unwrap().clone();
        for kind in [ZoneKind::Commercial, ZoneKind::Industrial, ZoneKind::Office] {
            for (side, density, fits) in [
                (20.0, Density::Medium, true),
                (20.0, Density::High, false),
                (30.0, Density::High, true),
            ] {
                lot.shape = OBB::new(lot.shape.center(), geom::Vec2::X, side, side);
                assert_eq!(
                    growable_that_fits(&lot, ZoneCell { kind, density }).is_ok(),
                    fits,
                    "{kind:?} {density:?} on a {side} m lot"
                );
            }
        }
    }

    #[test]
    fn u1_zone_growth_uses_medium_prototypes_for_all_kinds() {
        for (kind, name) in [
            (ZoneKind::Residential, "residence-medium-l1"),
            (ZoneKind::Commercial, "commercial-medium-l1"),
            (ZoneKind::Industrial, "industrial-medium-l1"),
            (ZoneKind::Office, "office-medium-l1"),
        ] {
            let Some(mut test) = legacy_street("u1_zone_growth_uses_medium_prototypes_for_all_kinds") else {
                return;
            };
            grow_medium_zone(&mut test, kind);
            let map = test.g.map();
            let building = map
                .buildings()
                .values()
                .find(|building| map.lot_origin(building.id).is_some())
                .unwrap_or_else(|| panic!("Medium {kind:?} lot did not grow"));
            if kind == ZoneKind::Residential {
                let residences = test.g.read::<residence::Residences>();
                let home = &residences.by_building[&building.id];
                assert_eq!(home.prototype, prototypes::ResidencePrototypeID::new(name));
                assert_eq!(
                    (home.density, home.level, home.capacity),
                    (Density::Medium, 1, 3)
                );
            } else {
                assert_eq!(
                    building.kind,
                    BuildingKind::GoodsCompany(GoodsCompanyID::new(name))
                );
            }
        }
    }

    #[test]
    fn u1_zone_medium_residence_upgrades_at_same_density() {
        let Some(mut test) = legacy_street("u1_zone_medium_residence_upgrades_at_same_density") else {
            return;
        };
        grow_medium_zone(&mut test, ZoneKind::Residential);
        let house = *test
            .g
            .read::<residence::Residences>()
            .by_building
            .keys()
            .next()
            .expect("Medium residence should grow before upgrading");
        let lot = test.g.map().lots().keys().next().unwrap();
        let store = place_store(&test.g, lot);
        residential_demand(&test.g, 40.0);
        serve_house(&mut test.g, house);
        for kind in [ServiceKind::School, ServiceKind::Health] {
            test.g
                .write::<CoverageGrid>()
                .by_kind
                .entry(kind)
                .or_default()
                .insert(house, 100.0);
        }
        test.g.write::<GameTime>().tick.0 =
            GROWTH_INTERVAL + crate::map_dynamic::EnvGrid::UPDATE_OFFSET;
        crate::map_dynamic::env_update(&mut test.g);
        for (capacity, level, next_capacity) in [(3, 2, 6), (6, 3, 9)] {
            while test.g.world().humans.len() < capacity {
                crate::souls::human::spawn_human(&mut test.g, house).unwrap();
            }
            staff_store(&mut test.g, store);
            for _ in 0..6 {
                hourly_check(&mut test.g);
            }
            let residences = test.g.read::<residence::Residences>();
            let home = &residences.by_building[&house];
            assert_eq!(
                (home.density, home.level, home.capacity),
                (Density::Medium, level, next_capacity)
            );
        }
    }

    #[test]
    fn p1bce_player_house_survives_low_occupancy() {
        let mut test = street();
        let house = test.build_house_near(vec2(175.0, 125.0));
        assert!(test.g.map().lot_origin(house).is_none());
        test.g.write::<GameTime>().tick.0 = 0;
        serve_house(&mut test.g, house);
        for _ in 0..36 {
            hourly_check(&mut test.g);
        }
        assert!(test.g.map().get(house).is_some());
        assert!(!test.g.read::<residence::Residences>().is_abandoned(house));
    }

    #[test]
    fn p1bce_unavailable_parking_keeps_car_if_parked() {
        let mut test = street();
        let house = test.build_house_near(vec2(175.0, 125.0));
        let human = crate::souls::human::spawn_human(&mut test.g, house).unwrap();
        let car = test.g.get(human).unwrap().router.personal_car.unwrap();
        let destination = test.g.map().get(house).unwrap().door_pos;
        let spots = fill_parking(&test.g, destination, 400.0);
        test.g.world_mut_unchecked().humans[human]
            .router
            .target_dest = Some(Destination::Outside(destination));
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::routing_changed_system(world, resources);
        crate::utils::scheduler::drain_commands(&mut test.g);
        let router = &test.g.get(human).unwrap().router;
        assert!(router.last_error.is_none());
        assert_eq!(router.personal_car, Some(car));
        assert!(test.g.get(car).is_some());
        for spot in spots {
            test.g.write::<ParkingManagement>().free(spot);
        }
    }

    #[test]
    fn p1bce_work_truck_uses_legacy_parking_search() {
        let mut test = street();
        let house = test.build_house_near(vec2(175.0, 125.0));
        let human = crate::souls::human::spawn_human(&mut test.g, house).unwrap();
        let house_door = test.g.map().get(house).unwrap().door_pos;
        let truck = crate::transportation::spawn_parked_vehicle(
            &mut test.g,
            crate::transportation::VehicleKind::Truck,
            house_door,
        )
        .unwrap();
        let resident = &mut test.g.world_mut_unchecked().humans[human];
        resident.work = Some(Work::new(
            house,
            WorkKind::Driver {
                truck,
                deliver_order: None,
                load: None,
            },
            0.0,
        ));
        resident.router.use_vehicle(Some(truck));
        resident.router.target_dest = Some(Destination::Outside(vec3(175.0, 600.0, 0.0)));
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::routing_changed_system(world, resources);
        assert!(test.g.get(human).unwrap().router.last_error.is_none());
    }

    #[test]
    fn p1b_growth_and_residence_lifecycle() {
        let mut test = street();
        residential_demand(&test.g, 0.0);
        let lot = front_lot(&test.g);
        test.apply(&[WorldCommand::MapBuildHouse(lot)]);
        let house = *test
            .g
            .read::<residence::Residences>()
            .by_building
            .keys()
            .next()
            .unwrap();
        add_souls_to_empty_buildings(&mut test.g);
        assert!(
            test.g.world().humans.is_empty(),
            "zero demand prevents immigration"
        );

        residential_demand(&test.g, 40.0);
        add_souls_to_empty_buildings(&mut test.g);
        assert_eq!(test.g.world().humans.len(), 1);
        add_souls_to_empty_buildings(&mut test.g);
        add_souls_to_empty_buildings(&mut test.g);
        assert_eq!(test.g.world().humans.len(), 2);

        let residents: Vec<_> = test.g.world().humans.keys().collect();
        let owner = test.g.read::<BuildingInfos>().owner(house);
        assert_eq!(owner, Some(SoulID::Human(residents[0])));
        assert_eq!(
            test.g
                .read::<BuildingInfos>()
                .building_owned_by(SoulID::Human(residents[1])),
            Some(house)
        );
        lifecycle::despawn_human(&mut test.g, residents[0]);
        crate::utils::scheduler::drain_commands(&mut test.g);
        assert_eq!(
            test.g.read::<BuildingInfos>().owner(house),
            Some(SoulID::Human(residents[1]))
        );
    }

    #[test]
    fn p1b_level_up_after_six_good_checks() {
        let mut test = street();
        let house = test.build_house_near(vec2(175.0, 125.0));
        let mesh_top = |sim: &Simulation| {
            sim.map()
                .get(house)
                .unwrap()
                .mesh
                .faces
                .iter()
                .flat_map(|(face, _)| face.iter().map(|vertex| vertex.z))
                .fold(f32::NEG_INFINITY, f32::max)
        };
        let original_top = mesh_top(&test.g);
        residential_demand(&test.g, 40.0);
        for _ in 0..2 {
            add_souls_to_empty_buildings(&mut test.g);
        }
        let lot = test.g.map().lots().keys().next().unwrap();
        let store = place_store(&test.g, lot);

        staff_store(&mut test.g, store);
        test.g.write::<GameTime>().tick.0 = 0;
        serve_house(&mut test.g, house);
        test.g
            .write::<CoverageGrid>()
            .by_kind
            .entry(ServiceKind::School)
            .or_default()
            .insert(house, 30.0);
        for _ in 0..5 {
            hourly_check(&mut test.g);
        }
        let residences = test.g.read::<residence::Residences>();
        assert_eq!(residences.by_building.get(&house).map(|r| r.level), Some(1));
        drop(residences);
        hourly_check(&mut test.g);
        let residences = test.g.read::<residence::Residences>();
        let home = &residences.by_building[&house];
        assert_eq!((home.level, home.capacity), (2, 4));
        assert!(mesh_top(&test.g) > original_top);
    }

    #[test]
    fn p1b_orphan_rehomes_then_emigrates_and_reposts_job() {
        let mut test = street();
        residential_demand(&test.g, 40.0);
        let house = test.build_house_near(vec2(175.0, 125.0));
        add_souls_to_empty_buildings(&mut test.g);
        add_souls_to_empty_buildings(&mut test.g);
        let residents: Vec<_> = test.g.world().humans.keys().collect();
        assert_eq!(residents.len(), 2);

        let road = test.g.map().get(house).unwrap().connected_road.unwrap();
        test.apply(&[WorldCommand::MapRemoveRoad(road)]);
        test.build_roads(&[vec3(100.0, 300.0, 0.0), vec3(400.0, 300.0, 0.0)]);
        let neighbor = test.build_house_near(vec2(175.0, 325.0));
        add_souls_to_empty_buildings(&mut test.g);
        residential_demand(&test.g, 0.0);
        let lot = test.g.map().lots().keys().next().unwrap();
        place_store(&test.g, lot);
        add_souls_to_empty_buildings(&mut test.g);
        let company = test.g.world().companies.keys().next().unwrap();
        let workplace = test.g.get(company).unwrap().comp.building;
        let company_soul = SoulID::GoodsCompany(company);
        let job = ItemID::new("job-opening");
        let emigrant_soul = SoulID::Human(residents[1]);
        {
            let mut market = test.g.write::<Market>();
            market.produce(company_soul, job, -1);
            market.sell_all(company_soul, vec2(0.0, 0.0), job, 0);
        }
        let jobs_before = test
            .g
            .read::<Market>()
            .iter()
            .find(|(item, _)| **item == job)
            .unwrap()
            .1
            .sell_order(company_soul)
            .unwrap()
            .qty;
        if let Some(car) = test.g.get(residents[1]).unwrap().router.personal_car {
            test.g
                .read::<crate::ParCommandBuffer<crate::VehicleEnt>>()
                .kill(car);
            crate::utils::scheduler::drain_commands(&mut test.g);
        }
        let door = test.g.map().get(workplace).unwrap().door_pos;
        let car = crate::transportation::spawn_parked_vehicle(
            &mut test.g,
            crate::transportation::VehicleKind::Car,
            door,
        )
        .unwrap();
        let car_pos = test.g.get(car).unwrap().trans.pos;
        let spot = test
            .g
            .map()
            .parking
            .all_spots()
            .find_map(|(id, spot)| (spot.trans.pos == car_pos).then_some(id))
            .unwrap();
        assert!(!test.g.read::<ParkingManagement>().is_spot_free(spot));
        crate::tests::staff(&mut test.g, company, residents[1]);
        let world = test.g.world_mut_unchecked();
        world.humans[residents[1]].router = crate::map_dynamic::Router::new(Some(car));
        world.humans[residents[1]].work = Some(Work::new(workplace, WorkKind::Worker, 0.0));

        test.g.write::<GameTime>().tick.0 = 0;
        hourly_check(&mut test.g);
        assert_eq!(test.g.get(residents[0]).unwrap().home.house, neighbor);
        assert!(test.g.get(residents[1]).is_none());
        assert!(test.g.get(car).is_none());
        assert!(test.g.read::<ParkingManagement>().is_spot_free(spot));
        assert!(test.g.get(company).unwrap().workers.0.is_empty());
        let market = test.g.read::<Market>();
        for (_, item) in market.iter() {
            assert!(item.buy_order(emigrant_soul).is_none());
            assert!(item.sell_order(emigrant_soul).is_none());
            assert!(item.capital(emigrant_soul).is_none());
        }
        assert_eq!(
            market
                .iter()
                .find(|(item, _)| **item == job)
                .unwrap()
                .1
                .sell_order(company_soul)
                .unwrap()
                .qty,
            jobs_before + 1
        );
        drop(market);

        let infos = test.g.read::<BuildingInfos>();
        assert!(infos.get(house).unwrap().inside.is_empty());
        assert!(infos.owner(house).is_none());
        assert!(infos.building_owned_by(emigrant_soul).is_none());
        drop(infos);
        for _ in 0..12 {
            hourly_check(&mut test.g);
        }
        assert!(test.g.map().is_ruined(house));
        assert!(!test
            .g
            .read::<residence::Residences>()
            .by_building
            .contains_key(&house));
        assert!(test.g.read::<BuildingInfos>().get(house).is_none());
    }

    #[test]
    fn af2_orphaned_growable_house_is_abandoned_on_the_next_growth_pass() {
        let mut test = street();
        test.g.use_curb_only_benchmark_parking();
        let lot = front_lot(&test.g);
        let home = grow_house(&mut test.g, lot);
        let road = test.g.map().get(home).unwrap().connected_road.unwrap();
        let resident = crate::souls::human::spawn_human(&mut test.g, home).unwrap();
        assert!(test.g.get(resident).is_some());
        let other = test.build_house_near(vec2(275.0, 125.0));
        assert_eq!(test.g.map().get(other).unwrap().connected_road, Some(road));

        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL - 1;
        test.apply(&[WorldCommand::MapRemoveRoad(road)]);
        assert!(test.g.map().get(home).unwrap().is_orphaned());
        assert!(!test.g.read::<residence::Residences>().is_abandoned(home));
        assert!(!residence::due(GROWTH_INTERVAL));

        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
        growth_update(&mut test.g);
        crate::utils::scheduler::drain_commands(&mut test.g);

        let residences = test.g.read::<residence::Residences>();
        assert!(residences.is_abandoned(home));
        assert!(!residences.is_abandoned(other));
        assert!(test.g.get(resident).is_none());
        let infos = test.g.read::<BuildingInfos>();
        assert!(infos.get(home).unwrap().residents.is_empty());
    }

    #[test]
    fn p1b_carless_resident_walks_to_work() {
        let mut test = street();
        residential_demand(&test.g, 40.0);
        let west = test.build_house_near(vec2(175.0, 125.0));
        let east = test.build_house_near(vec2(275.0, 125.0));
        for _ in 0..2 {
            add_souls_to_empty_buildings(&mut test.g);
        }
        let (human, home) = test
            .g
            .world()
            .humans
            .iter()
            .find_map(|(id, human)| {
                human
                    .router
                    .personal_car
                    .is_none()
                    .then_some((id, human.home.house))
            })
            .expect("a deterministic carless resident");
        let workplace = if home == west { east } else { west };
        let human_ent = &mut test.g.world_mut_unchecked().humans[human];
        human_ent.work = Some(Work::new(workplace, WorkKind::Worker, 0.0));
        human_ent.decision.kind =
            crate::souls::human::HumanDecisionKind::GoTo(Destination::Building(workplace));
        for _ in 0..10_000 {
            test.tick_fast();
            if test.g.get(human).unwrap().location
                == crate::transportation::Location::Building(workplace)
            {
                return;
            }
        }
        panic!("carless resident did not reach work");
    }

    #[test]
    fn p1b_parking_retry_keeps_car_when_a_spot_is_available_farther_away() {
        let mut test = street();
        let house = test.build_house_near(vec2(175.0, 125.0));
        let human = crate::souls::human::spawn_human(&mut test.g, house).unwrap();
        let car = test.g.get(human).unwrap().router.personal_car.unwrap();
        let destination = test.g.map().get(house).unwrap().door_pos;
        let spots = fill_parking(&test.g, destination, 100.0);
        assert!(!spots.is_empty());
        test.g.world_mut_unchecked().humans[human]
            .router
            .target_dest = Some(Destination::Outside(destination));
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::routing_changed_system(world, resources);
        crate::utils::scheduler::drain_commands(&mut test.g);
        let router = &test.g.get(human).unwrap().router;
        assert!(router.last_error.is_none());
        assert_eq!(router.personal_car, Some(car));
        assert!(test.g.get(car).is_some());
        for spot in spots {
            test.g.write::<ParkingManagement>().free(spot);
        }
    }

    fn fill_parking(
        sim: &Simulation,
        destination: geom::Vec3,
        radius: f32,
    ) -> Vec<SpotReservation> {
        let map = sim.map();
        let mut parking = sim.write::<ParkingManagement>();
        let mut spots = vec![];
        while let Ok(spot) = parking.reserve_near_radius(destination, &map, radius) {
            spots.push(spot);
        }
        spots
    }

    #[test]
    fn p1b_mid_trip_parking_failure_walks() {
        let mut test = street();
        residential_demand(&test.g, 40.0);
        let house = test.build_house_near(vec2(175.0, 125.0));
        let workplace = test.build_house_near(vec2(275.0, 125.0));
        add_souls_to_empty_buildings(&mut test.g);
        let (human, body) = test
            .g
            .world()
            .humans
            .iter()
            .find(|(_, h)| h.home.house == house)
            .unwrap();
        let car = body
            .router
            .personal_car
            .expect("fixture resident has a car");
        crate::transportation::unpark(&mut test.g, car);
        let car_pos = test.g.get(car).unwrap().trans.pos;
        test.g
            .write::<BuildingInfos>()
            .get_out(house, SoulID::Human(human));
        let body = &mut test.g.world_mut_unchecked().humans[human];
        body.location = crate::transportation::Location::Vehicle(car);
        body.router.target_dest = Some(Destination::Building(workplace));
        body.decision.kind =
            crate::souls::human::HumanDecisionKind::GoTo(Destination::Building(workplace));
        let destination = test.g.map().get(workplace).unwrap().door_pos;
        let spots = fill_parking(&test.g, destination, 400.0);
        let (world, resources) = test.g.world_res();
        crate::map_dynamic::routing_changed_system(world, resources);
        crate::utils::scheduler::drain_commands(&mut test.g);
        let body = test.g.get(human).unwrap();
        assert!(body.router.last_error.is_none());
        assert!(body.router.personal_car.is_none());
        assert_eq!(body.location, crate::transportation::Location::Outside);
        assert_eq!(body.trans.pos, car_pos);
        assert!(body.collider.is_some());
        assert!(test.g.get(car).is_none());
        for spot in spots {
            test.g.write::<ParkingManagement>().free(spot);
        }
        for _ in 0..10_000 {
            test.tick_fast();
            if test.g.get(human).unwrap().location
                == crate::transportation::Location::Building(workplace)
            {
                return;
            }
        }
        panic!("resident did not reach the destination after leaving the car");
    }

    fn front_lot(sim: &Simulation) -> LotID {
        sim.map()
            .lots()
            .values()
            .min_by_key(|lot| OrderedFloat(lot.shape.center().distance2(vec2(170.0, 125.0))))
            .unwrap()
            .id
    }

    fn grow_house(sim: &mut Simulation, lot: LotID) -> BuildingID {
        sim.place_zoned_growable(
            lot,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low,
            },
        )
        .unwrap()
        .building
    }

    fn restored_lot(map: &Map, origin: OBB) -> RoadID {
        map.lots()
            .values()
            .find(|lot| {
                lot.shape
                    .corners
                    .iter()
                    .zip(origin.corners)
                    .all(|(actual, expected)| actual.is_close(expected, 0.001))
            })
            .expect("lot restored at the original footprint")
            .parent
    }

    #[test]
    fn p1b_zoned_growth_obeys_demand_quota_and_clusters() {
        let Some(mut test) = legacy_street("p1b_zoned_growth_obeys_demand_quota_and_clusters") else {
            return;
        };
        let anchor = test.build_house_near(vec2(175.0, 125.0));
        let (nearest, total, zones) = {
            let map = test.g.map();
            let anchor = map.get(anchor).unwrap().obb.center();
            let mut zones = map
                .lots()
                .keys()
                .map(|id| {
                    (
                        id,
                        ZoneCell {
                            kind: ZoneKind::Residential,
                            density: Density::High,
                        },
                    )
                })
                .collect::<Vec<_>>();
            zones.sort_unstable_by_key(|&(id, _)| {
                (
                    OrderedFloat(map.get(id).unwrap().shape.center().distance2(anchor)),
                    id,
                )
            });
            (map.get(zones[0].0).unwrap().shape, map.lots().len(), zones)
        };
        let money = test.g.read::<crate::economy::Government>().money;
        paint_growth_area(&test.g, zones[0].1);
        residential_demand(&test.g, 5.0);
        grow_zoned_lots(&mut test.g, 0, zones.clone());
        assert_eq!(test.g.map().lots().len(), total);
        residential_demand(&test.g, 21.0);
        grow_zoned_lots(&mut test.g, 0, zones);
        let residences = test.g.read::<residence::Residences>();
        assert_eq!(residences.by_building.len(), 2);
        let map = test.g.map();
        assert_eq!(map.lots().len(), total - 1);
        assert!(map
            .buildings()
            .iter()
            .any(|(id, building)| { id != anchor && building.obb.center() == nearest.center() }));
        for (&id, home) in &residences.by_building {
            if id != anchor {
                assert_eq!(
                    (home.density, home.level, home.capacity),
                    (Density::High, 1, 4)
                );
                assert!(map.lot_origin(id).is_some());
                assert!(test.g.read::<BuildingInfos>().get(id).is_some());
            }
        }
        assert_eq!(test.g.read::<crate::economy::Government>().money, money);
    }

    #[test]
    fn p9_decline_retains_the_lot_until_clearance() {
        let mut test = street();
        let lot = front_lot(&test.g);
        let origin = test.g.map().get(lot).unwrap().shape;
        let house = grow_house(&mut test.g, lot);
        residential_demand(&test.g, 0.0);
        test.g.write::<GameTime>().tick.0 = 0;
        serve_house(&mut test.g, house);
        for _ in 0..23 {
            hourly_check(&mut test.g);
        }
        assert!(!test.g.read::<residence::Residences>().is_abandoned(house));
        hourly_check(&mut test.g);
        assert!(test.g.read::<residence::Residences>().is_abandoned(house));
        residential_demand(&test.g, 40.0);
        add_souls_to_empty_buildings(&mut test.g);
        assert!(test.g.world().humans.is_empty());
        for _ in 0..11 {
            hourly_check(&mut test.g);
        }
        assert!(test.g.map().get(house).is_some());
        hourly_check(&mut test.g);
        assert!(test.g.map().is_ruined(house));
        assert!(test.g.map().lot_origin(house).is_some());
        clear_fixture_ruin(&mut test, house);
        assert!(test.g.map().get(house).is_none());
        assert!(test.g.map().lot_origin(house).is_none());
        assert!(!test
            .g
            .read::<residence::Residences>()
            .by_building
            .contains_key(&house));
        restored_lot(&test.g.map(), origin);
    }

    fn clear_fixture_ruin(test: &mut TestCtx, site: BuildingID) {
        use crate::souls::demolition::{demolition_quote, demolition_update};
        let quote = demolition_quote(&test.g, site).unwrap().quote;
        test.g.apply_commands([&WorldCommand::MapStartDemolition { site, quote }]);
        test.g.write::<GameTime>().tick.0 += u64::from(quote.minutes) * prototypes::TICKS_PER_MINUTE;
        demolition_update(&mut test.g);
    }

    #[test]
    fn p1b_player_removal_restores_saved_lot_after_road_split_or_merge() {
        for merge in [false, true] {
            let mut test = street();
            let lot = front_lot(&test.g);
            let origin = test.g.map().get(lot).unwrap().clone();
            let house = grow_house(&mut test.g, lot);
            let encoded = Bincode::encode(&test.g).unwrap();
            test.g = Bincode::decode(&encoded).unwrap();
            let road = {
                let mut map = test.g.map_mut();
                let (_, spur) = map
                    .make_connection(
                        MapProject {
                            pos: vec3(285.0, 100.0, 0.0),
                            kind: crate::map::ProjectKind::Road(origin.parent),
                        },
                        MapProject::ground(vec3(285.0, 40.0, 0.0)),
                        None,
                        &LanePatternBuilder::default().sidewalks(false).build(),
                    )
                    .unwrap();
                let junction = map.remove_road(spur).unwrap().src;
                if merge {
                    let roads = &map.get(junction).unwrap().roads;
                    let (a, b) = (roads[0], roads[1]);
                    map.merge_road(a, b).unwrap()
                } else {
                    map.get(house).unwrap().connected_road.unwrap()
                }
            };
            assert_ne!(road, origin.parent);
            clear_fixture_ruin(&mut test, house);
            assert_eq!(restored_lot(&test.g.map(), origin.shape), road);
        }
    }

    #[test]
    fn p1b_orphaned_company_restores_lot_after_frontage_rebuilt() {
        let mut test = street();
        let lot = front_lot(&test.g);
        let origin = test.g.map().get(lot).unwrap().clone();
        let store = prototypes::GoodsCompanyID::new("commercial-l1");
        let kind = BuildingKind::GoodsCompany(store);
        let building = test.g.map_mut().place_growable(lot, kind).unwrap();
        on_growable_placed(&test.g, building, kind);
        add_souls_to_empty_buildings(&mut test.g);
        let company = test.g.read::<BuildingInfos>().owner(building).unwrap();
        test.apply(&[WorldCommand::MapRemoveRoad(origin.parent)]);
        let replacement = test
            .g
            .map_mut()
            .make_connection(
                MapProject::ground(vec3(100.0, 100.0, 0.0)),
                MapProject::ground(vec3(400.0, 100.0, 0.0)),
                None,
                &LanePatternBuilder::default().build(),
            )
            .unwrap()
            .1;
        assert_ne!(replacement, origin.parent);
        assert!(test.g.map().lots().values().all(|lot| {
            !lot.shape
                .corners
                .iter()
                .zip(origin.shape.corners)
                .all(|(actual, expected)| actual.is_close(expected, 0.001))
        }));
        assert!(test.g.read::<ZoneGrid>().cells().is_empty());
        assert!(due(GROWTH_INTERVAL));
        test.g.write::<GameTime>().tick.0 = GROWTH_INTERVAL;
        growth_update(&mut test.g);
        crate::utils::scheduler::drain_commands(&mut test.g);
        assert!(test.g.map().get(building).is_none());
        assert_eq!(restored_lot(&test.g.map(), origin.shape), replacement);
        assert!(test.g.world().companies.is_empty());
        assert!(test
            .g
            .read::<BuildingInfos>()
            .building_owned_by(company)
            .is_none());
        assert!(
            test.g.read::<GrowthCache>().zones.is_empty(),
            "orphan cleanup should leave the lot cache empty without zones"
        );
    }
}
