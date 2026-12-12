use super::*;
use std::collections::VecDeque;

// 0xff is reserved by bincode's varint encoding and cannot start a legacy map length.
const BAY_ROUTE_WORK: &[u8] = b"\xff\x01";

#[derive(Default, Serialize, Deserialize)]
#[serde(bound(deserialize = "K: Ord + Deserialize<'de>"))]
pub(super) struct RouteWork<K: Ord = BayKey> {
    #[serde(deserialize_with = "decode_departures")]
    pub(super) departures: BTreeMap<K, DepartureSearch>,
    #[serde(deserialize_with = "decode_request_work")]
    pub(super) requests: BTreeMap<RequestKey, ()>,
    attribution: Option<AttributionSearch>,
    pub(super) contested_assignments: u64,
    #[serde(skip)]
    pub(super) cleanup: SearchCleanup,
}

#[derive(Default)]
pub(super) struct SearchCleanup(VecDeque<DriveSearch>);

impl SearchCleanup {
    fn retire(&mut self, search: DriveSearch) {
        if search.has_cleanup() {
            self.0.push_back(search);
        }
    }

    pub(super) fn drain(&mut self) {
        // Each successful relaxation can add both a cost entry and a heap entry.
        // Match their maximum growth across the dispatch and attribution allowances.
        for _ in 0..2 * ROUTE_WORK * (MAX_ATTEMPTS + 1) {
            let Some(search) = self.0.front_mut() else {
                break;
            };
            if !search.discard_one() {
                self.0.pop_front();
            }
        }
    }
}

fn decode_departures<'de, K: Ord + Deserialize<'de>, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<K, DepartureSearch>, D::Error> {
    decode_unique_map(
        d,
        DecodeLimits::current().buildings.saturating_mul(MAX_LIST),
    )
}

fn decode_request_work<'de, D: Deserializer<'de>>(
    d: D,
) -> Result<BTreeMap<RequestKey, ()>, D::Error> {
    decode_unique_map(d, DecodeLimits::current().buildings)
}

impl RouteWork {
    pub(super) fn encode(&self, output: &mut impl io::Write) -> io::Result<()> {
        output.write_all(BAY_ROUTE_WORK)?;
        Bincode::encode_writer(self, output)
    }

    pub(super) fn decode(
        bytes: &[u8],
        depots: &BTreeMap<BuildingID, GarbageDepot>,
    ) -> io::Result<Self> {
        if let Some(bytes) = bytes.strip_prefix(BAY_ROUTE_WORK) {
            return Bincode::decode_bounded(bytes);
        }
        let legacy: RouteWork<BuildingID> = Bincode::decode_bounded(bytes)?;
        // A shared cursor could include rejections from any bay. Keep it
        // only when the old record identifies its owner unambiguously.
        let departures = legacy
            .departures
            .into_iter()
            .filter(|(site, _)| depots.get(site).is_none_or(|depot| depot.bays.len() <= 1))
            .map(|(site, search)| ((site, 0), search))
            .collect();
        Ok(Self {
            departures,
            requests: legacy.requests,
            attribution: legacy.attribution,
            contested_assignments: legacy.contested_assignments,
            cleanup: legacy.cleanup,
        })
    }

    pub(super) fn is_empty(&self) -> bool {
        self.departures.is_empty()
            && self.requests.is_empty()
            && self.attribution.is_none()
            && self.contested_assignments == 0
    }

    pub(super) fn discard_request(&mut self, key: RequestKey) {
        self.requests.remove(&key);
        if self
            .attribution
            .as_ref()
            .is_some_and(|search| search.request == key)
        {
            if let Some(proof) = self.attribution.take().and_then(|search| search.proof) {
                proof.retire(&mut self.cleanup);
            }
        }
    }

    pub(super) fn discard_departure(&mut self, bay: BayKey) {
        if let Some((_, proof)) = self
            .departures
            .remove(&bay)
            .and_then(|search| search.pending)
        {
            proof.retire(&mut self.cleanup);
        }
    }

    pub(super) fn restart_attribution(&mut self) {
        if let Some(mut search) = self.attribution.take() {
            search.retire_proof(&mut self.cleanup);
        }
    }

    pub(super) fn validate(&self, fleet: &GarbageFleet, map: &Map) -> bool {
        let revision = fleet.access_changes.revision;
        self.departures.iter().all(|(&(site, bay), search)| {
            fleet
                .depots
                .get(&site)
                .is_some_and(|depot| usize::from(bay) < depot.bays.len())
                && search
                    .pending
                    .as_ref()
                    .is_none_or(|(_, proof)| search.revision != revision || proof.valid_on(map))
        }) && self.attribution.as_ref().is_none_or(|search| {
            self.requests.contains_key(&search.request)
                && search.index <= search.providers.len()
                && search
                    .proof
                    .as_ref()
                    .is_none_or(|proof| search.revision != revision || proof.valid_on(map))
        })
    }

    pub(super) fn restore_distances(&mut self, map: &Map, revision: u64) {
        for search in self
            .departures
            .values_mut()
            .filter(|search| search.revision == revision)
        {
            if let Some((_, proof)) = &mut search.pending {
                proof.search.restore_distance(map);
            }
        }
        if let Some(proof) = self
            .attribution
            .as_mut()
            .filter(|search| search.revision == revision)
            .and_then(|search| search.proof.as_mut())
        {
            proof.search.restore_distance(map);
        }
    }
}

#[derive(Default, Serialize, Deserialize)]
pub(super) struct DepartureSearch {
    cells_after: Option<Cell>,
    request_after: Option<RequestKey>,
    pub(super) pending: Option<(RequestKey, RoundTrip)>,
    pub(super) revision: u64,
}

pub(super) struct CandidateBatch {
    pub(super) requests: Vec<RequestKey>,
    last_cell: Option<Cell>,
    more_cells: bool,
    more_requests: bool,
}

impl DepartureSearch {
    pub(super) fn candidates(
        &self,
        waste: &WasteBook,
        center: Vec2,
        radius: f32,
    ) -> CandidateBatch {
        let (left, bottom) = cell(center - Vec2::splat(radius), CELL);
        let (right, top) = cell(center + Vec2::splat(radius), CELL);
        let after = self
            .cells_after
            .filter(|after| ((left, bottom)..(right, top)).contains(after));
        let start = after.map_or(std::ops::Bound::Included((left, bottom)), Excluded);
        let end = std::ops::Bound::Included((right, top));
        let mut cells = waste.request_cells.range((start, end));
        let mut queues = Vec::new();
        let mut heads = BinaryHeap::new();
        let mut last_cell = None;
        for (&key, bucket) in cells.by_ref().take(SCAN_CELLS) {
            last_cell = Some(key);
            // Count skipped cells too. Their rows may lie outside the catchment.
            if !(bottom..=top).contains(&key.1) {
                continue;
            }
            let mut entries =
                bucket.range((self.request_after.map_or(Unbounded, Excluded), Unbounded));
            if let Some(&head) = entries.next() {
                heads.push(Reverse((head, queues.len())));
                queues.push(entries);
            }
        }
        let mut requests = Vec::new();
        while requests.len() < STOP_CANDIDATES {
            let Some(Reverse((head, queue))) = heads.pop() else {
                break;
            };
            requests.push(head);
            if let Some(&next) = queues[queue].next() {
                heads.push(Reverse((next, queue)));
            }
        }
        CandidateBatch {
            requests,
            last_cell,
            more_cells: cells.next().is_some(),
            more_requests: !heads.is_empty(),
        }
    }

    pub(super) fn rejected(&mut self, request: RequestKey) {
        self.request_after = self.request_after.max(Some(request));
    }

    pub(super) fn finish_batch(&mut self, batch: &CandidateBatch) {
        if !batch.more_requests {
            self.request_after = None;
            self.cells_after = batch.last_cell.filter(|_| batch.more_cells);
        }
    }
}

#[derive(Serialize, Deserialize)]
pub(super) struct RoundTrip {
    search: DriveSearch,
    going: Option<(u64, f32, DriveLeg)>,
}

impl RoundTrip {
    pub(super) fn new(from: DirectedLaneAnchor, to: DirectedLaneAnchor) -> Self {
        Self {
            search: DriveSearch::new(from, to),
            going: None,
        }
    }

    pub(super) fn matches(
        &self,
        from: DirectedLaneAnchor,
        to: DirectedLaneAnchor,
        back: DirectedLaneAnchor,
    ) -> bool {
        self.going.as_ref().map_or_else(
            || self.search.matches(from, to),
            |(_, _, going)| going.from == from && going.to == to && self.search.matches(to, back),
        )
    }

    pub(super) fn advance(
        &mut self,
        map: &Map,
        to: DirectedLaneAnchor,
        back: DirectedLaneAnchor,
        radius: f32,
        work: &mut AccessBudget,
        cleanup: &mut SearchCleanup,
    ) -> Result<((u64, f32, DriveLeg), (u64, DriveLeg)), AccessError> {
        if self.going.is_none() {
            work.charge(1)?;
            let from = self.search.departure();
            let route = self.search.advance_measured(map, work)?;
            let going = finish_leg(from, to, route)?;
            if going.1 > radius {
                return Err(AccessError::NoReturnLoop);
            }
            self.going = Some(going);
            cleanup.retire(std::mem::replace(
                &mut self.search,
                DriveSearch::new(to, back),
            ));
        }

        work.charge(1)?;
        let route = self.search.advance_measured(map, work)?;
        let (ticks, _, returning) = finish_leg(to, back, route)?;
        Ok((self.going.take().unwrap(), (ticks, returning)))
    }

    pub(super) fn retire(self, cleanup: &mut SearchCleanup) {
        cleanup.retire(self.search);
    }

    fn valid_on(&self, map: &Map) -> bool {
        self.search.valid_on(map)
            && self.going.as_ref().is_none_or(|(_, metres, leg)| {
                metres.is_finite() && *metres >= 0.0 && valid_leg(map, leg)
            })
    }
}

#[derive(Serialize, Deserialize)]
struct AttributionSearch {
    revision: u64,
    request: RequestKey,
    #[serde(
        deserialize_with = "crate::world_command::bounded_command_vec::<_, _, PROVIDER_CANDIDATES>"
    )]
    providers: Vec<BuildingID>,
    index: usize,
    proof: Option<RoundTrip>,
}

impl AttributionSearch {
    fn retire_proof(&mut self, cleanup: &mut SearchCleanup) {
        if let Some(proof) = self.proof.take() {
            proof.retire(cleanup);
        }
    }
}

fn attribution_providers(map: &Map, fleet: &GarbageFleet, position: Vec2) -> Vec<BuildingID> {
    let center = cell(position, CELL);
    let mut cells = Vec::new();
    for x in center.0 - 8..=center.0 + 8 {
        for y in center.1 - 8..=center.1 + 8 {
            if let Some(depots) = fleet.provider_cells.get(&(x, y)) {
                let min = Vec2::new(x as f32 * CELL, y as f32 * CELL);
                let nearest = position.max(min).min(min + Vec2::splat(CELL));
                cells.push((OrderedFloat(position.distance2(nearest)), (x, y), depots));
            }
        }
    }
    cells.sort_unstable_by_key(|&(distance, coord, _)| (distance, coord));
    let mut candidates: Vec<_> = cells
        .into_iter()
        .flat_map(|(_, _, depots)| depots.iter().copied())
        .take(PROVIDER_CANDIDATES)
        .filter_map(|site| {
            let depot = map.get(site)?;
            let proto = prototype(depot)?.0;
            let distance = depot.door_pos.xy().distance2(position);
            (distance <= proto.radius_m * proto.radius_m).then_some((OrderedFloat(distance), site))
        })
        .collect();
    candidates.sort_unstable();
    candidates.into_iter().map(|(_, site)| site).collect()
}

pub(super) fn attribute_requests(
    map: &Map,
    fleet: &mut GarbageFleet,
    waste: &mut WasteBook,
    work: &mut AccessBudget,
) {
    // All newly thresholded requests share this allowance. The head keeps
    // both its provider position and any partially reconstructed route.
    const PROVIDER_SCAN_WORK: usize = 17 * 17 + PROVIDER_CANDIDATES;

    while let Some((&key @ (overdue, site), _)) = fleet.routes.requests.first_key_value() {
        if work.charge(1).is_err() {
            break;
        }
        let building = map.get(site);
        let Some(request) = waste
            .sites
            .get_mut(&site)
            .and_then(|site| site.request.as_mut())
            .filter(|request| {
                request.overdue_since == overdue
                    && !request.attributed_by_route
                    && !request.outcome_booked
            })
        else {
            fleet.routes.discard_request(key);
            continue;
        };
        let Some(building) = building.filter(|building| map.is_open_site(building.id)) else {
            fleet.routes.discard_request(key);
            continue;
        };

        let revision = fleet.access_changes.revision;
        let mut search = match fleet.routes.attribution.take() {
            Some(search) if search.request == key && search.revision == revision => search,
            stale => {
                if let Some(proof) = stale.and_then(|search| search.proof) {
                    proof.retire(&mut fleet.routes.cleanup);
                }
                if work.charge(PROVIDER_SCAN_WORK).is_err() {
                    break;
                }
                AttributionSearch {
                    revision,
                    request: key,
                    providers: attribution_providers(map, fleet, building.door_pos.xy()),
                    index: 0,
                    proof: None,
                }
            }
        };
        let mut reachable = false;
        while let Some(&provider) = search.providers.get(search.index) {
            if work.charge(1).is_err() {
                break;
            }
            let apron = fleet
                .depots
                .get(&provider)
                .and_then(|depot| depot.bays.first())
                .map(|bay| &bay.apron);
            let Some((apron, (proto, spec))) = apron.zip(map.get(provider).and_then(prototype))
            else {
                search.index += 1;
                search.retire_proof(&mut fleet.routes.cleanup);
                continue;
            };
            let Some(to) = dwell_anchor(map, building.door_pos, spec.max_stop_dwell_s) else {
                search.index += 1;
                search.retire_proof(&mut fleet.routes.cleanup);
                continue;
            };
            if search
                .proof
                .as_ref()
                .is_none_or(|proof| !proof.matches(apron.departure, to, apron.arrival))
            {
                search.retire_proof(&mut fleet.routes.cleanup);
                search.proof = Some(RoundTrip::new(apron.departure, to));
            }
            match search.proof.as_mut().unwrap().advance(
                map,
                to,
                apron.arrival,
                proto.radius_m,
                work,
                &mut fleet.routes.cleanup,
            ) {
                Ok(_) => {
                    reachable = true;
                    break;
                }
                Err(AccessError::WorkLimit) => break,
                Err(_) => {
                    search.index += 1;
                    search.retire_proof(&mut fleet.routes.cleanup);
                }
            }
        }
        if reachable {
            // Item 3 fix: use the successful candidate index, not first().
            request.provider = search.providers.get(search.index).copied();
            request.reachable = true;
            search.retire_proof(&mut fleet.routes.cleanup);
            fleet.routes.discard_request(key);
        } else if search.index == search.providers.len() {
            // All providers exhausted: mark as unreachable. No depot serves it, so
            // clear the provider rather than naming the first unreachable one.
            request.provider = None;
            request.reachable = false;
            search.retire_proof(&mut fleet.routes.cleanup);
            fleet.routes.discard_request(key);
        } else {
            fleet.routes.attribution = Some(search);
            break;
        }
    }
}
