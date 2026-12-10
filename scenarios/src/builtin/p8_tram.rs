//! TRAM-TRE0: pins, GATE G-B0, GATE G-C0 and corridor selection for the Lesce Town tram
//! qualification (plan P8-TRAM.md section 7). Nothing here scores an arm.
//!
//! Every gate runs on a disposable copy loaded from the pinned slot. The only state
//! this module reads without a command is through [`TransitLoadObserver`], which takes
//! `&Simulation` and therefore cannot change a hash.

use crate::ScenarioCtx;
use geom::{Vec2, Vec3};
use prototypes::{GameTime, Tick, TICKS_PER_HOUR, TICKS_PER_REALTIME_SECOND};
use serde::Serialize;
use simulation::map::road_edit::{
    preview_road_upgrade, road_edit_stamp, take_rejection_site, RoadUpgrade, RoadUpgradePreview,
};
use simulation::map::{
    IntersectionID, LaneKind, LanePattern, LanePatternBuilder, RoadID, MAX_WATER_BATCH_WORK,
};
use simulation::map_dynamic::transit::{simulation_elapsed_ticks, ModeSpec, ServiceMode};
use simulation::map_dynamic::{Destination, LineID, RoutingStep, StopID, Transit};
use simulation::transportation::{Location, VehicleState};
use simulation::utils::scheduler::SeqSchedule;
use simulation::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};
use simulation::{HumanID, Simulation, SlotId, SnapshotRevision};
use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::Path;
use std::process::{Command, Stdio};

/// Walk radius of the eligibility rule (plan section 7, frozen parameters).
pub const WALK_RADIUS_M: f32 = 400.0;
pub const MIN_STOPS: usize = 5;
pub const MAX_STOPS: usize = 7;
/// Fleet of both G-C0 tapes (`TransitSetVehicles{4}`).
pub const TAPE_FLEET: u8 = 4;
/// Mean of the generator's uniform `0.8..1.6` m/s walking speed.
pub const MEAN_WALK_SPEED_MPS: f32 = 1.2;
/// Shortest road that can host a tram stop with a 20 m margin at both ends.
const MIN_ROAD_M: f32 = 50.0;
const STOP_MARGIN_M: f32 = 20.0;
const CYCLE_MIN_M: f32 = 1_000.0;
const CYCLE_MAX_M: f32 = 2_800.0;
const CYCLE_MIN_ROADS: usize = 4;
const CYCLE_MAX_ROADS: usize = 24;
/// Upper bound on DFS expansions while enumerating cycles; the result records whether it was hit.
const CYCLE_WORK: usize = 3_000_000;
const CYCLE_KEEP: usize = 400;
pub const CANDIDATES: usize = 6;

pub fn load_slot(root: &Path, slot: &str) -> Result<Simulation, String> {
    ScenarioCtx::initialize();
    let id = SlotId::new(slot).map_err(|error| error.to_string())?;
    Simulation::load_from_slot(root, &id).map_err(|error| format!("{}: {error}", root.display()))
}

/// Digest of arbitrary bytes. Shells out like `perf_scale` so no hashing dependency is added.
pub fn sha256(bytes: &[u8]) -> Result<String, String> {
    let mut child = Command::new("sha256sum")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|error| format!("start sha256sum: {error}"))?;
    child
        .stdin
        .take()
        .ok_or("missing sha256sum input")?
        .write_all(bytes)
        .map_err(|error| error.to_string())?;
    let output = child
        .wait_with_output()
        .map_err(|error| error.to_string())?;
    let text = String::from_utf8_lossy(&output.stdout);
    let digest = text.split_whitespace().next().unwrap_or_default();
    if output.status.success() && digest.len() == 64 {
        Ok(digest.to_owned())
    } else {
        Err("sha256sum failed".into())
    }
}

pub fn tape_digest(tape: &[WorldCommand]) -> Result<String, String> {
    sha256(&serde_json::to_vec(tape).map_err(|error| error.to_string())?)
}

pub fn hashes_digest(sim: &Simulation) -> Result<String, String> {
    sha256(&serde_json::to_vec(&sim.hashes()).map_err(|error| error.to_string())?)
}

// ---------------------------------------------------------------------------------------
// GATE G-B0
// ---------------------------------------------------------------------------------------

#[derive(Debug, Serialize)]
pub struct BusLaneMeasurement {
    pub road: String,
    pub bus_lanes_before: usize,
    /// `preview_road_upgrade` of the bus-lane pattern.
    pub preview_rejection: Option<String>,
    /// The authoritative `MapUpgradeRoad` command.
    pub command_accepted: bool,
    pub command_rejection: Option<String>,
    pub bus_lanes_after: usize,
    pub bus_lane_authorable: bool,
}

fn bus_lanes(sim: &Simulation) -> usize {
    sim.map()
        .lanes()
        .values()
        .filter(|lane| lane.kind == LaneKind::Bus)
        .count()
}

/// Submit a bus-lane `MapUpgradeRoad` through the authoritative command on `sim`.
/// The quote and stamp come from a legal stock edit of the same road, so only the
/// pattern differs from an accepted request.
pub fn measure_bus_lane(sim: &mut Simulation) -> Result<BusLaneMeasurement, String> {
    let target = {
        let map = sim.map();
        map.roads()
            .iter()
            .filter(|(_, road)| !road.is_walking_path() && road.length() >= MIN_ROAD_M)
            .find_map(|(id, road)| {
                let pattern = road.pattern(map.lanes());
                let two_way_driving = [&pattern.lanes_forward, &pattern.lanes_backward]
                    .iter()
                    .all(|side| side.iter().any(|&(kind, _)| kind == LaneKind::Driving));
                (two_way_driving && !pattern.local_one_way && !pattern.has_tram())
                    .then_some((id, pattern))
            })
            .ok_or("no two-way driving road to measure a bus lane on")?
    };
    let (road, stock) = target;
    let mut bus = stock.clone();
    let lane = bus
        .lanes_forward
        .iter_mut()
        .find(|(kind, _)| *kind == LaneKind::Driving)
        .ok_or("no forward driving lane")?;
    lane.0 = LaneKind::Bus;

    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let stamp = road_edit_stamp(sim, road, &mut budget).map_err(|error| format!("{error:?}"))?;
    let quote = preview_road_upgrade(sim, road, stamp, &RoadUpgrade::Replace(stock), &mut budget)
        .map_err(|error| format!("a stock replace of the road must preview: {error:?}"))?
        .quote;
    let preview_rejection = preview_road_upgrade(
        sim,
        road,
        stamp,
        &RoadUpgrade::Replace(bus.clone()),
        &mut PrepareBudget::for_preview(MAX_WATER_BATCH_WORK),
    )
    .err()
    .map(|reason| format!("{reason:?}"));

    let before = bus_lanes(sim);
    let command = WorldCommand::MapUpgradeRoad {
        road,
        expected: stamp,
        change: RoadUpgrade::Replace(bus),
        quote,
    };
    let (accepted, command_rejection) = submit(sim, &command);
    let after = bus_lanes(sim);
    Ok(BusLaneMeasurement {
        road: format!("{road:?}"),
        bus_lanes_before: before,
        preview_rejection,
        command_accepted: accepted,
        command_rejection,
        bus_lanes_after: after,
        bus_lane_authorable: after > before,
    })
}

/// Apply one command and report (accepted, first rejection).
fn submit(sim: &mut Simulation, command: &WorldCommand) -> (bool, Option<String>) {
    sim.apply_commands([command]);
    let outcomes = sim.read::<CommandOutcomes>();
    let mut rejection = outcomes
        .rejections_for(0)
        .first()
        .map(|(_, reason)| *reason)
        .or_else(|| outcomes.batch_rejection())
        .or_else(|| outcomes.last.first().map(|(_, reason)| *reason))
        .or_else(|| match outcomes.road_edit(0) {
            Some(Err(reason)) => Some(*reason),
            _ => None,
        })
        .map(|reason: Rejection| format!("{reason:?}"));
    if rejection.is_none() {
        rejection = outcomes
            .link_outcomes(0)
            .iter()
            .find_map(|(_, outcome)| outcome.as_ref().err().map(|error| format!("{error:?}")));
    }
    (
        outcomes.accepted.contains(&0) && rejection.is_none(),
        rejection,
    )
}

// ---------------------------------------------------------------------------------------
// Candidates
// ---------------------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize)]
pub struct StopSite {
    pub road: String,
    /// Metres along the road in the travel direction of the loop.
    pub offset_m: f32,
    /// Distance along the loop.
    pub loop_m: f32,
}

#[derive(Clone, Debug)]
pub struct Candidate {
    pub id: usize,
    /// Roads in loop order with the intersection each is entered from.
    pub chain: Vec<(RoadID, IntersectionID)>,
    pub length_m: f32,
    pub sites: Vec<(usize, f32)>,
    pub site_loop_m: Vec<f32>,
    /// Buildings within the walk radius of at least one site (ranking proxy only).
    pub proxy_buildings: usize,
}

#[derive(Debug, Serialize)]
pub struct CandidateSummary {
    pub id: usize,
    pub roads: Vec<String>,
    pub length_m: f32,
    pub stops: Vec<StopSite>,
    pub proxy_buildings: usize,
}

impl Candidate {
    pub fn summary(&self) -> CandidateSummary {
        CandidateSummary {
            id: self.id,
            roads: self
                .chain
                .iter()
                .map(|(road, _)| format!("{road:?}"))
                .collect(),
            length_m: self.length_m,
            stops: self
                .sites
                .iter()
                .zip(&self.site_loop_m)
                .map(|(&(index, offset_m), &loop_m)| StopSite {
                    road: format!("{:?}", self.chain[index].0),
                    offset_m,
                    loop_m,
                })
                .collect(),
            proxy_buildings: self.proxy_buildings,
        }
    }
}

#[derive(Debug, Default, Serialize)]
pub struct CandidateSearch {
    pub roads: usize,
    pub served_roads: usize,
    pub convertible_roads: usize,
    pub preview_rejections: BTreeMap<String, usize>,
    /// "check:condition (Rejection)" -> roads refused there, first refusal per road.
    pub rejection_sites: BTreeMap<String, Vec<String>>,
    pub cycles_found: usize,
    pub work_cap_hit: bool,
    /// Reason -> roads that cannot host a tram edit (structural report when no cycle exists).
    pub rejected_roads: BTreeMap<String, Vec<String>>,
}

/// The tram track pattern the construction tool builds: parking removed, one tram lane
/// inside each sidewalk.
pub fn tram_pattern(mut pattern: LanePattern) -> Option<LanePattern> {
    if pattern.has_tram() {
        return None;
    }
    for side in [&mut pattern.lanes_forward, &mut pattern.lanes_backward] {
        side.retain(|&(kind, _)| kind != LaneKind::Parking);
        let Some((LaneKind::Walking, _)) = side.last() else {
            return None;
        };
        if side.len() < 2 {
            return None;
        }
        side.insert(
            side.len() - 1,
            (LaneKind::Tram, LanePatternBuilder::new().speed_limit),
        );
    }
    Some(pattern)
}

/// Preview a `TramEdit` the way the construction tool does.
pub fn preview_tram_edit(
    sim: &Simulation,
    road: RoadID,
) -> Result<(LanePattern, RoadUpgradePreview), Rejection> {
    preview_tram_edit_at(sim, road).map_err(|(_, reason)| reason)
}

fn preview_tram_edit_at(
    sim: &Simulation,
    road: RoadID,
) -> Result<(LanePattern, RoadUpgradePreview), (&'static str, Rejection)> {
    let pattern = {
        let map = sim.map();
        let road = map
            .roads()
            .get(road)
            .ok_or(("preview_tram_edit:road", Rejection::MissingReference))?;
        tram_pattern(road.pattern(map.lanes())).ok_or((
            "preview_tram_edit:tram_pattern",
            Rejection::InvalidRoadPattern,
        ))?
    };
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let stamp = road_edit_stamp(sim, road, &mut budget)
        .map_err(|reason| (take_rejection_site().unwrap_or("road_edit_stamp"), reason))?;
    let preview = preview_road_upgrade(
        sim,
        road,
        stamp,
        &RoadUpgrade::TramEdit(pattern.clone()),
        &mut budget,
    )
    .map_err(|reason| {
        (
            take_rejection_site().unwrap_or("preview_road_upgrade"),
            reason,
        )
    })?;
    Ok((pattern, preview))
}

/// Unserved legal convertible chains: roads with no stop berth whose `TramEdit` previews,
/// joined into simple loops, ranked by nearby buildings and thinned so candidates differ.
pub fn find_candidates(sim: &Simulation) -> (Vec<Candidate>, CandidateSearch) {
    let mut search = CandidateSearch::default();
    let served: BTreeSet<RoadID> = {
        let transit = sim.read::<Transit>();
        let map = sim.map();
        transit
            .stops
            .keys()
            .filter_map(|stop| transit.stored_stop_lane(stop))
            .filter_map(|(lane, _)| map.lanes().get(lane).map(|lane| lane.parent))
            .collect()
    };
    let mut graph: BTreeMap<IntersectionID, Vec<(RoadID, IntersectionID, f32)>> = BTreeMap::new();
    let roads: Vec<(RoadID, IntersectionID, IntersectionID, f32)> = sim
        .map()
        .roads()
        .iter()
        .map(|(id, road)| (id, road.src, road.dst, road.length()))
        .collect();
    search.roads = roads.len();
    for (id, src, dst, length) in roads {
        if length < MIN_ROAD_M || src == dst {
            search
                .rejected_roads
                .entry("ShortOrSelfLoop".into())
                .or_default()
                .push(format!("{id:?}"));
            continue;
        }
        if served.contains(&id) {
            search.served_roads += 1;
            continue;
        }
        match preview_tram_edit_at(sim, id) {
            Ok(_) => {
                search.convertible_roads += 1;
                graph.entry(src).or_default().push((id, dst, length));
                graph.entry(dst).or_default().push((id, src, length));
            }
            Err((site, reason)) => {
                let reason = format!("{reason:?}");
                search
                    .rejection_sites
                    .entry(format!("{site} ({reason})"))
                    .or_default()
                    .push(format!("{id:?}"));
                search
                    .rejected_roads
                    .entry(reason.clone())
                    .or_default()
                    .push(format!("{id:?}"));
                *search.preview_rejections.entry(reason).or_default() += 1
            }
        }
    }
    // Only the 2-core can lie on a loop.
    loop {
        let leaves: Vec<IntersectionID> = graph
            .iter()
            .filter(|(_, edges)| edges.len() < 2)
            .map(|(&node, _)| node)
            .collect();
        if leaves.is_empty() {
            break;
        }
        for leaf in leaves {
            graph.remove(&leaf);
        }
        let nodes: BTreeSet<IntersectionID> = graph.keys().copied().collect();
        for edges in graph.values_mut() {
            edges.retain(|(_, to, _)| nodes.contains(to));
        }
    }

    let cycles = enumerate_cycles(&graph, &mut search);
    search.cycles_found = cycles.len();
    let map = sim.map();
    let buildings: Vec<Vec2> = map.buildings().values().map(|b| b.door_pos.xy()).collect();
    let mut scored: Vec<Candidate> = cycles
        .into_iter()
        .filter_map(|chain| layout_candidate(sim, chain, &buildings))
        .collect();
    scored.sort_by(|a, b| {
        b.proxy_buildings
            .cmp(&a.proxy_buildings)
            .then(a.length_m.total_cmp(&b.length_m))
            .then_with(|| a.chain[0].0.cmp(&b.chain[0].0))
    });
    // Greedy thinning: a candidate must not share more than half its length with a kept one.
    let mut kept: Vec<Candidate> = Vec::new();
    for candidate in scored {
        let overlaps = kept.iter().any(|other| {
            let shared: f32 = candidate
                .chain
                .iter()
                .enumerate()
                .filter(|(_, (road, _))| other.chain.iter().any(|(r, _)| r == road))
                .map(|(index, _)| road_length(sim, candidate.chain[index].0))
                .sum();
            shared > 0.5 * candidate.length_m
        });
        if !overlaps {
            kept.push(candidate);
        }
        if kept.len() == CANDIDATES {
            break;
        }
    }
    for (id, candidate) in kept.iter_mut().enumerate() {
        candidate.id = id;
    }
    (kept, search)
}

fn road_length(sim: &Simulation, road: RoadID) -> f32 {
    sim.map()
        .roads()
        .get(road)
        .map_or(0.0, |road| road.length())
}

type Edges = BTreeMap<IntersectionID, Vec<(RoadID, IntersectionID, f32)>>;

fn enumerate_cycles(
    graph: &Edges,
    search: &mut CandidateSearch,
) -> Vec<Vec<(RoadID, IntersectionID)>> {
    struct Walk<'a> {
        graph: &'a Edges,
        start: IntersectionID,
        path: Vec<(RoadID, IntersectionID)>,
        nodes: BTreeSet<IntersectionID>,
        length: f32,
        work: usize,
        found: Vec<Vec<(RoadID, IntersectionID)>>,
    }
    impl Walk<'_> {
        fn step(&mut self, at: IntersectionID) {
            for &(road, to, length) in &self.graph[&at] {
                if self.work == 0 || self.found.len() >= CYCLE_KEEP {
                    return;
                }
                self.work -= 1;
                if self.path.iter().any(|&(used, _)| used == road) {
                    continue;
                }
                let total = self.length + length;
                if to == self.start {
                    let first = self.path.first().map(|&(road, _)| road);
                    if self.path.len() + 1 >= CYCLE_MIN_ROADS
                        && total >= CYCLE_MIN_M
                        && first.is_some_and(|first| first < road)
                    {
                        let mut cycle = self.path.clone();
                        cycle.push((road, at));
                        self.found.push(cycle);
                    }
                    continue;
                }
                // The start is the smallest node of its cycle, so each loop is found once per direction.
                if to < self.start
                    || self.nodes.contains(&to)
                    || total > CYCLE_MAX_M
                    || self.path.len() + 1 >= CYCLE_MAX_ROADS
                {
                    continue;
                }
                self.path.push((road, at));
                self.nodes.insert(to);
                self.length = total;
                self.step(to);
                self.length -= length;
                self.nodes.remove(&to);
                self.path.pop();
            }
        }
    }
    let mut work = CYCLE_WORK;
    let mut found = Vec::new();
    for &start in graph.keys() {
        let mut walk = Walk {
            graph,
            start,
            path: Vec::new(),
            nodes: BTreeSet::from([start]),
            length: 0.0,
            work,
            found: Vec::new(),
        };
        walk.step(start);
        work = walk.work;
        found.append(&mut walk.found);
        if work == 0 || found.len() >= CYCLE_KEEP {
            search.work_cap_hit = work == 0;
            break;
        }
    }
    found
}

/// Spread `5..=7` stops evenly around the loop.
fn layout_candidate(
    sim: &Simulation,
    chain: Vec<(RoadID, IntersectionID)>,
    buildings: &[Vec2],
) -> Option<Candidate> {
    let lengths: Vec<f32> = chain
        .iter()
        .map(|&(road, _)| road_length(sim, road))
        .collect();
    let length: f32 = lengths.iter().sum();
    let stops = ((length / 300.0).round() as usize).clamp(MIN_STOPS, MAX_STOPS);
    let mut sites = Vec::new();
    let mut loop_m = Vec::new();
    let map = sim.map();
    let mut positions = Vec::new();
    for k in 0..stops {
        let target = (k as f32 + 0.5) * length / stops as f32;
        let mut start = 0.0;
        let (index, within) = lengths.iter().enumerate().find_map(|(index, &len)| {
            let hit = target < start + len;
            let found = hit.then_some((index, target - start));
            start += len;
            found
        })?;
        let offset = within.clamp(STOP_MARGIN_M, lengths[index] - STOP_MARGIN_M);
        let cumulative: f32 = lengths[..index].iter().sum();
        sites.push((index, offset));
        loop_m.push(cumulative + offset);
        let road = map.roads().get(chain[index].0)?;
        let along = if road.src == chain[index].1 {
            offset
        } else {
            lengths[index] - offset
        };
        positions.push(road.points.point_along(along).xy());
    }
    if loop_m.windows(2).any(|pair| pair[1] - pair[0] < 100.0) {
        return None;
    }
    let near = |building: &Vec2| {
        positions
            .iter()
            .any(|p| p.distance(*building) <= WALK_RADIUS_M)
    };
    Some(Candidate {
        id: 0,
        chain,
        length_m: length,
        sites,
        site_loop_m: loop_m,
        proxy_buildings: buildings.iter().filter(|b| near(b)).count(),
    })
}

// ---------------------------------------------------------------------------------------
// Tapes
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize)]
pub struct CommandRecord {
    pub index: usize,
    pub command: &'static str,
    pub road: Option<String>,
    pub accepted: bool,
    pub rejection: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct TapeRun {
    pub name: &'static str,
    pub candidate: usize,
    pub records: Vec<CommandRecord>,
    pub rejected: usize,
    pub commands: usize,
    pub tape_sha256: String,
    pub final_hashes: BTreeMap<String, u64>,
    pub final_hashes_sha256: String,
    /// The recorded tape replayed on a second fresh copy reaches the same hashes.
    pub replay_equal: Option<bool>,
    pub tram_lanes: usize,
    pub lines: usize,
    pub stops: usize,
    /// Positions of the line's stops in loop order.
    pub stop_positions: Vec<[f32; 3]>,
    #[serde(skip)]
    pub tape: Vec<WorldCommand>,
}

impl TapeRun {
    pub fn passed(&self) -> bool {
        self.rejected == 0 && self.commands > 0 && self.replay_equal != Some(false)
    }
}

struct Recorder {
    tape: &'static str,
    candidate: usize,
    commands: Vec<WorldCommand>,
    records: Vec<CommandRecord>,
    stop_positions: Vec<[f32; 3]>,
}

impl Recorder {
    fn new(tape: &'static str, candidate: usize) -> Self {
        Self {
            tape,
            candidate,
            commands: Vec::new(),
            records: Vec::new(),
            stop_positions: Vec::new(),
        }
    }

    fn run(&mut self, sim: &mut Simulation, command: WorldCommand, road: Option<RoadID>) -> bool {
        let (accepted, rejection) = submit(sim, &command);
        self.records.push(CommandRecord {
            index: self.records.len(),
            command: command_name(&command),
            road: road.map(|road| format!("{road:?}")),
            accepted,
            rejection,
        });
        self.commands.push(command);
        accepted
    }

    fn finish(self, sim: &Simulation) -> Result<TapeRun, String> {
        let final_hashes = sim.hashes();
        let transit = sim.read::<Transit>();
        Ok(TapeRun {
            name: self.tape,
            candidate: self.candidate,
            rejected: self
                .records
                .iter()
                .filter(|record| !record.accepted)
                .count(),
            commands: self.records.len(),
            tape_sha256: tape_digest(&self.commands)?,
            final_hashes_sha256: sha256(
                &serde_json::to_vec(&final_hashes).map_err(|e| e.to_string())?,
            )?,
            final_hashes,
            replay_equal: None,
            tram_lanes: sim
                .map()
                .lanes()
                .values()
                .filter(|lane| lane.kind.is_tram())
                .count(),
            lines: transit.lines.len(),
            stops: transit.stops.len(),
            stop_positions: self.stop_positions,
            records: self.records,
            tape: self.commands,
        })
    }
}

fn command_name(command: &WorldCommand) -> &'static str {
    match command {
        WorldCommand::MapUpgradeRoad { .. } => "MapUpgradeRoad(TramEdit)",
        WorldCommand::TransitAddStop { .. } => "TransitAddStop",
        WorldCommand::TransitAddTramStop { .. } => "TransitAddTramStop",
        WorldCommand::TransitCreateLine { .. } => "TransitCreateLine",
        WorldCommand::TransitSetVehicles { .. } => "TransitSetVehicles",
        _ => "other",
    }
}

fn new_line(sim: &Simulation, before: &BTreeSet<LineID>) -> Option<LineID> {
    sim.read::<Transit>()
        .lines
        .keys()
        .find(|line| !before.contains(line))
}

/// The point and direction of a stop on the lane of `kind` leaving `from` along `road`.
fn stop_pose(
    sim: &Simulation,
    candidate: &Candidate,
    site: usize,
    kind: LaneKind,
) -> Option<(Vec3, Vec3)> {
    let (index, offset) = candidate.sites[site];
    let (road_id, from) = candidate.chain[index];
    let map = sim.map();
    let road = map.roads().get(road_id)?;
    let lanes = road.outgoing_lanes_from(from);
    // Kerb side: the outermost lane of the requested kind.
    let (lane_id, _) = lanes
        .iter()
        .rev()
        .find(|&&(_, lane_kind)| lane_kind == kind)?;
    let lane = map.lanes().get(*lane_id)?;
    let length = lane.points.length();
    let road_length = road.length();
    Some(
        lane.points
            .point_dir_along((offset / road_length * length).clamp(0.0, length)),
    )
}

/// Execute the tram tape through the authoritative commands. Requires tram admission
/// (the `tram-benchmark` feature or a dev-trams build); without it every command is refused,
/// which is recorded rather than hidden.
pub fn run_tram_tape(sim: &mut Simulation, candidate: &Candidate) -> Result<TapeRun, String> {
    let mut rec = Recorder::new("tram", candidate.id);
    for &(road, _) in &candidate.chain {
        let (_, preview) = match preview_tram_edit(sim, road) {
            Ok(ok) => ok,
            Err(reason) => {
                // Record the preview refusal as a rejected tape entry.
                rec.records.push(CommandRecord {
                    index: rec.records.len(),
                    command: "MapUpgradeRoad(TramEdit)",
                    road: Some(format!("{road:?}")),
                    accepted: false,
                    rejection: Some(format!("{reason:?}")),
                });
                continue;
            }
        };
        let (pattern, _) = preview_tram_edit(sim, road).map_err(|reason| format!("{reason:?}"))?;
        rec.run(
            sim,
            WorldCommand::MapUpgradeRoad {
                road,
                expected: preview.stamp,
                change: RoadUpgrade::TramEdit(pattern),
                quote: preview.quote,
            },
            Some(road),
        );
    }
    let mut stops: Vec<StopID> = Vec::new();
    for site in 0..candidate.sites.len() {
        let Some((pos, dir)) = stop_pose(sim, candidate, site, LaneKind::Tram) else {
            rec.records.push(CommandRecord {
                index: rec.records.len(),
                command: "TransitAddTramStop",
                road: None,
                accepted: false,
                rejection: Some("NoTramLane".into()),
            });
            continue;
        };
        let known: BTreeSet<StopID> = sim.read::<Transit>().stops.keys().collect();
        if rec.run(sim, WorldCommand::TransitAddTramStop { pos, dir }, None) {
            stops.extend(
                sim.read::<Transit>()
                    .stops
                    .keys()
                    .find(|stop| !known.contains(stop)),
            );
        }
    }
    finish_line(sim, &mut rec, stops, candidate.sites.len())?;
    rec.finish(sim)
}

/// B1: the same stops on the unconverted road's driving lane, one bus line.
pub fn run_bus_tape(sim: &mut Simulation, candidate: &Candidate) -> Result<TapeRun, String> {
    let mut rec = Recorder::new("b1_bus", candidate.id);
    let mut stops: Vec<StopID> = Vec::new();
    for site in 0..candidate.sites.len() {
        let Some((pos, dir)) = stop_pose(sim, candidate, site, LaneKind::Driving) else {
            rec.records.push(CommandRecord {
                index: rec.records.len(),
                command: "TransitAddStop",
                road: None,
                accepted: false,
                rejection: Some("NoDrivingLane".into()),
            });
            continue;
        };
        let known: BTreeSet<StopID> = sim.read::<Transit>().stops.keys().collect();
        if rec.run(
            sim,
            WorldCommand::TransitAddStop { pos, dir: dir.xy() },
            None,
        ) {
            stops.extend(
                sim.read::<Transit>()
                    .stops
                    .keys()
                    .find(|stop| !known.contains(stop)),
            );
        }
    }
    finish_line(sim, &mut rec, stops, candidate.sites.len())?;
    rec.finish(sim)
}

fn finish_line(
    sim: &mut Simulation,
    rec: &mut Recorder,
    stops: Vec<StopID>,
    wanted: usize,
) -> Result<(), String> {
    if stops.len() != wanted {
        // The line needs every stop; the missing ones are already recorded as rejections.
        return Ok(());
    }
    let lines: BTreeSet<LineID> = sim.read::<Transit>().lines.keys().collect();
    rec.stop_positions = {
        let transit = sim.read::<Transit>();
        stops
            .iter()
            .filter_map(|&stop| transit.stops.get(stop))
            .map(|stop| [stop.pos.x, stop.pos.y, stop.pos.z])
            .collect()
    };
    if rec.run(sim, WorldCommand::TransitCreateLine { stops }, None) {
        if let Some(line) = new_line(sim, &lines) {
            rec.run(
                sim,
                WorldCommand::TransitSetVehicles {
                    line,
                    n: TAPE_FLEET,
                },
                None,
            );
        }
    }
    Ok(())
}

/// Runs `run` with tram commands admitted: the `tram-benchmark` feature opens the gate for the
/// closure. Stock builds have no gate to open, so tram commands are refused and recorded.
pub fn with_tram_admission<T>(run: impl FnOnce() -> T) -> T {
    #[cfg(feature = "tram-benchmark")]
    return simulation::map_dynamic::transit::with_tram_benchmark(run);
    #[cfg(not(feature = "tram-benchmark"))]
    run()
}

/// Replay a recorded tape on a fresh copy and return its hashes.
pub fn replay_tape(sim: &mut Simulation, tape: &[WorldCommand]) -> BTreeMap<String, u64> {
    for command in tape {
        sim.apply_commands([command]);
    }
    sim.hashes()
}

// ---------------------------------------------------------------------------------------
// TransitLoadObserver
// ---------------------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize)]
pub struct Intent {
    pub key: u32,
    pub human: String,
    pub offer_tick: u64,
    pub origin: Option<[f32; 2]>,
    pub dest: Option<[f32; 2]>,
    /// First tick at which the trip clock was seen cleared at its destination.
    pub arrival_tick: Option<u64>,
    /// The trip clock was cleared away from the destination (cancelled or replanned).
    pub abandoned: bool,
    pub rode_transit: bool,
    pub drove: bool,
}

#[derive(Debug, Default, Clone, Serialize)]
pub struct StopLoad {
    pub offered_waits: u64,
    pub wait_person_ticks: u64,
    pub peak_waiting: u32,
    pub physical_arrivals: u64,
}

#[derive(Debug, Default, Clone, Serialize)]
pub struct LegLoad {
    pub rider_ticks: u64,
    pub peak_riders: u32,
}

#[derive(Debug, Serialize)]
pub struct ObserverReport {
    pub start_tick: u64,
    pub end_tick: u64,
    pub ticks_observed: u64,
    pub intents: Vec<Intent>,
    /// Intents whose origin was not recorded (trips already running at the start).
    pub unknown_origin: usize,
    pub stops: BTreeMap<String, StopLoad>,
    /// Keyed by `line:stop-index` of the stop the vehicle is heading to.
    pub legs: BTreeMap<String, LegLoad>,
    pub offers_by_hour: Vec<u64>,
}

struct Open {
    intent: usize,
    start: Tick,
}

/// Read-only recorder of per-stop and per-leg load, physical stop arrivals and offered
/// trip intents. It takes `&Simulation`, so it cannot change a hash.
pub struct TransitLoadObserver {
    start_tick: u64,
    last_tick: u64,
    ticks: u64,
    open: BTreeMap<HumanID, Open>,
    intents: Vec<Intent>,
    unknown_origin: usize,
    waits: BTreeMap<HumanID, (StopID, LineID, Tick)>,
    stops: BTreeMap<StopID, StopLoad>,
    legs: BTreeMap<(LineID, usize), LegLoad>,
    dwelling: BTreeMap<simulation::VehicleID, bool>,
    offers_by_hour: Vec<u64>,
}

impl TransitLoadObserver {
    pub fn new(sim: &Simulation) -> Self {
        let now = simulation_elapsed_ticks(sim).0;
        Self {
            start_tick: now,
            last_tick: now,
            ticks: 0,
            open: BTreeMap::new(),
            intents: Vec::new(),
            unknown_origin: 0,
            waits: BTreeMap::new(),
            stops: BTreeMap::new(),
            legs: BTreeMap::new(),
            dwelling: BTreeMap::new(),
            offers_by_hour: Vec::new(),
        }
    }

    pub fn observe(&mut self, sim: &Simulation) {
        let now = simulation_elapsed_ticks(sim);
        self.ticks += 1;
        self.last_tick = now.0;
        let transit = sim.read::<Transit>();
        let mut waiting_now: BTreeMap<StopID, u32> = BTreeMap::new();
        let mut riding_now: BTreeMap<(LineID, usize), u32> = BTreeMap::new();

        for (id, human) in sim.world().humans.iter() {
            let router = &human.router;
            match (router.trip_start, self.open.get(&id).map(|open| open.start)) {
                (Some(start), previous) if previous != Some(start) => {
                    if let Some(old) = self.open.remove(&id) {
                        self.intents[old.intent].abandoned = true;
                    }
                    let origin = router.trip_origin().map(|d| destination_xy(sim, d));
                    self.unknown_origin += usize::from(origin.is_none());
                    let hour = (start.0.saturating_sub(self.start_tick) / TICKS_PER_HOUR) as usize;
                    if self.offers_by_hour.len() <= hour {
                        self.offers_by_hour.resize(hour + 1, 0);
                    }
                    self.offers_by_hour[hour] += 1;
                    self.intents.push(Intent {
                        key: self.intents.len() as u32,
                        human: format!("{id:?}"),
                        offer_tick: start.0,
                        origin,
                        dest: router.target_dest.map(|d| destination_xy(sim, d)),
                        arrival_tick: None,
                        abandoned: false,
                        rode_transit: false,
                        drove: false,
                    });
                    self.open.insert(
                        id,
                        Open {
                            intent: self.intents.len() - 1,
                            start,
                        },
                    );
                }
                (None, Some(_)) => {
                    let open = self.open.remove(&id).expect("checked above");
                    let intent = &mut self.intents[open.intent];
                    let at = human.trans.pos.xy();
                    let arrived = intent
                        .dest
                        .is_none_or(|dest| Vec2::from(dest).distance(at) <= 25.0);
                    if arrived {
                        intent.arrival_tick = Some(now.0);
                    } else {
                        intent.abandoned = true;
                    }
                }
                _ => {}
            }
            if let Some(open) = self.open.get(&id) {
                let intent = &mut self.intents[open.intent];
                if intent.dest.is_none() {
                    intent.dest = router.target_dest.map(|d| destination_xy(sim, d));
                }
                match human.location {
                    Location::Transit(vehicle) => {
                        intent.rode_transit = true;
                        if let Some(run) = transit.runs.get(&vehicle) {
                            *riding_now.entry((run.line, run.next_stop_idx)).or_default() += 1;
                        }
                    }
                    Location::Vehicle(_) => intent.drove = true,
                    _ => {}
                }
            }
            if let Some(&RoutingStep::WaitAtStop { stop, line, since }) = router.cur_step() {
                *waiting_now.entry(stop).or_default() += 1;
                let key = (stop, line, since);
                if self.waits.get(&id) != Some(&key) {
                    self.waits.insert(id, key);
                    self.stops.entry(stop).or_default().offered_waits += 1;
                }
            } else {
                self.waits.remove(&id);
            }
        }
        for (stop, count) in waiting_now {
            let load = self.stops.entry(stop).or_default();
            load.wait_person_ticks += u64::from(count);
            load.peak_waiting = load.peak_waiting.max(count);
        }
        for (leg, count) in riding_now {
            let load = self.legs.entry(leg).or_default();
            load.rider_ticks += u64::from(count);
            load.peak_riders = load.peak_riders.max(count);
        }
        for (&vehicle, run) in &transit.runs {
            let dwelling = run.dwell_until.is_some();
            let was = self.dwelling.insert(vehicle, dwelling).unwrap_or(false);
            if dwelling && !was {
                let stop = transit
                    .lines
                    .get(run.line)
                    .and_then(|line| line.stops.get(run.next_stop_idx))
                    .copied();
                if let Some(stop) = stop {
                    self.stops.entry(stop).or_default().physical_arrivals += 1;
                }
            }
        }
        self.dwelling
            .retain(|vehicle, _| transit.runs.contains_key(vehicle));
    }

    pub fn finish(self) -> ObserverReport {
        ObserverReport {
            start_tick: self.start_tick,
            end_tick: self.last_tick,
            ticks_observed: self.ticks,
            intents: self.intents,
            unknown_origin: self.unknown_origin,
            stops: self
                .stops
                .into_iter()
                .map(|(stop, load)| (format!("{stop:?}"), load))
                .collect(),
            legs: self
                .legs
                .into_iter()
                .map(|((line, index), load)| (format!("{line:?}:{index}"), load))
                .collect(),
            offers_by_hour: self.offers_by_hour,
        }
    }
}

fn destination_xy(sim: &Simulation, destination: Destination) -> [f32; 2] {
    let point = match destination {
        Destination::Outside(point) => point.xy(),
        Destination::Building(building) => sim
            .map()
            .buildings()
            .get(building)
            .map_or(Vec2::ZERO, |b| b.door_pos.xy()),
    };
    [point.x, point.y]
}

/// Advance `ticks` ticks, optionally observing after each.
pub fn advance(
    sim: &mut Simulation,
    schedule: &mut SeqSchedule,
    ticks: u64,
    mut observer: Option<&mut TransitLoadObserver>,
) {
    for _ in 0..ticks {
        sim.tick(schedule, std::iter::empty());
        if let Some(observer) = observer.as_deref_mut() {
            observer.observe(sim);
        }
    }
}

/// Advance a scenario context `ticks` ticks, observing after each.
pub fn run_observed(ctx: &mut ScenarioCtx, ticks: u64, observer: &mut TransitLoadObserver) {
    ctx.run_ticks_observed(ticks, |sim| observer.observe(sim));
}

pub fn clock(sim: &Simulation) -> String {
    let time = *sim.read::<GameTime>();
    let day = time.daytime;
    format!("day {} {:02}:{:02}", day.day, day.hour, day.minute)
}

// ---------------------------------------------------------------------------------------
// Quiet-hour pin (TRAM-TRE0b)
// ---------------------------------------------------------------------------------------

/// First night hours (clock hour, inclusive) scanned for the quiet-hour copy.
pub const QUIET_HOURS: std::ops::RangeInclusive<u32> = 1..=5;
/// The quiet hour used when it qualifies.
pub const QUIET_DEFAULT_HOUR: u32 = 3;

/// Vehicles on the street: everything except parked, depot-parked and stored vehicles.
pub fn in_flight_vehicles(sim: &Simulation) -> usize {
    sim.world()
        .vehicles
        .values()
        .filter(|ent| {
            !matches!(
                ent.vehicle.state,
                VehicleState::Parked(_)
                    | VehicleState::ParkedAtDepot
                    | VehicleState::ParkedOffRoad
            )
        })
        .count()
}

/// Vehicle count by `kind/state` for the manifest.
pub fn vehicle_breakdown(sim: &Simulation) -> BTreeMap<String, usize> {
    let mut counts = BTreeMap::new();
    for ent in sim.world().vehicles.values() {
        let state = format!("{:?}", ent.vehicle.state);
        let state = state.split(['(', ' ', '{']).next().unwrap_or_default();
        *counts
            .entry(format!("{:?}/{state}", ent.vehicle.kind))
            .or_default() += 1;
    }
    counts
}

/// Pick the quiet hour from `(clock hour, in-flight vehicles)` samples: `QUIET_DEFAULT_HOUR`
/// when it has fewer than 5 % of `baseline`, else the first sampled hour that does.
pub fn select_quiet_hour(baseline: usize, samples: &[(u32, usize)]) -> Option<u32> {
    let quiet = |count: usize| count * 20 < baseline;
    samples
        .iter()
        .find(|&&(hour, count)| hour == QUIET_DEFAULT_HOUR && quiet(count))
        .or_else(|| samples.iter().find(|&&(_, count)| quiet(count)))
        .map(|&(hour, _)| hour)
}

/// Advance `sim` to the next `hour:00:00` of the clock, which may be tomorrow.
fn advance_to_clock_hour(sim: &mut Simulation, schedule: &mut SeqSchedule, hour: i32) -> Result<(), String> {
    for _ in 0..2 * 24 * TICKS_PER_HOUR {
        sim.tick(schedule, std::iter::empty());
        let day = sim.read::<GameTime>().daytime;
        if (day.hour, day.minute, day.second) == (hour, 0, 0) {
            return Ok(());
        }
    }
    Err(format!("clock never reached {hour:02}:00 ({})", clock(sim)))
}

/// Advance a disposable copy of `source_root`'s slot to the quiet hour (the first night after
/// the slot), publish it as `slot` under `work_root` and return the pin. The slot itself is
/// only read. The hour is sampled in one pass and re-reached in a second, whose state hash
/// must equal the sampled one; the published copy must reload to the same hash.
pub fn pin_quiet_hour(
    source_root: &Path,
    work_root: &Path,
    slot: &str,
) -> Result<serde_json::Value, String> {
    use serde_json::json;
    let id = SlotId::new(slot).map_err(|e| e.to_string())?;
    let mut sim = load_slot(source_root, slot)?;
    let mut schedule = Simulation::schedule();
    let source_clock = clock(&sim);
    let source_tick = simulation_elapsed_ticks(&sim).0;
    let baseline = in_flight_vehicles(&sim);
    let baseline_breakdown = vehicle_breakdown(&sim);
    let mut samples = Vec::new();
    let mut breakdowns = Vec::new();
    let mut sampled_hashes = BTreeMap::new();
    for hour in QUIET_HOURS {
        advance_to_clock_hour(&mut sim, &mut schedule, hour as i32)?;
        samples.push((hour, in_flight_vehicles(&sim)));
        breakdowns.push(vehicle_breakdown(&sim));
        sampled_hashes.insert(hour, hashes_digest(&sim)?);
    }
    let sample_json: Vec<_> = samples
        .iter()
        .zip(&breakdowns)
        .map(|(&(hour, count), by_kind_state)| {
            json!({ "hour": hour, "in_flight": count, "vehicles": by_kind_state })
        })
        .collect();
    let sample_json = [vec![json!({"hour": "source", "in_flight": baseline, "vehicles": baseline_breakdown})], sample_json].concat();
    // The 5 % bar is relative to the source in-flight count, and scheduled buses alone can
    // exceed it. When no hour meets it the coordinator's default hour is used and the miss is
    // recorded in the pin.
    let criterion_hour = select_quiet_hour(baseline, &samples);
    let hour = criterion_hour.unwrap_or(QUIET_DEFAULT_HOUR);
    drop(sim);

    let mut quiet = load_slot(source_root, slot)?;
    let mut schedule = Simulation::schedule();
    for next in *QUIET_HOURS.start()..=hour {
        advance_to_clock_hour(&mut quiet, &mut schedule, next as i32)?;
    }
    let state_hash = hashes_digest(&quiet)?;
    if state_hash != sampled_hashes[&hour] {
        return Err(format!(
            "second pass to {hour:02}:00 diverged from the sampled pass"
        ));
    }
    let in_flight = in_flight_vehicles(&quiet);
    let instant = json!({
        "clock": clock(&quiet),
        "elapsed_tick": simulation_elapsed_ticks(&quiet).0,
        "game_tick": quiet.get_tick(),
    });
    std::fs::create_dir_all(work_root).map_err(|e| e.to_string())?;
    quiet
        .save_to_slot(work_root, &id, SnapshotRevision::new(1))
        .map_err(|error| format!("publish quiet-hour copy: {error}"))?;
    let paths = simulation::slot_paths(work_root, &id).map_err(|e| e.to_string())?;
    let reloaded = load_slot(work_root, slot)?;
    let reload_hash = hashes_digest(&reloaded)?;
    if reload_hash != state_hash {
        return Err("the published quiet-hour copy reloads to a different state hash".into());
    }
    Ok(json!({
        "rule": "first night after the source slot; 03:00 when it has < 5 % of the source in-flight vehicles, else the first hour of 01:00-05:00 that does, else 03:00 anyway (criterion_met = false)",
        "in_flight_definition": "vehicles whose state is not Parked, ParkedAtDepot or ParkedOffRoad",
        "source_clock": source_clock,
        "source_elapsed_tick": source_tick,
        "source_in_flight": baseline,
        "threshold_in_flight_lt": baseline.div_ceil(20),
        "samples": sample_json,
        "selected_hour": hour,
        "criterion_met": criterion_hour.is_some(),
        "instant": instant,
        "in_flight": in_flight,
        "state_hash_sha256": state_hash,
        "reload_state_hash_sha256": reload_hash,
        "copy_zip_sha256": sha256(&std::fs::read(&paths.zip).map_err(|e| e.to_string())?)?,
    }))
}

// ---------------------------------------------------------------------------------------
// Corridor evaluation
// ---------------------------------------------------------------------------------------

/// Free-flow tram ride speed (m/s of simulated time) of the stock mode spec.
pub fn tram_speed_mps() -> f32 {
    let ModeSpec { speed, .. } = ServiceMode::Tram.spec();
    speed
}

pub fn tram_dwell_ticks() -> u64 {
    ServiceMode::Tram.spec().dwell_ticks
}

#[derive(Debug, Clone, Serialize)]
pub struct CorridorScore {
    pub candidate: usize,
    pub eligible_offered: usize,
    pub eligible_in_peak: usize,
    pub peak_hours: Vec<usize>,
    pub eligible_by_hour: Vec<usize>,
    #[serde(skip)]
    pub eligible_keys: Vec<u32>,
}

/// Walk-ride-walk time of `intent` on `candidate`, or `None` when an end is outside 400 m.
pub fn walk_ride_walk_ticks(
    intent: &Intent,
    stops: &[Vec2],
    loop_m: &[f32],
    length_m: f32,
) -> Option<u64> {
    let origin = Vec2::from(intent.origin?);
    let dest = Vec2::from(intent.dest?);
    let nearest = |point: Vec2| {
        stops
            .iter()
            .enumerate()
            .map(|(index, stop)| (index, stop.distance(point)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .filter(|&(_, distance)| distance <= WALK_RADIUS_M)
    };
    let (from, walk_in) = nearest(origin)?;
    let (to, walk_out) = nearest(dest)?;
    let ride_m = (loop_m[to] - loop_m[from]).rem_euclid(length_m);
    let hops = ((to + stops.len() - from) % stops.len()) as u64;
    let rate = TICKS_PER_REALTIME_SECOND as f32;
    let walk = (walk_in + walk_out) / MEAN_WALK_SPEED_MPS * rate;
    let ride = ride_m / tram_speed_mps() * rate + (hops + 1) as f32 * tram_dwell_ticks() as f32;
    let headway = (length_m / tram_speed_mps() * rate
        + stops.len() as f32 * tram_dwell_ticks() as f32)
        / f32::from(TAPE_FLEET);
    Some((walk + ride + headway / 2.0).ceil() as u64)
}

/// Eligible intents of a corridor: origin and destination each within 400 m of a stop and a
/// control door-to-door above the walk-ride-walk time. Unfinished control trips count by
/// their elapsed time at the end of the run (they exceed the estimate if they ran that long).
pub fn score_corridor(
    candidate: usize,
    report: &ObserverReport,
    stops: &[Vec2],
    loop_m: &[f32],
    length_m: f32,
) -> CorridorScore {
    let mut by_hour = vec![0usize; report.offers_by_hour.len().max(1)];
    let mut keys = Vec::new();
    for intent in &report.intents {
        if intent.abandoned {
            continue;
        }
        let Some(tram) = walk_ride_walk_ticks(intent, stops, loop_m, length_m) else {
            continue;
        };
        let control = intent
            .arrival_tick
            .unwrap_or(report.end_tick)
            .saturating_sub(intent.offer_tick);
        if control > tram {
            let hour =
                (intent.offer_tick.saturating_sub(report.start_tick) / TICKS_PER_HOUR) as usize;
            if hour < by_hour.len() {
                by_hour[hour] += 1;
            }
            keys.push(intent.key);
        }
    }
    let mut ranked: Vec<usize> = (0..by_hour.len()).collect();
    ranked.sort_by(|&a, &b| by_hour[b].cmp(&by_hour[a]).then(a.cmp(&b)));
    let mut peak_hours: Vec<usize> = ranked.into_iter().take(2).collect();
    peak_hours.sort_unstable();
    let in_peak = keys
        .iter()
        .filter(|&&key| {
            let offer = report.intents[key as usize].offer_tick;
            let hour = (offer.saturating_sub(report.start_tick) / TICKS_PER_HOUR) as usize;
            peak_hours.contains(&hour)
        })
        .count();
    CorridorScore {
        candidate,
        eligible_offered: keys.len(),
        eligible_in_peak: in_peak,
        peak_hours,
        eligible_by_hour: by_hour,
        eligible_keys: keys,
    }
}

// ---------------------------------------------------------------------------------------
// The TRE0 record
// ---------------------------------------------------------------------------------------

#[derive(Debug, Serialize)]
pub struct CandidateGate {
    pub candidate: CandidateSummary,
    pub tram: TapeRun,
    pub bus: TapeRun,
    pub passed: bool,
}

fn xy(position: [f32; 3]) -> Vec2 {
    Vec2::new(position[0], position[1])
}

fn git_head(repo: &Path) -> String {
    Command::new("git")
        .args(["-C"])
        .arg(repo)
        .args(["rev-parse", "HEAD"])
        .output()
        .ok()
        .and_then(|out| String::from_utf8(out.stdout).ok())
        .map(|text| text.trim().to_owned())
        .unwrap_or_default()
}

fn percentile(sorted: &[u64], numerator: usize) -> Option<u64> {
    (!sorted.is_empty()).then(|| sorted[((sorted.len() - 1) * numerator).div_ceil(100)])
}

/// Digests of the source slot, as pinned by the stage manifests.
fn source_pins(slot_root: &Path, repo: &Path, slot: &str) -> Result<serde_json::Value, String> {
    use serde_json::json;
    let paths = simulation::slot_paths(slot_root, &SlotId::new(slot).map_err(|e| e.to_string())?)
        .map_err(|error| error.to_string())?;
    let zip_bytes =
        std::fs::read(&paths.zip).map_err(|error| format!("{}: {error}", paths.zip.display()))?;
    let report_path = slot_root.join("lesce_town.build.json");
    let report: serde_json::Value = serde_json::from_slice(
        &std::fs::read(&report_path)
            .map_err(|error| format!("{}: {error}", report_path.display()))?,
    )
    .map_err(|error| error.to_string())?;
    let header = Simulation::read_slot_snapshot_header(&paths.zip, simulation::SnapshotKind::Zip)
        .map_err(|error| error.to_string())?;
    Ok(json!({
        "producer_head": git_head(repo),
        "slot": slot,
        "slot_zip_sha256": sha256(&zip_bytes)?,
        "build_report_sha256": sha256(&std::fs::read(&report_path).map_err(|e| e.to_string())?)?,
        "save_version": report["save_version"],
        "snapshot_header_version": header.version,
        "opening_failures": report["opening"]["failures"],
        "provenance": {
            "lesce_sha256": report["provenance"]["lesce"]["sha256"],
            "sava_sha256": report["provenance"]["sava"]["sha256"],
        },
        "setup_tape_sha256": null,
        "setup_tape_note": "the slot is the setup: commissioning is baked into the zip, there is no setup tape",
    }))
}

/// Run G-B0, G-C0 and the control day on copies of `slot_root`'s `lesce_town` and return the
/// manifest. Never writes to the slot. The control day runs twice, once observed and once
/// not, and the final hashes must match.
pub fn record_tre0(slot_root: &Path, repo: &Path, slot: &str) -> Result<serde_json::Value, String> {
    record_on(slot_root, slot, "TRAM-TRE0", source_pins(slot_root, repo, slot)?)
}

/// TRAM-TRE0b: the same record on a quiet-hour copy of the pinned slot, published under
/// `work_root`. The source pin stays the 08:00 slot; the copy is an additional pin.
pub fn record_tre0b(
    slot_root: &Path,
    work_root: &Path,
    repo: &Path,
    slot: &str,
) -> Result<serde_json::Value, String> {
    let pins = source_pins(slot_root, repo, slot)?;
    let quiet = pin_quiet_hour(slot_root, work_root, slot)?;
    let mut manifest = record_on(work_root, slot, "TRAM-TRE0b", pins)?;
    manifest["quiet_hour"] = quiet;
    Ok(manifest)
}

fn record_on(
    slot_root: &Path,
    slot: &str,
    stage: &str,
    pins: serde_json::Value,
) -> Result<serde_json::Value, String> {
    use serde_json::json;

    // The scale of the pinned opening.
    let mut base = load_slot(slot_root, slot)?;
    let scale = {
        let map = base.map();
        json!({
            "game_tick": base.get_tick(),
            "elapsed_tick": simulation_elapsed_ticks(&base).0,
            "clock": clock(&base),
            "roads": map.roads().len(),
            "lanes": map.lanes().len(),
            "buildings": map.buildings().len(),
            "humans": base.world().humans.len(),
            "stops": base.read::<Transit>().stops.len(),
            "lines": base.read::<Transit>().lines.len(),
        })
    };
    let base_hashes = hashes_digest(&base)?;

    // G-B0.
    let g_b0 = measure_bus_lane(&mut base)?;
    drop(base);

    // Candidates and G-C0.
    let (candidates, search) = {
        let sim = load_slot(slot_root, slot)?;
        find_candidates(&sim)
    };
    let mut gates = Vec::new();
    for candidate in &candidates {
        let mut tram_sim = load_slot(slot_root, slot)?;
        let mut tram = with_tram_admission(|| run_tram_tape(&mut tram_sim, candidate))?;
        let mut replay = load_slot(slot_root, slot)?;
        let replayed = with_tram_admission(|| replay_tape(&mut replay, &tram.tape));
        tram.replay_equal = Some(replayed == tram.final_hashes);
        let mut bus_sim = load_slot(slot_root, slot)?;
        let mut bus = run_bus_tape(&mut bus_sim, candidate)?;
        let mut replay = load_slot(slot_root, slot)?;
        bus.replay_equal = Some(replay_tape(&mut replay, &bus.tape) == bus.final_hashes);
        let passed = tram.passed() && bus.passed();
        gates.push(CandidateGate {
            candidate: candidate.summary(),
            tram,
            bus,
            passed,
        });
    }

    // Control day: observed and unobserved copies must agree.
    let mut observed = load_slot(slot_root, slot)?;
    let mut schedule = Simulation::schedule();
    let mut observer = TransitLoadObserver::new(&observed);
    let day = prototypes::TICKS_PER_DAY;
    advance(&mut observed, &mut schedule, day, Some(&mut observer));
    let observed_hashes = observed.hashes();
    let load = observer.finish();
    let mut plain = load_slot(slot_root, slot)?;
    let mut schedule = Simulation::schedule();
    advance(&mut plain, &mut schedule, day, None);
    let plain_hashes = plain.hashes();
    let neutral = observed_hashes == plain_hashes;

    // Selection among the candidates that passed G-C0.
    let mut scores = Vec::new();
    for gate in gates.iter().filter(|gate| gate.passed) {
        let candidate = &candidates[gate.candidate.id];
        let stops: Vec<Vec2> = gate.tram.stop_positions.iter().copied().map(xy).collect();
        let score = score_corridor(
            candidate.id,
            &load,
            &stops,
            &candidate.site_loop_m,
            candidate.length_m,
        );
        scores.push((candidate.id, score));
    }
    scores.sort_by(|a, b| {
        b.1.eligible_in_peak
            .cmp(&a.1.eligible_in_peak)
            .then(a.0.cmp(&b.0))
    });
    let selection = scores.first().map(|(id, score)| -> Result<serde_json::Value, String> {
        let gate = &gates[*id];
        let peak_ticks: Vec<[u64; 2]> = score
            .peak_hours
            .iter()
            .map(|&h| {
                let from = load.start_tick + h as u64 * TICKS_PER_HOUR;
                [from, from + TICKS_PER_HOUR]
            })
            .collect();
        let finished: Vec<u64> = {
            let mut durations: Vec<u64> = score
                .eligible_keys
                .iter()
                .map(|&key| &load.intents[key as usize])
                .filter(|intent| {
                    peak_ticks.iter().any(|w| (w[0]..w[1]).contains(&intent.offer_tick))
                })
                .filter_map(|intent| intent.arrival_tick.map(|a| a - intent.offer_tick))
                .collect();
            durations.sort_unstable();
            durations
        };
        let p95 = percentile(&finished, 95);
        let horizon = TICKS_PER_HOUR.max(2 * p95.unwrap_or(0));
        let last_end = peak_ticks.iter().map(|w| w[1]).max().unwrap_or(load.start_tick);
        let eligible: Vec<(String, u64)> = score
            .eligible_keys
            .iter()
            .map(|&key| &load.intents[key as usize])
            .filter(|intent| peak_ticks.iter().any(|w| (w[0]..w[1]).contains(&intent.offer_tick)))
            .map(|intent| (intent.human.clone(), intent.offer_tick))
            .collect();
        Ok(json!({
            "candidate": id,
            "roads": gate.candidate.roads,
            "stops": gate.candidate.stops,
            "stop_positions": gate.tram.stop_positions,
            "tram_tape_sha256": gate.tram.tape_sha256,
            "bus_tape_sha256": gate.bus.tape_sha256,
            "peak_window": {
                "rule": "the two game hours, counted in 6000-tick windows from the control start, with the most eligible offers",
                "hours": score.peak_hours,
                "tick_windows": peak_ticks,
            },
            "cutoff": {
                "rule": "end of the later peak hour + max(TICKS_PER_HOUR, 2 x p95 control door-to-door of finished eligible peak intents)",
                "control_p95_ticks": p95,
                "finished_eligible_peak": finished.len(),
                "horizon_ticks": horizon,
                "cutoff_tick": last_end + horizon,
            },
            "eligible_intents": {
                "rule": "origin and destination each within 400 m of a corridor stop and control door-to-door above the walk-ride-walk time",
                "count": eligible.len(),
                "sha256": sha256(&serde_json::to_vec(&eligible).map_err(|e| e.to_string())?)?,
            },
        }))
    });
    let selection = selection.transpose()?;

    let ranking: Vec<_> = scores
        .iter()
        .map(|(id, score)| {
            json!({
                "candidate": id,
                "eligible_offered": score.eligible_offered,
                "eligible_in_peak": score.eligible_in_peak,
                "peak_hours": score.peak_hours,
                "eligible_by_hour": score.eligible_by_hour,
            })
        })
        .collect();
    let finished_intents = load
        .intents
        .iter()
        .filter(|i| i.arrival_tick.is_some())
        .count();
    Ok(json!({
        "stage": stage,
        "pins": pins,
        "scale": scale,
        "base_hashes_sha256": base_hashes,
        "gate_b0": g_b0,
        "gate_c0": {
            "candidate_search": search,
            "tram_admission": cfg!(feature = "tram-benchmark"),
            "candidates": gates,
        },
        "control_run": {
            "start_tick": load.start_tick,
            "end_tick": load.end_tick,
            "ticks": load.ticks_observed,
            "observer_hash_neutral": neutral,
            "final_hashes_sha256": sha256(&serde_json::to_vec(&observed_hashes).map_err(|e| e.to_string())?)?,
            "intents_offered": load.intents.len(),
            "intents_finished": finished_intents,
            "unknown_origin": load.unknown_origin,
            "offers_by_hour": load.offers_by_hour,
            "stops": load.stops,
            "legs": load.legs,
        },
        "selection": {
            "ranking": ranking,
            "frozen": selection,
        },
    }))
}
