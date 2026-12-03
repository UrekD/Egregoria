use std::collections::BTreeMap;
use std::ffi::OsString;
use std::fs::{self, File, OpenOptions};
use std::io::{BufReader, Read};
use std::path::Path;
use std::time::Instant;

use prototypes::{GameTime, Tick, ZoneKind};
use serde::{Deserialize, Serialize};
use simulation::economy::Budget;
use simulation::map::{BuildingID, LandOwnership, LandTileId, RoadID, WaterBodyId};
use simulation::map_dynamic::transit::simulation_elapsed_ticks;
use simulation::world_command::{fits_replay_batch, CommandOutcomes, WorldCommand};
use simulation::{
    ReplayBudget, ReplayNext, Simulation, SimulationReplayLoader, SlotId, SnapshotHeader,
    SnapshotRevision,
};

use crate::{number_arg, parse_slot_id, path_arg};

const MANIFEST_BYTES: u64 = 16 * 1024 * 1024;
// The reference run covers 6,000 warm-up plus 30,000 measured schedule steps.
const MAX_PLAYBACK_STEPS: u64 = 36_000;

#[derive(Debug, PartialEq, Eq, Serialize, Deserialize)]
enum TypedReceipt {
    TilePurchase(String),
    WaterEdit(String),
    ConnectionBatch(String),
    Demolition(String),
    WalkingPath(String),
    ParkingGarage(String),
    ParkingLot(String),
}

#[derive(Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Receipt {
    index: usize,
    accepted: bool,
    #[serde(default)]
    rejections: Vec<String>,
    #[serde(default)]
    links: Vec<String>,
    #[serde(default)]
    edit: Option<String>,
    #[serde(default)]
    typed: Option<TypedReceipt>,
}

impl Receipt {
    fn read(index: usize, outcomes: &CommandOutcomes) -> Self {
        Self {
            index,
            accepted: outcomes.accepted.binary_search(&index).is_ok(),
            rejections: outcomes
                .rejections_for(index)
                .iter()
                .map(|(command, reason)| format!("{command}: {reason:?}"))
                .collect(),
            links: outcomes
                .link_outcomes(index)
                .iter()
                .map(|(index, result)| format!("{index}: {result:?}"))
                .collect(),
            edit: outcomes
                .road_edit(index)
                .map(|result| format!("{result:?}"))
                .or_else(|| {
                    outcomes
                        .junction_edit(index)
                        .map(|result| format!("{result:?}"))
                }),
            typed: outcomes
                .tile_purchase(index)
                .map(|result| TypedReceipt::TilePurchase(format!("{result:?}")))
                .or_else(|| {
                    outcomes
                        .water_edit(index)
                        .map(|result| TypedReceipt::WaterEdit(format!("{result:?}")))
                })
                .or_else(|| {
                    outcomes
                        .connection_batch(index)
                        .map(|result| TypedReceipt::ConnectionBatch(format!("{result:?}")))
                })
                .or_else(|| {
                    outcomes
                        .demolition(index)
                        .map(|result| TypedReceipt::Demolition(format!("{result:?}")))
                })
                .or_else(|| {
                    outcomes
                        .walking_path(index)
                        .map(|result| TypedReceipt::WalkingPath(format!("{result:?}")))
                })
                .or_else(|| {
                    outcomes
                        .parking_garage(index)
                        .map(|result| TypedReceipt::ParkingGarage(format!("{result:?}")))
                })
                .or_else(|| {
                    outcomes
                        .parking_lot(index)
                        .map(|result| TypedReceipt::ParkingLot(format!("{result:?}")))
                }),
        }
    }
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
enum StateAssertion {
    TaxRate {
        zone: ZoneKind,
        rate_permille: u16,
    },
    TileOwned {
        tile: LandTileId,
        owned: bool,
    },
    WaterRevision {
        revision: u64,
    },
    WaterAt {
        point: geom::Vec2,
        body: Option<WaterBodyId>,
        level_dm: Option<i16>,
    },
    RoadExists {
        road: RoadID,
        exists: bool,
    },
    BuildingExists {
        building: BuildingID,
        exists: bool,
    },
}

impl StateAssertion {
    fn holds(&self, sim: &Simulation) -> bool {
        let map = sim.map();
        match *self {
            Self::TaxRate {
                zone,
                rate_permille,
            } => sim.read::<Budget>().tax_rate(zone) == rate_permille,
            Self::TileOwned { tile, owned } => {
                matches!(map.land_ownership(), LandOwnership::Tiled(_))
                    && map.land_ownership().owns(tile) == owned
            }
            Self::WaterRevision { revision } => map.environment().water_revision() == revision,
            Self::WaterAt {
                point,
                body,
                level_dm,
            } => {
                let sample = map.environment().water_at(point);
                sample.map(|water| water.body) == body
                    && sample.map(|water| (water.surface_z * 10.0).round() as i16) == level_dm
            }
            Self::RoadExists { road, exists } => map.roads().contains_key(road) == exists,
            Self::BuildingExists { building, exists } => {
                map.buildings().contains_key(building) == exists
            }
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Batch {
    step: u64,
    advances: bool,
    commands: Vec<WorldCommand>,
    receipts: Vec<Receipt>,
    #[serde(default)]
    state: Vec<StateAssertion>,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Tape {
    snapshot_revision: String,
    snapshot_version: String,
    protocol: String,
    registry: u64,
    start_tick: u64,
    steps: u64,
    batches: Vec<Batch>,
    #[serde(default)]
    final_residential_tax: Option<u16>,
}

impl Tape {
    fn probe(sim: &Simulation, header: &SnapshotHeader) -> Result<Self, String> {
        let tax = WorldCommand::SetTaxRate {
            zone: ZoneKind::Residential,
            rate_permille: 75,
        };
        let invalid = WorldCommand::SetTaxRate {
            zone: ZoneKind::MixedUse,
            rate_permille: 75,
        };
        Ok(Self {
            snapshot_revision: header
                .revision
                .ok_or("fixture lacks a snapshot revision")?
                .get()
                .to_string(),
            snapshot_version: header.version.clone(),
            protocol: SnapshotHeader::command_protocol().into(),
            registry: header
                .registry_fingerprint()
                .ok_or("fixture lacks a registry fingerprint")?,
            start_tick: sim.get_tick(),
            steps: 2,
            batches: vec![
                Batch {
                    step: 0,
                    advances: false,
                    commands: vec![tax, invalid],
                    receipts: vec![
                        Receipt {
                            index: 0,
                            accepted: true,
                            rejections: vec![],
                            links: vec![],
                            edit: None,
                            typed: None,
                        },
                        Receipt {
                            index: 1,
                            accepted: false,
                            rejections: vec!["SetTaxRate: UnsupportedTax(MixedUse)".into()],
                            links: vec![],
                            edit: None,
                            typed: None,
                        },
                    ],
                    state: vec![StateAssertion::TaxRate {
                        zone: ZoneKind::Residential,
                        rate_permille: 75,
                    }],
                },
                Batch {
                    step: 0,
                    advances: true,
                    commands: vec![WorldCommand::SpawnRandomCars { n_cars: 0 }],
                    receipts: vec![Receipt {
                        index: 0,
                        accepted: true,
                        rejections: vec![],
                        links: vec![],
                        edit: None,
                        typed: None,
                    }],
                    state: vec![],
                },
            ],
            final_residential_tax: Some(75),
        })
    }

    fn admit(
        &self,
        sim: &Simulation,
        header: &SnapshotHeader,
    ) -> Result<SimulationReplayLoader, String> {
        let revision = self
            .snapshot_revision
            .parse::<u128>()
            .map_err(|_| "invalid tape snapshot revision")?;
        let revision = SnapshotRevision::new(revision);
        if header.revision != Some(revision) {
            return Err("tape snapshot revision mismatch".into());
        }
        if self.snapshot_version != header.version {
            return Err("tape snapshot version mismatch".into());
        }
        if self.protocol != SnapshotHeader::command_protocol() {
            return Err("tape command protocol mismatch".into());
        }
        if header.registry_fingerprint() != Some(self.registry)
            || prototypes::prototypes().fingerprint() != self.registry
        {
            return Err("tape prototype registry mismatch".into());
        }
        if self.start_tick != sim.get_tick() {
            return Err("tape start tick mismatch".into());
        }

        if self.steps > MAX_PLAYBACK_STEPS {
            return Err(format!(
                "tape exceeds playback step budget of {MAX_PLAYBACK_STEPS}"
            ));
        }
        for (index, batch) in self.batches.iter().enumerate() {
            let count = batch.commands.len()
                - usize::from(matches!(
                    batch.commands.last(),
                    Some(WorldCommand::ConstructionCheckpoint { .. })
                ));
            if batch.receipts.len() != count
                || batch
                    .receipts
                    .iter()
                    .enumerate()
                    .any(|(i, receipt)| receipt.index != i)
            {
                return Err(format!("invalid receipt indices in tape batch {index}"));
            }
            // Check before the constructor clones the operations and encodes its sidecar.
            if batch.commands.len() > sim.command_batch_limit() + 1 {
                return Err(format!("tape batch {index} exceeds the command limit"));
            }
            for (input, command) in batch.commands.iter().enumerate() {
                if matches!(command, WorldCommand::SetGameTime(time) if !time.is_valid_calendar_edit())
                {
                    return Err(format!(
                        "invalid calendar data in tape batch {index}, input {input}"
                    ));
                }
            }
        }
        let replay = SimulationReplayLoader::checkpoint_playback(
            Tick(self.start_tick),
            revision,
            self.steps,
            self.batches
                .iter()
                .map(|batch| (batch.step, batch.advances, batch.commands.as_slice())),
        )
        .map_err(|err| err.to_string())?;
        replay
            .validate_batches(|commands| {
                fits_replay_batch(commands)
                    && sim.command_batch_fits(
                        &commands
                            .iter()
                            .map(|(_, command)| command)
                            .collect::<Vec<_>>(),
                    )
            })
            .map_err(|err| err.to_string())?;
        Ok(replay)
    }
}

#[derive(Serialize)]
struct TapeReport {
    build_revision: Option<&'static str>,
    protocol: &'static str,
    workers: usize,
    start_tick: u64,
    end_tick: u64,
    steps: u64,
    batches: usize,
    checked_receipts: usize,
    persons_per_agent: u16,
    start_agents: usize,
    end_agents: usize,
    start_residents: u64,
    end_residents: u64,
    hashes: BTreeMap<String, u64>,
    elapsed_ms: f64,
}

fn playback(
    sim: &mut Simulation,
    header: &SnapshotHeader,
    tape: &Tape,
) -> Result<TapeReport, String> {
    let mut replay = tape.admit(sim, header)?;
    let mut schedule = Simulation::schedule();
    // A credit beyond the declared step count also drains trailing paused batches.
    let budget = usize::try_from(tape.steps)
        .ok()
        .and_then(|n| n.checked_add(1))
        .ok_or("tape step budget exceeds this platform")?;
    let mut budget = ReplayBudget::new(budget);
    let mut batches = 0;
    let mut checked_receipts = 0;
    let start_agents = sim.world().humans.len();
    let start = Instant::now();
    let elapsed_start = simulation_elapsed_ticks(sim).0;
    loop {
        let before = simulation_elapsed_ticks(sim).0;
        match replay.next_operation(Tick(sim.get_tick()), &budget) {
            ReplayNext::Settled { complete: true } => break,
            ReplayNext::Settled { complete: false } => return Err("tape did not complete".into()),
            ReplayNext::Run(operation) => {
                let commands: Vec<_> = replay
                    .commands_for(operation)
                    .iter()
                    .map(|(_, command)| command)
                    .collect();
                let declared = if commands.is_empty() {
                    None
                } else {
                    let batch = tape.batches.get(batches).ok_or("unexpected tape batch")?;
                    if before.checked_sub(elapsed_start) != Some(batch.step)
                        || operation.advances() != batch.advances
                    {
                        return Err(format!("operation does not match manifest batch {batches}"));
                    }
                    Some(batch)
                };
                let previous = sim.read::<CommandOutcomes>().batch_seq();
                if !sim.command_batch_fits(&commands) {
                    return Err(format!(
                        "batch {batches} exceeds admission at its application boundary"
                    ));
                }
                if operation.advances() {
                    let calendar_tick = commands
                        .iter()
                        .rev()
                        .find_map(|command| match command {
                            WorldCommand::SetGameTime(time) => Some(time.tick),
                            _ => None,
                        })
                        .unwrap_or(Tick(sim.get_tick()));
                    if calendar_tick >= GameTime::MAX_CALENDAR_TICK {
                        let step = before - elapsed_start;
                        return Err(format!("calendar cannot advance at tape step {step}"));
                    }
                    sim.tick(&mut schedule, commands.iter().copied());
                } else {
                    sim.apply_commands(commands.iter().copied());
                }
                if simulation_elapsed_ticks(sim).0.checked_sub(before)
                    != Some(u64::from(operation.advances()))
                {
                    return Err(format!("unexpected schedule step delta at batch {batches}"));
                }
                if let Some(batch) = declared {
                    let outcomes = sim.read::<CommandOutcomes>();
                    if outcomes.batch_seq() <= previous || outcomes.batch_rejection().is_some() {
                        return Err(format!("batch {batches} lacks fresh indexed receipts"));
                    }
                    let expected = &batch.receipts;
                    for receipt in expected {
                        let found = Receipt::read(receipt.index, &outcomes);
                        if &found != receipt {
                            return Err(format!("receipt mismatch in batch {batches}, input {}: expected {receipt:?}, got {found:?}", receipt.index));
                        }
                    }
                    for assertion in &batch.state {
                        if !assertion.holds(sim) {
                            return Err(format!(
                                "state mismatch in batch {batches}: {assertion:?}"
                            ));
                        }
                    }
                    checked_receipts += expected.len();
                    batches += 1;
                }
                replay.commit_operation(operation, Tick(sim.get_tick()), &mut budget);
            }
        }
    }
    if simulation_elapsed_ticks(sim).0.checked_sub(elapsed_start) != Some(tape.steps) {
        return Err("tape ended at the wrong schedule step".into());
    }
    if batches != tape.batches.len() {
        return Err("tape ended before checking all batches".into());
    }
    if tape
        .final_residential_tax
        .is_some_and(|expected| sim.read::<Budget>().tax_rate(ZoneKind::Residential) != expected)
    {
        return Err("final residential tax mismatch".into());
    }
    let scale = sim.population_scale();
    let end_agents = sim.world().humans.len();
    Ok(TapeReport {
        build_revision: option_env!("P7_RUN_REVISION"),
        protocol: SnapshotHeader::command_protocol(),
        workers: 1,
        start_tick: tape.start_tick,
        end_tick: sim.get_tick(),
        steps: tape.steps,
        batches,
        checked_receipts,
        persons_per_agent: scale.persons_per_agent(),
        start_agents,
        end_agents,
        start_residents: scale.persons(start_agents),
        end_residents: scale.persons(end_agents),
        elapsed_ms: start.elapsed().as_secs_f64() * 1000.0,
        hashes: sim.hashes(),
    })
}

pub(crate) fn cli(name: &str, mut args: impl Iterator<Item = OsString>) -> Result<(), String> {
    let mut root = None;
    let mut slot = None;
    let mut manifest = None;
    let mut revision = None;
    let mut observation = false;
    while let Some(arg) = args.next() {
        match arg.to_str() {
            Some("--root") if root.is_none() => {
                root = Some(path_arg(&mut args, "--root", "a directory")?)
            }
            Some("--slot") if slot.is_none() => {
                let id = args
                    .next()
                    .and_then(|value| value.into_string().ok())
                    .ok_or("--slot requires an ID")?;
                slot = Some(parse_slot_id(&id)?);
            }
            Some("--manifest") if manifest.is_none() => {
                manifest = Some(path_arg(&mut args, "--manifest", "a JSON file")?)
            }
            Some("--revision") if name == "p12-fixture" && revision.is_none() => {
                revision = Some(number_arg(&mut args, "--revision")?);
            }
            Some("--observe") if name == "p12-tape" && !observation => observation = true,
            _ => return Err(format!("unexpected {name} argument {arg:?}")),
        }
    }
    let manifest = manifest.ok_or_else(|| format!("{name} requires --manifest"))?;
    let root = root.ok_or_else(|| format!("{name} requires --root"))?;
    let slot = slot.ok_or_else(|| format!("{name} requires --slot"))?;
    scenarios::ScenarioCtx::initialize();
    if name == "p12-fixture" {
        return stage(
            &root,
            &slot,
            &manifest,
            SnapshotRevision::new(revision.unwrap_or(1)),
        );
    }
    let file = File::open(&manifest).map_err(|err| err.to_string())?;
    if file.metadata().map_err(|err| err.to_string())?.len() > MANIFEST_BYTES {
        return Err("tape manifest exceeds input limit".into());
    }
    let mut input = Vec::new();
    BufReader::new(file)
        .take(MANIFEST_BYTES + 1)
        .read_to_end(&mut input)
        .map_err(|err| err.to_string())?;
    if input.len() as u64 > MANIFEST_BYTES {
        return Err("tape manifest exceeds input limit".into());
    }
    let tape: Tape = serde_json::from_slice(&input).map_err(|err| err.to_string())?;
    let (mut sim, header) =
        Simulation::load_revisioned_slot(&root, &slot).map_err(|err| err.to_string())?;
    sim.set_info_observation(observation);
    let report = playback(&mut sim, &header, &tape)?;
    println!(
        "{}",
        serde_json::to_string(&report).map_err(|err| err.to_string())?
    );
    Ok(())
}

fn stage(
    root: &Path,
    slot: &SlotId,
    manifest: &Path,
    revision: SnapshotRevision,
) -> Result<(), String> {
    fs::create_dir_all(root).map_err(|err| err.to_string())?;
    let paths = simulation::slot_paths(root, slot).map_err(|err| err.to_string())?;
    if paths.zip.exists() || paths.bc.exists() || manifest.exists() {
        return Err("fixture slot and manifest must be new paths".into());
    }
    let sim = scenarios::perf_scale::p12_stock_fixture()?;
    let before = sim.world().humans.len();
    let start = Instant::now();
    sim.capture_slot(revision)
        .and_then(|capture| capture.encode())
        .and_then(|encoded| encoded.publish(root, slot))
        .map_err(|err| err.to_string())?;
    let encode_publish_ms = start.elapsed().as_secs_f64() * 1000.0;
    let start = Instant::now();
    let (reopened, header) =
        Simulation::load_revisioned_slot(root, slot).map_err(|err| err.to_string())?;
    let load_ms = start.elapsed().as_secs_f64() * 1000.0;
    if reopened.world().humans.len() != before
        || reopened.population_scale() != sim.population_scale()
    {
        return Err("fixture resident counts changed on reopen".into());
    }
    let tape = Tape::probe(&reopened, &header)?;
    let output = OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(manifest)
        .map_err(|err| err.to_string())?;
    serde_json::to_writer_pretty(output, &tape).map_err(|err| err.to_string())?;
    println!(
        "{}",
        serde_json::json!({
            "kind": "stock-smoke",
            "agents": before,
            "residents": reopened.population_scale().persons(before),
            "persons_per_agent": reopened.population_scale().persons_per_agent(),
            "slot_bytes": fs::metadata(paths.zip).map_err(|err| err.to_string())?.len(),
            "encode_publish_ms": encode_publish_ms,
            "load_ms": load_ms,
        })
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn p12_tape_checks_typed_water_and_purchase_outcomes_before_the_next_operation() {
        use simulation::map::WaterEdit;
        scenarios::ScenarioCtx::initialize();
        let world = || Simulation::new_authored_flat(1, 41).unwrap();
        let mut sim = world();
        let bytes = sim
            .encode_slot(SnapshotRevision::new(42))
            .unwrap()
            .into_snapshot_bytes();
        let header = Simulation::compressed_snapshot_header(&bytes).unwrap();
        let mut tape = Tape::probe(&sim, &header).unwrap();
        let commands = vec![
            WorldCommand::EditWater(WaterEdit::SetSeaLevel { level_dm: None }),
            WorldCommand::BuyTile {
                tile: LandTileId { x: 0, y: 0 },
            },
        ];
        let mut expected = world();
        expected.apply_commands(&commands);
        let mut receipts: Vec<_> = (0..commands.len())
            .map(|index| Receipt::read(index, &expected.read::<CommandOutcomes>()))
            .collect();
        let water = receipts[0].typed.take().unwrap();
        let purchase = receipts[1].typed.take().unwrap();
        assert!(matches!(water, TypedReceipt::WaterEdit(_)));
        assert!(matches!(purchase, TypedReceipt::TilePurchase(_)));
        receipts[0].typed = Some(water);
        receipts[1].typed = Some(purchase);
        tape.batches.insert(
            0,
            Batch {
                step: 0,
                advances: false,
                commands,
                receipts,
                state: vec![StateAssertion::WaterRevision {
                    revision: expected.map().environment().water_revision(),
                }],
            },
        );
        assert_eq!(
            playback(&mut sim, &header, &tape).unwrap().checked_receipts,
            5
        );
        for index in 0..2 {
            let saved = tape.batches[0].receipts[index].typed.take();
            let error = playback(&mut world(), &header, &tape).err().unwrap();
            assert!(
                error.contains(&format!("receipt mismatch in batch 0, input {index}")),
                "{error}"
            );
            tape.batches[0].receipts[index].typed = saved;
        }
    }

    #[test]
    fn p12_tape_admission_precedes_the_first_operation() {
        scenarios::ScenarioCtx::initialize();
        let mut sim = Simulation::new_authored_flat(1, 41).unwrap();
        let header_at = |revision| {
            let bytes = sim
                .encode_slot(SnapshotRevision::new(revision))
                .unwrap()
                .into_snapshot_bytes();
            Simulation::compressed_snapshot_header(&bytes).unwrap()
        };
        let matching = header_at(42);
        let other = header_at(43);
        let mut tape = Tape::probe(&sim, &other).unwrap();
        let before = sim.hashes();
        let tick = sim.get_tick();
        let sequence = sim.read::<CommandOutcomes>().batch_seq();
        let mut reject = |tape: &Tape, message: &str| {
            assert_eq!(
                playback(&mut sim, &matching, tape).err().as_deref(),
                Some(message)
            );
            assert_eq!(sim.hashes(), before);
            assert_eq!(sim.get_tick(), tick);
            assert_eq!(sim.read::<CommandOutcomes>().batch_seq(), sequence);
        };
        reject(&tape, "tape snapshot revision mismatch");
        tape.snapshot_revision = "42".into();
        tape.protocol = "commands.0".into();
        reject(&tape, "tape command protocol mismatch");
        tape.protocol = SnapshotHeader::command_protocol().into();
        tape.registry ^= 1;
        reject(&tape, "tape prototype registry mismatch");
        tape.registry ^= 1;
        tape.start_tick += 1;
        reject(&tape, "tape start tick mismatch");
    }
}
