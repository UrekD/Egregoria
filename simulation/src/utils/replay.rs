use crate::economy::population::PopulationScale;
use crate::utils::scheduler::SeqSchedule;
use crate::world_command::{CommandGuard, ReplayWorldCommand, WorldCommand, INACTIVE_DISTRICT_COMMAND};
use crate::{SaveLoadError, Simulation, SimulationOptions, INITIAL_TICK, START_COMMANDS};
use common::saveload::{Encoder, JSONPretty, SnapshotRevision, COMMAND_PROTOCOL_REVISION, JSON};
use prototypes::Tick;
use serde::ser::SerializeSeq;
use serde::{Deserialize, Serialize};
use std::io::{self, Write};
use std::ops::Range;
use std::sync::Arc;
use std::time::Duration;

// Captures share the old blocks. Recording after a capture copies at most
// one partial block. Playback flattens once to keep its borrowed batch API.
const REPLAY_BLOCK_LEN: usize = 256;
const PRE_ROOF_REPLAY_VERSION: &str = "0.15.0+commands.8";

#[derive(Debug, Clone)]
struct ReplayLog<T> {
    blocks: Vec<Arc<Vec<T>>>,
    len: usize,
}

impl<T> Default for ReplayLog<T> {
    fn default() -> Self {
        Self {
            blocks: Vec::new(),
            len: 0,
        }
    }
}

impl<T> ReplayLog<T> {
    fn iter(&self) -> impl Iterator<Item = &T> {
        self.blocks.iter().flat_map(|block| block.iter())
    }

    fn get(&self, index: usize) -> Option<&T> {
        self.blocks
            .get(index / REPLAY_BLOCK_LEN)?
            .get(index % REPLAY_BLOCK_LEN)
    }
}

impl<T: Clone> ReplayLog<T> {
    fn push(&mut self, item: T) {
        if self.len % REPLAY_BLOCK_LEN == 0 {
            self.blocks
                .push(Arc::new(Vec::with_capacity(REPLAY_BLOCK_LEN)));
        }
        Arc::make_mut(self.blocks.last_mut().unwrap()).push(item);
        self.len += 1;
    }
}

impl<T: Serialize> Serialize for ReplayLog<T> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serialize_replay_log(serializer, self.len, self.iter())
    }
}

impl<'de, T: Clone + Deserialize<'de>> Deserialize<'de> for ReplayLog<T> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut log = Self::default();
        for item in Vec::<T>::deserialize(deserializer)? {
            log.push(item);
        }
        Ok(log)
    }
}

fn serialize_replay_log<'a, T: Serialize + 'a, S: serde::Serializer>(
    serializer: S,
    len: usize,
    items: impl Iterator<Item = &'a T>,
) -> Result<S::Ok, S::Error> {
    let mut sequence = serializer.serialize_seq(Some(len))?;
    for item in items {
        sequence.serialize_element(item)?;
    }
    sequence.end()
}

type ReplayEntry = (Tick, WorldCommand);

#[derive(Debug, Clone)]
enum ReplayCommands {
    Recording(ReplayLog<ReplayEntry>),
    Playback(Arc<Vec<ReplayEntry>>),
}

impl ReplayCommands {
    fn len(&self) -> usize {
        match self {
            Self::Recording(log) => log.len,
            Self::Playback(commands) => commands.len(),
        }
    }

    fn get(&self, index: usize) -> Option<&ReplayEntry> {
        match self {
            Self::Recording(log) => log.get(index),
            Self::Playback(commands) => commands.get(index),
        }
    }

    fn validate_export(&self) -> io::Result<()> {
        let is_staged = |(_, command): &ReplayEntry| command.is_staged_district_command();
        let contains_staged = match self {
            Self::Recording(log) => log.iter().any(is_staged),
            Self::Playback(commands) => commands.iter().any(is_staged),
        };
        if contains_staged {
            return Err(invalid_replay(INACTIVE_DISTRICT_COMMAND));
        }
        Ok(())
    }

    fn push(&mut self, entry: ReplayEntry) {
        match self {
            Self::Recording(log) => log.push(entry),
            Self::Playback(commands) => Arc::make_mut(commands).push(entry),
        }
    }

    fn make_contiguous(&mut self) {
        if let Self::Recording(log) = self {
            let mut commands = Vec::with_capacity(log.len);
            for block in std::mem::take(&mut log.blocks) {
                let mut block = Arc::unwrap_or_clone(block);
                commands.append(&mut block);
            }
            *self = Self::Playback(Arc::new(commands));
        }
    }

    fn contiguous(&self) -> &[ReplayEntry] {
        match self {
            Self::Playback(commands) => commands,
            Self::Recording(_) => unreachable!("replay cursors use contiguous commands"),
        }
    }
}

impl Serialize for ReplayCommands {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.validate_export().map_err(serde::ser::Error::custom)?;
        match self {
            Self::Recording(log) => log.serialize(serializer),
            Self::Playback(commands) => commands.serialize(serializer),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Replay {
    #[serde(default)]
    pub version: String,
    pub enabled: bool,
    // Always encoded: bincode is positional, and skipping a None here would
    // desynchronise every field after it (the deferred_topology hazard).
    #[serde(default)]
    pub(crate) registry: Option<u64>,
    #[serde(deserialize_with = "deserialize_replay_commands")]
    commands: ReplayCommands,
    pub last_tick_recorded: Tick,
    // Always encoded for the same positional reason as `registry`.
    #[serde(default)]
    timeline: Option<ReplayTimeline>,
    // First batch recorded with contact checks against low elevated roads.
    // Older recordings and the prefix of a resumed recording use the old rule.
    // The joint replay identity bump retires unmarked tapes.
    #[serde(default)]
    walking_clearance_from: Option<usize>,
    #[serde(skip)]
    pub(crate) legacy_walking_clearance: bool,
    #[serde(skip)]
    obsolete_recording_discarded: bool,
    #[serde(default)]
    migrated_city: bool,
    #[serde(skip)]
    migrated_from_legacy_slot: bool,
}

fn deserialize_replay_commands<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<ReplayCommands, D::Error> {
    // Recorded 0.10.0 entries can contain zones larger than the live command limit.
    #[derive(Deserialize)]
    struct ReplayEntry(
        Tick,
        #[serde(deserialize_with = "ReplayWorldCommand::deserialize")] WorldCommand,
    );

    let mut log = ReplayLog::default();
    for ReplayEntry(tick, command) in Vec::<ReplayEntry>::deserialize(deserializer)? {
        log.push((tick, command));
    }
    Ok(ReplayCommands::Recording(log))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct ReplayTimeline {
    constructor_end: usize,
    steps: u64,
    batches: ReplayLog<ReplayBatch>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct ReplayBatch {
    // Count completed schedule steps, independent of changes to GameTime.
    step: u64,
    end: usize,
    steps_systems: bool,
    // A repair that passed its live guard starts sharing work at this input index.
    // Always encoded: bincode is positional, so skipping a None here would
    // desynchronise the batches that follow.
    #[serde(default)]
    deferred_topology: Option<usize>,
}

impl Default for Replay {
    fn default() -> Self {
        Self {
            version: replay_version(),
            enabled: false,
            registry: None,
            commands: ReplayCommands::Recording(ReplayLog::default()),
            last_tick_recorded: Tick::default(),
            timeline: None,
            walking_clearance_from: None,
            legacy_walking_clearance: false,
            obsolete_recording_discarded: false,
            migrated_city: false,
            migrated_from_legacy_slot: false,
        }
    }
}

impl Replay {
    /// Whether loading the city discarded an incompatible embedded recording.
    pub fn obsolete_recording_discarded(&self) -> bool {
        self.obsolete_recording_discarded
    }

    pub fn migrated_city(&self) -> bool {
        self.migrated_city
    }

    pub fn migrated_from_legacy_slot(&self) -> bool {
        self.migrated_from_legacy_slot
    }

    pub(crate) fn check_registry(&self) -> io::Result<()> {
        crate::check_prototype_registry(self.registry).map_err(replay_decode_error)
    }

    pub(crate) fn bootstrap_options(&self) -> io::Result<SimulationOptions> {
        match self.commands.get(0) {
            Some((Tick(INITIAL_TICK), WorldCommand::Init(options))) => {
                self.initial_population_scale(options)?;
                if !options.valid_for_bootstrap() {
                    return Err(invalid_replay(
                        "Replay Init contains invalid new-game options",
                    ));
                }
                Ok(**options)
            }
            _ => Err(invalid_replay(
                "Replay must begin with Init at the initial tick",
            )),
        }
    }

    pub(crate) fn validate_population_scale(&self, scale: PopulationScale) -> io::Result<()> {
        if self
            .recorded_population_scale()?
            .is_some_and(|recorded| recorded != scale)
        {
            return Err(invalid_replay(
                "Replay Init population ratio does not match the snapshot",
            ));
        }
        Ok(())
    }

    fn recorded_population_scale(&self) -> io::Result<Option<PopulationScale>> {
        match self.commands.get(0) {
            Some((_, WorldCommand::Init(options))) => {
                self.initial_population_scale(options).map(Some)
            }
            _ => Ok(None),
        }
    }

    fn initial_population_scale(&self, options: &SimulationOptions) -> io::Result<PopulationScale> {
        let scale = options.population_scale().map_err(|error| {
            io::Error::new(io::ErrorKind::InvalidData, format!("Replay Init: {error}"))
        })?;
        if replay_release(&self.version) == crate::PRE_SCALE_VERSION
            && scale != PopulationScale::REALISTIC
        {
            return Err(invalid_replay(
                "pre-SCALE replay must use Realistic population",
            ));
        }
        Ok(scale)
    }

    pub(crate) fn bootstrap_end(&self) -> io::Result<usize> {
        let tiled = self.bootstrap_options()?.land_mode == crate::map::LandMode::Tiled;
        let Some(timeline) = &self.timeline else {
            if tiled {
                return Err(invalid_replay("A tiled replay requires a batch timeline"));
            }
            // Older recordings include the commands but no constructor boundary.
            let starters: Vec<(u32, WorldCommand)> = JSON::decode(START_COMMANDS.as_bytes())?;
            let end = 1 + starters.len();
            let matches_starters = end <= self.commands.len()
                && (1..end).zip(starters).all(|(index, (_, starter))| {
                    let (tick, actual) = self.commands.get(index).unwrap();
                    *tick == Tick(INITIAL_TICK)
                        && JSON::encode(actual).is_ok_and(|actual| {
                            JSON::encode(&starter).is_ok_and(|starter| actual == starter)
                        })
                });
            return Ok(if matches_starters { end } else { 1 });
        };

        let end = timeline.constructor_end;
        // The constructor can contain the optional plot layout followed by
        // the starter rail. Validate it before allocating or initializing a
        // world. Import and ordinary editor commands belong to playback.
        if end == 0 || end > 5 || end > self.commands.len() {
            return Err(invalid_replay("Invalid replay constructor batch"));
        }
        let commands: Vec<_> = (1..end)
            .map(|index| self.commands.get(index).unwrap())
            .collect();
        let valid = {
            let commands = match commands.as_slice() {
                [(Tick(INITIAL_TICK), WorldCommand::SetLotLayout(_)), rest @ ..] => rest,
                _ => commands.as_slice(),
            };
            match commands {
                [] => true,
                [(Tick(INITIAL_TICK), WorldCommand::MapMakeMultipleConnections(projects, links)), (
                    Tick(INITIAL_TICK),
                    WorldCommand::MapBuildSpecialBuilding {
                        kind: crate::map::BuildingKind::RailFreightStation(_),
                        zone: None,
                        ..
                    },
                ), (Tick(INITIAL_TICK), WorldCommand::AddTrain { n_wagons, .. })] => {
                    projects.len() <= 512
                        && links.len() <= 256
                        && links
                            .iter()
                            .map(|(_, _, _, pattern)| pattern.lanes().count())
                            .try_fold(0usize, |total, count| {
                                total.checked_add(count).filter(|&total| total <= 512)
                            })
                            .is_some()
                        && *n_wagons <= 128
                }
                _ => false,
            }
        };
        if !valid || (tiled && end != 1) {
            return Err(invalid_replay("Invalid replay constructor batch"));
        }

        let mut previous_end = end;
        let mut first_step = 0;
        for batch in timeline.batches.iter() {
            if batch.end <= previous_end
                || (tiled && batch.end - previous_end > 256)
                || batch.end > self.commands.len()
                || batch.step < first_step
                || batch.step > timeline.steps
                || (batch.steps_systems && batch.step == timeline.steps)
            {
                return Err(invalid_replay("Invalid replay batch boundary"));
            }
            if let Some(index) = batch.deferred_topology {
                if index >= batch.end - previous_end
                    || !self
                        .commands
                        .get(previous_end + index)
                        .is_some_and(|(_, command)| command.shares_topology_work())
                {
                    return Err(invalid_replay("Invalid deferred topology command"));
                }
            }
            previous_end = batch.end;
            first_step = batch.step + u64::from(batch.steps_systems);
        }
        if previous_end != self.commands.len() {
            return Err(invalid_replay(
                "Replay timeline does not cover all commands",
            ));
        }
        Ok(end)
    }

    pub(crate) fn has_timeline(&self) -> bool {
        self.timeline.is_some()
    }

    pub(crate) fn commands(&self, range: Range<usize>) -> impl Iterator<Item = &WorldCommand> {
        range.map(|index| &self.commands.get(index).unwrap().1)
    }

    #[cfg(test)]
    pub(crate) fn batch_boundaries(&self) -> Vec<(u64, usize, bool)> {
        self.timeline
            .as_ref()
            .unwrap()
            .batches
            .iter()
            .map(|batch| (batch.step, batch.end, batch.steps_systems))
            .collect()
    }

    pub(crate) fn command_count(&self) -> usize {
        self.commands.len()
    }

    pub(crate) fn record_walking_clearance(&mut self, batch_start: usize) {
        self.walking_clearance_from.get_or_insert(batch_start);
    }

    pub(crate) fn record_constructor_end(&mut self, tick: Tick) {
        if self.enabled {
            self.timeline = Some(ReplayTimeline {
                constructor_end: self.commands.len(),
                steps: 0,
                batches: ReplayLog::default(),
            });
            self.last_tick_recorded = tick;
        }
    }

    pub(crate) fn record_batch(
        &mut self,
        start: usize,
        steps_systems: bool,
        tick: Tick,
        deferred_topology: Option<usize>,
    ) {
        if let Some(timeline) = &mut self.timeline {
            let end = self.commands.len();
            if start != end {
                timeline.batches.push(ReplayBatch {
                    step: timeline.steps,
                    end,
                    steps_systems,
                    deferred_topology,
                });
                self.last_tick_recorded = tick;
            }
        }
    }

    pub(crate) fn record_step(&mut self, tick: Tick) {
        self.last_tick_recorded = tick;
        if let Some(timeline) = &mut self.timeline {
            timeline.steps += 1;
        }
    }

    pub fn push(&mut self, tick: Tick, command: WorldCommand) {
        if matches!(command, WorldCommand::Init(_)) && self.commands.len() == 0 {
            self.registry = prototypes::try_prototypes().map(|p| p.fingerprint());
        }
        self.commands.push((tick, command));
    }
}

fn invalid_replay(message: &'static str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}

pub(crate) fn replay_version() -> String {
    format!("{}+{COMMAND_PROTOCOL_REVISION}", crate::VERSION)
}

fn replay_release(version: &str) -> &str {
    version.split_once('+').map_or(version, |(release, _)| release)
}

pub(crate) fn replay_version_error(version: &str) -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        format!(
            "Replay has version {version:?}, expected {:?}",
            replay_version()
        ),
    )
}

fn replay_corrupt(error: io::Error) -> SaveLoadError {
    SaveLoadError::Corrupt {
        version: None,
        reason: format!("replay sidecar: {error}"),
    }
}

fn replay_decode_error(error: SaveLoadError) -> io::Error {
    match error {
        SaveLoadError::Incompatible { version } | SaveLoadError::IncompatibleReplay { version } => {
            replay_version_error(&version)
        }
        error => io::Error::new(io::ErrorKind::InvalidData, error),
    }
}

pub(crate) struct ReplayJson;

#[derive(Deserialize)]
struct ReplayHeader {
    #[serde(default)]
    version: String,
    #[serde(default)]
    enabled: bool,
    #[serde(default)]
    revision: Option<u128>,
    #[serde(default)]
    registry: Option<u64>,
}

impl ReplayHeader {
    fn decode(bytes: &[u8]) -> Result<Self, SaveLoadError> {
        // Read the header before decoding commands, regardless of JSON field order.
        let header: Self = JSON::decode(bytes).map_err(replay_corrupt)?;
        header.check_version()
    }

    fn check_version(self) -> Result<Self, SaveLoadError> {
        if self.version != replay_version() {
            let version = self.version;
            return Err(if crate::compatible_save_version(replay_release(&version)) {
                SaveLoadError::IncompatibleReplay { version }
            } else {
                SaveLoadError::Incompatible { version }
            });
        }
        Ok(self)
    }
}

impl ReplayJson {
    pub(crate) const RESOURCE_NAME: &'static str = "replay";

    // Streaming writers must validate before starting the JSON envelope.
    pub(crate) fn encode_writer(replay: &Replay, output: impl Write) -> io::Result<()> {
        replay.commands.validate_export()?;
        JSON::encode_writer(replay, output)
    }

    /// Reads the replay resource in a Current snapshot. The pre-roof identity
    /// `0.15.0+commands.8` is the only legacy exception. Its recording is discarded.
    /// Standalone replays require the current identity.
    pub(crate) fn decode_snapshot(bytes: &[u8]) -> io::Result<Replay> {
        let header: ReplayHeader = JSON::decode(bytes)?;
        if header.version == PRE_ROOF_REPLAY_VERSION {
            let legacy: LegacySnapshotReplay = JSON::decode(bytes)?;
            let discarded = legacy.enabled || legacy.commands || legacy.timeline.is_some();
            if discarded || header.registry.is_some() {
                crate::check_prototype_registry(header.registry).map_err(replay_decode_error)?;
            }
            return Ok(Replay {
                obsolete_recording_discarded: discarded,
                migrated_city: discarded,
                ..Replay::default()
            });
        }
        let header = header.check_version().map_err(replay_decode_error)?;
        if header.enabled || header.registry.is_some() {
            crate::check_prototype_registry(header.registry).map_err(replay_decode_error)?;
        }
        let replay: Replay = JSON::decode(bytes)?;
        if replay.migrated_city && (replay.enabled || replay.command_count() != 0 || replay.timeline.is_some()) {
            return Err(invalid_replay("migrated city contains an active recording"));
        }
        Ok(replay)
    }

    pub(crate) fn decode_legacy_snapshot(
        bytes: &[u8],
        schema: crate::SnapshotSchema,
        snapshot_version: &str,
    ) -> Result<Replay, SaveLoadError> {
        let header: ReplayHeader = JSON::decode(bytes).map_err(replay_corrupt)?;
        if !schema.accepts_legacy_replay(&header.version, snapshot_version) {
            return Err(SaveLoadError::IncompatibleReplay { version: header.version });
        }
        let legacy: LegacySnapshotReplay = JSON::decode(bytes).map_err(replay_corrupt)?;
        let discarded = legacy.enabled || legacy.commands || legacy.timeline.is_some();
        if discarded || header.registry.is_some() {
            schema.check_registry(header.registry)?;
        }
        Ok(Replay {
            obsolete_recording_discarded: discarded,
            migrated_city: true,
            migrated_from_legacy_slot: true,
            ..Replay::default()
        })
    }

    #[cfg(test)]
    pub(crate) fn encode_sidecar(
        replay: &Replay,
        revision: SnapshotRevision,
    ) -> io::Result<Vec<u8>> {
        let mut bytes = Vec::new();
        Self::write_sidecar(replay, revision, &mut bytes)?;
        Ok(bytes)
    }

    pub(crate) fn write_sidecar(
        replay: &Replay,
        revision: SnapshotRevision,
        output: impl Write,
    ) -> io::Result<()> {
        replay.commands.validate_export()?;
        #[derive(Serialize)]
        struct Sidecar<'a> {
            revision: u128,
            #[serde(flatten)]
            replay: &'a Replay,
        }

        JSONPretty::encode_writer(
            &Sidecar {
                revision: revision.get(),
                replay,
            },
            output,
        )
    }

    pub(crate) fn decode_sidecar(
        bytes: &[u8],
        revision: Option<SnapshotRevision>,
    ) -> Result<Replay, SaveLoadError> {
        let header = ReplayHeader::decode(bytes)?;
        crate::check_prototype_registry(header.registry)?;
        if header.revision != revision.map(SnapshotRevision::get) {
            return Err(replay_corrupt(invalid_replay(
                "Replay revision does not match the snapshot",
            )));
        }
        let replay: Replay = JSON::decode(bytes).map_err(replay_corrupt)?;
        replay.recorded_population_scale().map_err(replay_corrupt)?;
        Ok(replay)
    }
}

#[derive(Deserialize)]
struct LegacySnapshotReplay {
    enabled: bool,
    #[serde(deserialize_with = "contains_legacy_commands")]
    commands: bool,
    #[serde(default)]
    timeline: Option<serde::de::IgnoredAny>,
}

fn contains_legacy_commands<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<bool, D::Error> {
    struct Commands;
    impl<'de> serde::de::Visitor<'de> for Commands {
        type Value = bool;

        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            formatter.write_str("a replay command sequence")
        }

        fn visit_seq<A: serde::de::SeqAccess<'de>>(self, mut seq: A) -> Result<bool, A::Error> {
            let found = seq.next_element::<serde::de::IgnoredAny>()?.is_some();
            while seq.next_element::<serde::de::IgnoredAny>()?.is_some() {}
            Ok(found)
        }
    }
    deserializer.deserialize_seq(Commands)
}

impl Encoder for ReplayJson {
    const EXTENSION: &'static str = JSON::EXTENSION;

    fn encode(replay: &impl Serialize) -> io::Result<Vec<u8>> {
        JSON::encode(replay)
    }

    fn decode<T: serde::de::DeserializeOwned>(bytes: &[u8]) -> io::Result<T> {
        let header = ReplayHeader::decode(bytes).map_err(replay_decode_error)?;
        if header.enabled || header.registry.is_some() {
            crate::check_prototype_registry(header.registry).map_err(replay_decode_error)?;
        }
        JSON::decode(bytes)
    }
}

pub struct SimulationReplayLoader {
    pub replay: Replay,
    pub pastt: Tick,
    pub idx: usize,
    pub speed: usize,
    pub advance_n_ticks: usize,
    steps: u64,
    batch: usize,
    legacy_groups: Vec<usize>,
}

impl SimulationReplayLoader {
    /// Build and decode a versioned command sidecar for playback from an existing
    /// snapshot. Batch steps count completed steps since that snapshot.
    pub fn checkpoint_playback<'a>(
        start: Tick,
        revision: SnapshotRevision,
        steps: u64,
        batches: impl IntoIterator<Item = (u64, bool, &'a [WorldCommand])>,
    ) -> Result<Self, SaveLoadError> {
        let mut replay = Replay {
            enabled: true,
            registry: prototypes::try_prototypes().map(|registry| registry.fingerprint()),
            ..Replay::default()
        };
        replay.record_constructor_end(start);
        let mut earliest = 0;
        for (step, advances, commands) in batches {
            if step < earliest || step > steps || (advances && step == steps) || commands.is_empty()
            {
                return Err(replay_corrupt(invalid_replay("Invalid checkpoint replay batch")));
            }
            let tick = start.0.checked_add(step)
                .map(Tick).ok_or_else(|| replay_corrupt(invalid_replay("Replay clock overflow")))?;
            let first = replay.command_count();
            if commands
                .iter()
                .any(|command| matches!(command, WorldCommand::MapMakeWalkingPath { .. }))
            {
                replay.record_walking_clearance(first);
            }
            for command in commands {
                replay.push(tick, command.clone());
            }
            replay.timeline.as_mut().unwrap().steps = step;
            replay.record_batch(first, advances, tick, None);
            earliest = step + u64::from(advances);
        }
        replay.timeline.as_mut().unwrap().steps = steps;
        replay.last_tick_recorded = start.0.checked_add(steps)
            .map(Tick).ok_or_else(|| replay_corrupt(invalid_replay("Replay clock overflow")))?;
        let mut bytes = Vec::new();
        ReplayJson::write_sidecar(&replay, revision, &mut bytes).map_err(replay_corrupt)?;
        let replay = ReplayJson::decode_sidecar(&bytes, Some(revision))?;
        Ok(Self::new(replay, start, 0))
    }

    pub(crate) fn new(mut replay: Replay, pastt: Tick, idx: usize) -> Self {
        replay.commands.make_contiguous();
        let mut legacy_groups = Vec::new();
        if !replay.has_timeline() {
            for (offset, pair) in replay
                .commands
                .contiguous()
                .get(idx..)
                .unwrap_or_default()
                .windows(2)
                .enumerate()
            {
                let next = idx + offset + 1;
                if pair[0].0 != pair[1].0 || replay.walking_clearance_from == Some(next) {
                    legacy_groups.push(next);
                }
            }
            if idx < replay.commands.len() {
                legacy_groups.push(replay.commands.len());
            }
        }
        Self {
            replay,
            pastt,
            idx,
            speed: 1,
            advance_n_ticks: 0,
            steps: 0,
            batch: 0,
            legacy_groups,
        }
    }

    /// Check the complete playback envelope before handing the cursor to a
    /// driver. Constructor operations have already run during bootstrap.
    pub fn validate_batches(
        &self,
        mut fits: impl FnMut(&[(Tick, WorldCommand)]) -> bool,
    ) -> io::Result<()> {
        let mut first = self.idx;
        let ends = self
            .replay
            .timeline
            .iter()
            .flat_map(|timeline| {
                timeline
                    .batches
                    .iter()
                    .skip(self.batch)
                    .map(|batch| batch.end)
            })
            .chain(self.legacy_groups.iter().skip(self.batch).copied());
        for end in ends {
            if !fits(&self.replay.commands.contiguous()[first..end]) {
                return Err(invalid_replay(
                    "Replay batch exceeds the simulation admission limit",
                ));
            }
            first = end;
        }
        Ok(())
    }

    pub fn step_progress(&self) -> Option<(u64, u64)> {
        self.replay
            .timeline
            .as_ref()
            .map(|timeline| (self.steps, timeline.steps))
    }

    /// Returns true if the replay is finished.
    pub fn advance_tick(&mut self, sim: &mut Simulation, schedule: &mut SeqSchedule) -> bool {
        let count = if self.speed == 0 {
            std::mem::take(&mut self.advance_n_ticks)
        } else {
            self.speed
        };
        let mut budget = ReplayBudget::new(count);
        loop {
            if let ReplayAdvance::Settled { complete } =
                self.advance_one(sim, schedule, &mut budget)
            {
                self.pastt = Tick(sim.get_tick());
                return complete;
            }
        }
    }

    /// Apply at most one atomic batch or run one schedule step. A positive
    /// timeline budget settles instant edits at the destination step.
    pub fn advance_one(
        &mut self,
        sim: &mut Simulation,
        schedule: &mut SeqSchedule,
        budget: &mut ReplayBudget,
    ) -> ReplayAdvance {
        let operation = match self.next_operation(Tick(sim.get_tick()), budget) {
            ReplayNext::Run(operation) => operation,
            ReplayNext::Settled { complete } => return ReplayAdvance::Settled { complete },
        };
        let commands = self
            .commands_for(operation)
            .iter()
            .map(|(_, command)| command);
        operation.apply(sim, schedule, commands);
        self.commit_operation(operation, Tick(sim.get_tick()), budget)
    }

    /// Plan the next operation without consuming the cursor or its step budget.
    pub fn next_operation(&self, tick: Tick, budget: &ReplayBudget) -> ReplayNext {
        let (end, advanced, deferred_topology) = if let Some(timeline) = &self.replay.timeline {
            let next = timeline.batches.get(self.batch);
            let ready = next.filter(|batch| batch.step == self.steps);
            if let Some(batch) = ready.filter(|batch| budget.started && !batch.steps_systems) {
                (Some(batch.end), false, batch.deferred_topology)
            } else if self.steps == timeline.steps || budget.remaining == 0 {
                return ReplayNext::Settled {
                    complete: self.steps == timeline.steps && next.is_none(),
                };
            } else {
                (
                    ready.map(|batch| batch.end),
                    true,
                    ready.and_then(|batch| batch.deferred_topology),
                )
            }
        } else {
            let next = self.legacy_groups.get(self.batch).copied();
            if budget.remaining > 0
                && next.is_some()
                && tick >= self.replay.commands.contiguous()[self.idx].0
            {
                (next, false, None)
            } else if budget.remaining == 0
                || (next.is_none() && tick >= self.replay.last_tick_recorded)
            {
                return ReplayNext::Settled {
                    complete: next.is_none() && tick >= self.replay.last_tick_recorded,
                };
            } else {
                (None, true, None)
            }
        };

        ReplayNext::Run(ReplayOperation {
            start: self.idx,
            end,
            advanced,
            deferred_topology,
            legacy_walking_clearance: self
                .replay
                .walking_clearance_from
                .is_none_or(|first| self.idx < first),
        })
    }

    pub fn commands_for(&self, operation: ReplayOperation) -> &[(Tick, WorldCommand)] {
        &self.replay.commands.contiguous()
            [operation.start..operation.end.unwrap_or(operation.start)]
    }

    /// Consume an operation once it has been applied to the published world.
    pub fn commit_operation(
        &mut self,
        operation: ReplayOperation,
        tick: Tick,
        budget: &mut ReplayBudget,
    ) -> ReplayAdvance {
        debug_assert_eq!(operation.start, self.idx);
        if operation.advanced {
            self.steps += 1;
            budget.remaining -= 1;
        }
        let batch = operation.end.map(|end| {
            self.idx = end;
            self.batch += 1;
            self.batch - 1
        });
        self.pastt = tick;
        ReplayAdvance::Operation {
            step: self.steps,
            batch,
            tick: self.pastt,
            advanced: operation.advanced,
        }
    }
}

pub type ReplayCursor = SimulationReplayLoader;

pub enum ReplayNext {
    Run(ReplayOperation),
    Settled { complete: bool },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReplayOperation {
    start: usize,
    end: Option<usize>,
    advanced: bool,
    deferred_topology: Option<usize>,
    legacy_walking_clearance: bool,
}

impl ReplayOperation {
    pub fn advances(self) -> bool {
        self.advanced
    }

    /// Apply the commands returned by the cursor for this operation.
    pub fn apply<'a>(
        self,
        sim: &mut Simulation,
        schedule: &mut SeqSchedule,
        commands: impl IntoIterator<Item = &'a WorldCommand>,
    ) -> Duration {
        // The live guard already passed. Keep the same preparation order on playback.
        let guard = self.deferred_topology.map(|index| CommandGuard {
            index,
            check: &|_, _| true,
        });
        // Apply this batch with the walking clearance rule used by its recording.
        let previous = std::mem::replace(
            &mut sim.write::<Replay>().legacy_walking_clearance,
            self.legacy_walking_clearance,
        );
        let elapsed = if self.advanced {
            sim.tick_with_command_guard(schedule, commands, guard.as_ref())
        } else {
            sim.apply_commands_with_guard(commands, guard.as_ref());
            Duration::ZERO
        };
        sim.write::<Replay>().legacy_walking_clearance = previous;
        elapsed
    }
}

pub struct ReplayBudget {
    remaining: usize,
    started: bool,
}

impl ReplayBudget {
    pub fn new(steps: usize) -> Self {
        Self {
            remaining: steps,
            started: steps != 0,
        }
    }
}

#[derive(Debug)]
pub enum ReplayAdvance {
    Operation {
        step: u64,
        batch: Option<usize>,
        tick: Tick,
        advanced: bool,
    },
    Settled {
        complete: bool,
    },
}

#[cfg(test)]
#[test]
fn scale_t1_replay_boundary_keeps_legacy_edit_pending() {
    let mut sim = crate::tests::TestCtx::new().g;
    let mut schedule = Simulation::schedule();
    let initial = sim.get_tick();
    let command = WorldCommand::SetGameTime(prototypes::GameTime::new(Tick(initial + 20)));
    let mut legacy = Replay::default();
    legacy.push(Tick(initial + 1), command.clone());
    let mut timeline = legacy.clone();
    timeline.timeline = Some(ReplayTimeline {
        constructor_end: 0,
        steps: 1,
        batches: ReplayLog::default(),
    });
    timeline
        .timeline
        .as_mut()
        .unwrap()
        .batches
        .push(ReplayBatch {
            step: 1,
            end: 1,
            steps_systems: false,
            deferred_topology: None,
        });
    let mut legacy = SimulationReplayLoader::new(legacy, Tick(initial), 0);
    let mut timeline = SimulationReplayLoader::new(timeline, Tick(initial), 0);
    for (cursor, expected, pending) in [
        (&mut legacy, initial + 1, 0),
        (&mut timeline, initial + 20, 1),
    ] {
        let mut budget = ReplayBudget::new(1);
        loop {
            if matches!(
                cursor.advance_one(&mut sim, &mut schedule, &mut budget),
                ReplayAdvance::Settled { .. }
            ) {
                break;
            }
        }
        assert_eq!(sim.get_tick(), expected);
        assert_eq!(cursor.idx, pending);
        *sim.write::<prototypes::GameTime>() = prototypes::GameTime::new(Tick(initial));
    }
}

#[cfg(test)]
#[test]
fn scale_t1_fix_rejects_import_in_replay_constructor() {
    crate::tests::init_test_simulation();
    let mut replay = Replay::default();
    let options = SimulationOptions {
        terrain_size: crate::NewGameOptions::MIN_TERRAIN_CHUNKS,
        preset: crate::MapPreset::Flat,
        ..SimulationOptions::LEGACY
    };
    replay.push(Tick(INITIAL_TICK), WorldCommand::Init(Box::new(options)));
    replay.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
    replay.enabled = true;
    replay.record_constructor_end(Tick(INITIAL_TICK));
    assert!(matches!(
        Simulation::try_from_replay(replay),
        Err(err) if err.to_string() == "Invalid replay constructor batch"
    ));
}

#[cfg(test)]
#[test]
fn p7_snapshot_discards_active_or_nonempty_p6_replay() {
    crate::tests::init_test_simulation();
    let registry = crate::STOCK_PRE_FIRE_REGISTRY;
    let mut replay = Replay {
        version: crate::PRE_P7_VERSION.to_owned(),
        enabled: true,
        registry: Some(registry),
        ..Replay::default()
    };
    let assert_discarded = |replay: &Replay| {
        let bytes = JSON::encode(replay).unwrap();
        let restored = ReplayJson::decode_legacy_snapshot(&bytes, crate::SnapshotSchema::P6, crate::PRE_P7_VERSION).unwrap();
        assert!(restored.obsolete_recording_discarded());
        assert!(!restored.enabled);
        assert_eq!(restored.command_count(), 0);
    };
    assert_discarded(&replay);

    replay.enabled = false;
    replay.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
    assert_discarded(&replay);

    let registry = crate::STOCK_PRE_SCALE_REGISTRY;
    let obsolete = format!(
        r#"{{"version":"0.11.0","enabled":true,"registry":{registry},"commands":[[1,{{"Obsolete":[]}}]]}}"#
    );
    let obsolete = obsolete.as_bytes();
    assert!(ReplayJson::decode_legacy_snapshot(obsolete, crate::SnapshotSchema::PreScale, crate::PRE_SCALE_VERSION)
        .unwrap()
        .obsolete_recording_discarded());
    assert!(matches!(
        ReplayJson::decode_sidecar(obsolete, None),
        Err(crate::SaveLoadError::IncompatibleReplay { .. })
    ));
}

#[cfg(test)]
#[test]
fn hotfix_release_rejects_old_replays_and_loads_their_snapshots() {
    let sim = crate::tests::TestCtx::new().g;
    let registry = crate::STOCK_PRE_FIRE_REGISTRY;
    assert_eq!(replay_version(), "0.16.0+commands.10");
    for release in ["0.12.0", "0.12.9", "0.13.0", "0.13.1"] {
        let mut prior = Replay {
            version: format!("{release}+commands.2"),
            enabled: true,
            registry: Some(registry),
            ..Replay::default()
        };
        prior.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
        let revision = SnapshotRevision::new(1);
        let bytes = ReplayJson::encode_sidecar(&prior, revision).unwrap();
        assert!(matches!(
            ReplayJson::decode_sidecar(&bytes, Some(revision)),
            Err(SaveLoadError::IncompatibleReplay { version }) if version == prior.version
        ));
        let header = crate::RegistrySlotSnapshotHeader {
            slot: crate::SlotSnapshotHeader {
                magic: crate::REGISTRY_SLOT_MAGIC,
                version: release.to_owned(),
                revision,
            },
            registry,
        };
        let mut resources = sim.snapshot_resources(true, usize::MAX).unwrap();
        for name in [
            "service_incidents", "site_remnants", "fire_fleet", "driveway_traffic", "property_parking",
            "surface_lots", "passenger_journey_stats", "passenger_rail", "passenger_rail_refresh", "passenger_tram",
                "mode_costs", "removed_props",
        ]
        .into_iter()
        .chain(crate::HOUSEHOLD_RESOURCES)
        .chain(crate::NEW_SERVICE_RESOURCES)
        {
            resources.remove(name);
        }
        resources.insert("prototype_registry".into(), common::saveload::Bincode::encode(&registry).unwrap());
        resources.insert("replay".to_owned(), bytes);
        let payload = crate::SimulationSer {
            header: crate::SaveHeader {
                version: release.to_owned(),
            },
            world: &sim.world,
            res: resources,
        };
        let bytes = common::saveload::CompressedBincode::encode(&(header, payload)).unwrap();
        let loaded =
            Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
        assert_eq!(loaded.get_tick(), sim.get_tick());
        assert!(loaded.read::<Replay>().obsolete_recording_discarded());
    }
}

#[cfg(test)]
#[test]
fn int_b_f_current_save_keeps_only_the_pre_roof_replay_exception() {
    let sim = crate::tests::TestCtx::new().g;
    let mut prior = Replay {
        version: PRE_ROOF_REPLAY_VERSION.to_owned(),
        enabled: true,
        registry: Some(prototypes::prototypes().fingerprint()),
        ..Replay::default()
    };
    prior.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
    let revision = SnapshotRevision::new(1);
    let sidecar = ReplayJson::encode_sidecar(&prior, revision).unwrap();
    assert!(matches!(
        Simulation::decode_replay_sidecar(&sidecar, Some(revision)),
        Err(SaveLoadError::IncompatibleReplay { version }) if version == PRE_ROOF_REPLAY_VERSION
    ));
    *sim.write::<Replay>() = prior;
    let bytes = sim.encode_slot(revision).unwrap().into_snapshot_bytes();
    let loaded = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(loaded.get_tick(), sim.get_tick());
    {
        let replay = loaded.read::<Replay>();
        assert_eq!(replay.version, replay_version());
        assert!(replay.migrated_city() && replay.obsolete_recording_discarded());
        assert!(!replay.migrated_from_legacy_slot());
        assert!(!replay.enabled);
        assert_eq!(replay.command_count(), 0);
    }

    for identity in ["0.15.0+commands.9", "0.15.1+commands.9"] {
        sim.write::<Replay>().version = identity.to_owned();
        let bytes = sim.encode_slot(revision).unwrap().into_snapshot_bytes();
        assert!(matches!(
            Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES),
            Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains(identity)
        ));
    }
}

#[cfg(test)]
#[test]
fn v0_15_0_snapshots_load_and_their_replays_are_discarded() {
    v0_15_x_snapshot_loads_households_off("0.15.0", "0.15.0+commands.9");
}

#[cfg(test)]
#[test]
fn v0_15_0_dev_build_snapshots_with_pre_roof_replays_still_load() {
    v0_15_x_snapshot_loads_households_off("0.15.0", PRE_ROOF_REPLAY_VERSION);
}

#[cfg(test)]
#[test]
fn v0_15_1_snapshot_loads_as_a_legacy_households_off_city() {
    v0_15_x_snapshot_loads_households_off("0.15.1", "0.15.1+commands.9");
}

#[cfg(test)]
fn v0_15_x_snapshot_loads_households_off(snapshot_version: &str, replay_version: &str) {
    use common::saveload::Bincode;

    let sim = crate::tests::TestCtx::new().g;
    let registry = crate::SnapshotSchema::PreTram.registry().unwrap();
    let mut prior = Replay {
        version: replay_version.to_owned(),
        enabled: true,
        registry: Some(registry),
        ..Replay::default()
    };
    prior.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
    let revision = SnapshotRevision::new(1);
    let bytes = ReplayJson::encode_sidecar(&prior, revision).unwrap();
    assert!(
        matches!(
            ReplayJson::decode_sidecar(&bytes, Some(revision)),
            Err(SaveLoadError::IncompatibleReplay { version }) if version == prior.version
        ),
        "standalone replay from v{snapshot_version} should be refused"
    );
    let header = crate::RegistrySlotSnapshotHeader {
        slot: crate::SlotSnapshotHeader {
            magic: crate::REGISTRY_SLOT_MAGIC,
            version: snapshot_version.to_owned(),
            revision,
        },
        registry,
    };
    let mut resources = sim.snapshot_resources(true, usize::MAX).unwrap();
    resources.insert(
        "prototype_registry".into(),
        Bincode::encode(&registry).unwrap(),
    );
    for name in ["passenger_tram", "mode_costs", "removed_props"]
        .into_iter()
        .chain(crate::NEW_SERVICE_RESOURCES)
        .chain(crate::HOUSEHOLD_RESOURCES)
    {
        assert!(resources.remove(name).is_some());
    }
    resources.insert("replay".to_owned(), bytes);
    let payload = crate::SimulationSer {
        header: crate::SaveHeader {
            version: snapshot_version.to_owned(),
        },
        world: &sim.world,
        res: resources,
    };
    let bytes = common::saveload::CompressedBincode::encode(&(header, payload)).unwrap();
    let loaded = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(loaded.get_tick(), sim.get_tick());
    let replay = loaded.read::<Replay>();
    assert!(replay.obsolete_recording_discarded() && replay.migrated_city() && !replay.enabled);
    // Households-off: the legacy city runs the pre-P10 matcher and an inert
    // demography.
    assert!(!loaded.read::<crate::souls::demography::Demography>().is_active());
    assert!(!loaded.read::<crate::economy::jobtiers::JobTiers>().indexed);
}

#[cfg(test)]
#[test]
fn pre_passenger_snapshot_of_the_stock_releases_discards_their_recording() {
    for release in [crate::PRE_PASSENGER_VERSION, "0.14.1", "0.14.2"] {
        pre_passenger_snapshot_discards_its_recording(release);
    }
}

#[cfg(test)]
fn pre_passenger_snapshot_discards_its_recording(release: &str) {
    let sim = crate::tests::TestCtx::new().g;
    let registry = crate::STOCK_PRE_PASSENGER_REGISTRY;
    assert_ne!(registry, prototypes::prototypes().fingerprint());
    let mut prior = Replay {
        version: format!("{release}+commands.7"),
        enabled: true,
        registry: Some(registry),
        ..Replay::default()
    };
    prior.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
    let revision = SnapshotRevision::new(1);
    let bytes = ReplayJson::encode_sidecar(&prior, revision).unwrap();
    assert!(
        matches!(
            ReplayJson::decode_sidecar(&bytes, Some(revision)),
            Err(SaveLoadError::IncompatibleReplay { version }) if version == prior.version
        ),
        "standalone replay from v{release} should be refused"
    );
    let header = crate::RegistrySlotSnapshotHeader {
        slot: crate::SlotSnapshotHeader {
            magic: crate::REGISTRY_SLOT_MAGIC,
            version: release.to_owned(),
            revision,
        },
        registry,
    };
    let mut resources = sim.snapshot_resources(true, usize::MAX).unwrap();
    for name in [
        "passenger_journey_stats",
        "passenger_rail",
        "passenger_rail_refresh",
        "passenger_tram",
        "mode_costs", "removed_props",
    ]
    .into_iter()
    .chain(crate::HOUSEHOLD_RESOURCES)
    .chain(crate::NEW_SERVICE_RESOURCES)
    {
        resources.remove(name);
    }
    resources.insert("prototype_registry".into(), common::saveload::Bincode::encode(&registry).unwrap());
    resources.insert("replay".to_owned(), bytes);
    let payload = crate::SimulationSer {
        header: crate::SaveHeader {
            version: release.to_owned(),
        },
        world: &sim.world,
        res: resources,
    };
    let bytes = common::saveload::CompressedBincode::encode(&(header, payload)).unwrap();
    let loaded = Simulation::load_compressed_snapshot(&bytes, crate::MAX_SNAPSHOT_BYTES).unwrap();
    assert_eq!(loaded.get_tick(), sim.get_tick());
    let replay = loaded.read::<Replay>();
    assert!(replay.obsolete_recording_discarded() && replay.migrated_city() && !replay.enabled);
}

#[cfg(test)]
#[test]
fn p7_replay_rejects_floor_identity_before_decoding_commands() {
    use crate::map::road_edit::{RoadEditStamp, RoadQuote, RoadUpgrade};
    use crate::map::{LanePatternBuilder, RoadID};
    use common::saveload::Bincode;

    crate::tests::init_test_simulation();
    let registry = prototypes::prototypes().fingerprint();
    let zero = Bincode::encode(&0u64).unwrap();
    let make = |version: &str| {
        let mut replay = Replay::default();
        replay.version = version.to_owned();
        replay.registry = Some(registry);
        replay.push(
            Tick(1),
            WorldCommand::MapUpgradeRoad {
                road: RoadID::default(),
                expected: Bincode::decode::<RoadEditStamp>(&zero).unwrap(),
                change: RoadUpgrade::Replace(LanePatternBuilder::new().build()),
                quote: Bincode::decode::<RoadQuote>(&zero).unwrap(),
            },
        );
        replay
    };
    let floor = crate::PRE_P7_VERSION;
    #[derive(Serialize)]
    struct InvalidPayload<'a> {
        version: &'a str,
        commands: &'static str,
    }
    let bytes = JSON::encode(&InvalidPayload {
        version: floor,
        commands: "not a command list",
    })
    .unwrap();
    assert!(matches!(
        ReplayJson::decode_sidecar(&bytes, None),
        Err(SaveLoadError::IncompatibleReplay { version }) if version == floor
    ));
    let current = Replay::default().version;
    assert_ne!(current, floor);
    let revision = SnapshotRevision::new(12);
    let preview = format!("{floor}+commands.2");
    let preview_bytes = ReplayJson::encode_sidecar(&make(&preview), revision).unwrap();
    assert!(matches!(
        ReplayJson::decode_sidecar(&preview_bytes, Some(revision)),
        Err(SaveLoadError::IncompatibleReplay { version }) if version == preview
    ));
    assert!(ReplayJson::decode_snapshot(&preview_bytes).is_err());
    let bytes = ReplayJson::encode_sidecar(&make(&current), revision).unwrap();
    let sidecar = ReplayJson::decode_sidecar(&bytes, Some(revision)).unwrap();
    assert!(matches!(
        sidecar.commands.get(0).map(|entry| &entry.1),
        Some(WorldCommand::MapUpgradeRoad { .. })
    ));
    let old_header: ReplayHeader = JSON::decode(&bytes).unwrap();
    assert_ne!(
        old_header.version, floor,
        "a floor reader must reject the header"
    );
}

#[cfg(test)]
fn recorded_house_for_roof_compatibility() -> (Simulation, crate::map::BuildingID) {
    use crate::map::{LandMode, LanePatternBuilder, LotLayout, MapProject};
    use crate::{MapPreset, NewGameOptions};
    use geom::{vec2, vec3};

    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_game_with_replay(&NewGameOptions {
        preset: MapPreset::Flat,
        terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
        lot_layout: LotLayout::Uniform,
        land_mode: LandMode::Unrestricted,
        ..NewGameOptions::default()
    })
    .unwrap();
    let center = vec2(402.0, 150.0);
    let pat = LanePatternBuilder::default().build();
    let y = center.y - 16.0 - pat.width() * 0.5;
    // These endpoints put a generated 30 m lot at the exact reviewed center.
    sim.apply_commands([&WorldCommand::MapMakeConnection {
        from: MapProject::ground(vec3(396.03464, y, 0.0)),
        to: MapProject::ground(vec3(596.03467, y, 0.0)),
        inter: None,
        pat,
    }]);
    let lot = sim
        .map()
        .lots()
        .values()
        .find(|lot| lot.shape.center() == center)
        .expect("30 m lot at the reviewed coordinates")
        .id;
    sim.apply_commands([&WorldCommand::MapBuildHouse(lot)]);
    let id = sim
        .map()
        .buildings()
        .values()
        .find(|building| building.obb.center() == center)
        .unwrap()
        .id;
    let replay = sim.read::<Replay>();
    assert!(replay
        .commands(0..replay.command_count())
        .any(|command| { matches!(command, WorldCommand::MapBuildHouse(id) if *id == lot) }));
    drop(replay);
    (sim, id)
}

#[cfg(test)]
#[test]
fn scalemem_parent_save_upgrade_keeps_the_entrance() {
    use common::saveload::Bincode;
    use geom::{vec2, vec3, Color};

    let (sim, id) = recorded_house_for_roof_compatibility();
    // The local exterior from bd7c684b at (402, 150), generated with seed 1058386164.
    let faces: Vec<Vec<[f32; 3]>> =
        JSON::decode(include_bytes!("fixtures/pre_roof_house.json")).unwrap();
    let (door, exterior, walkway, height) = {
        let mut map = sim.map_mut();
        let building = &mut map.buildings[id];
        let axis = building.obb.axis()[0].normalize();
        let origin = building.obb.center().z(building.height);
        let door = vec2(0.0, -11.883598).rotated_by(axis).z0() + origin + vec3(0.0, 0.0, 0.1);
        assert!(door.xy().distance(building.door_pos.xy()) > 1.0);
        building.door_pos = door;
        let roof_faces = faces.len() / 2;
        building.mesh.faces = faces
            .into_iter()
            .enumerate()
            .map(|(i, face)| {
                let vertices = face
                    .into_iter()
                    .map(|[x, y, z]| vec3(x, y, z).rotate_z(axis) + origin)
                    .collect();
                let color = if i < roof_faces {
                    crate::colors().roof_col
                } else {
                    crate::colors().house_col
                };
                (vertices, color.into())
            })
            .collect();
        let road = building.obb.segments()[0].project(door.xy()).z(door.z);
        let side = axis.z0() * 1.5;
        let walkway = (
            vec![road + side, road - side, door - side, door + side],
            Color::gray(0.4).into(),
        );
        let exterior = building.mesh.faces.clone();
        let height = building.height;
        building.mesh.faces.push(walkway.clone());
        (door, exterior, walkway, height)
    };
    let registry = crate::SnapshotSchema::PreTram.registry().unwrap();
    {
        let mut replay = sim.write::<Replay>();
        replay.version = PRE_ROOF_REPLAY_VERSION.to_owned();
        replay.registry = Some(registry);
    }
    let mut snapshot: crate::SimulationDeser = Bincode::decode(&Bincode::encode(&sim).unwrap()).unwrap();
    snapshot._header.version = crate::PRE_TRAM_VERSION.to_owned();
    snapshot.res.insert(
        "prototype_registry".into(),
        Bincode::encode(&registry).unwrap(),
    );
    for name in ["passenger_tram", "mode_costs", "removed_props"]
        .into_iter()
        .chain(crate::NEW_SERVICE_RESOURCES)
        .chain(crate::HOUSEHOLD_RESOURCES)
    {
        assert!(snapshot.res.remove(name).is_some());
    }
    let loaded = snapshot.into_sim().unwrap();
    let replay = loaded.read::<Replay>();
    assert!(replay.obsolete_recording_discarded() && replay.migrated_city() && !replay.enabled);
    assert_eq!(replay.command_count(), 0);
    drop(replay);
    let mut map = loaded.map_mut();
    for level in 2..=3 {
        map.scale_house_mesh(id, level - 1, level);
        let building = &map.buildings()[id];
        assert_eq!(building.door_pos, door);
        let (actual_walkway, actual_exterior) = building.mesh.faces.split_last().unwrap();
        assert_eq!(
            Bincode::encode(actual_walkway).unwrap(),
            Bincode::encode(&walkway).unwrap()
        );
        assert_eq!(
            actual_exterior.len(),
            exterior.len(),
            "the saved exterior was replaced"
        );
        for ((face, color), (original, original_color)) in actual_exterior.iter().zip(&exterior) {
            assert_eq!(
                Bincode::encode(color).unwrap(),
                Bincode::encode(original_color).unwrap()
            );
            assert_eq!(face.len(), original.len());
            for (p, q) in face.iter().zip(original) {
                assert_eq!(p.xy(), q.xy());
                let expected = height + (q.z - height) * 1.25_f32.powi(i32::from(level) - 1);
                assert!((p.z - expected).abs() < 1e-4);
            }
        }
    }
}

#[cfg(test)]
#[test]
fn scalemem_rejects_parent_house_replay() {
    let (sim, _) = recorded_house_for_roof_compatibility();
    let mut parent = sim.read::<Replay>().clone();
    parent.version = PRE_ROOF_REPLAY_VERSION.to_owned();
    let revision = SnapshotRevision::new(1);
    let bytes = ReplayJson::encode_sidecar(&parent, revision).unwrap();
    assert!(matches!(
        ReplayJson::decode_sidecar(&bytes, Some(revision)),
        Err(SaveLoadError::IncompatibleReplay { version }) if version == parent.version
    ));
    assert!(Simulation::try_from_replay(parent).is_err());
}

#[cfg(test)]
#[test]
fn replay_bincode_round_trip_keeps_none_options_positional() {
    // bincode is positional: a `skip_serializing_if` on an Option field would
    // desynchronise every field after a None (the deferred_topology hazard the
    // batch field already pays for), so both Option fields always encode.
    let mut replay = Replay::default();
    replay.push(Tick(INITIAL_TICK), WorldCommand::MapLoadParis);
    replay.enabled = true;
    assert!(replay.registry.is_none());
    assert!(replay.timeline.is_none());
    let bytes = common::saveload::Bincode::encode(&replay).unwrap();
    let decoded: Replay = common::saveload::Bincode::decode(&bytes).unwrap();
    assert_eq!(decoded.version, replay.version);
    assert_eq!(decoded.enabled, replay.enabled);
    assert_eq!(decoded.last_tick_recorded, replay.last_tick_recorded);
    assert!(decoded.registry.is_none());
    assert!(decoded.timeline.is_none());
}
