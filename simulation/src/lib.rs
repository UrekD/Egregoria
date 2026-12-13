#![allow(clippy::too_many_arguments)]
#![allow(clippy::type_complexity)]
#![warn(clippy::iter_over_hash_type)]

use crate::init::{GSYSTEMS, INIT_FUNCS, SAVELOAD_FUNCS};
use crate::map::{
    BuildingKind, LotLayout, Map, WaterBasin, WaterBodyId, WaterEdit, WaterEditError,
    WaterEditOutcome, WaterEditPreview, WaterStroke,
};
use crate::map_dynamic::{transit, Itinerary, ItineraryLeader, ParkingManagement};
use crate::souls::add_souls_to_empty_buildings;
use crate::utils::resources::{Ref, RefMut, Resources};
use crate::world_command::{CommandOutcomes, PrepareBudget, Rejection, WorldCommand};
use common::saveload::{
    self, AtomicWriteError, Bincode, CompressedBincode, DecodeLimits, Encoder, SlotEntry,
};
use common::FastMap;
use derive_more::{From, TryInto};
use economy::jobtiers::{self, JobTiers};
use economy::progression::ProgressionMode;
use economy::{BudgetCategory, EcoStats, Market};
use geom::{Polygon, Vec2, Vec3};
use prototypes::{prototype, ColorsPrototype, ColorsPrototypeID, GameTime, Tick};
use rayon::ThreadPoolBuildError;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::any::Any;
use std::collections::BTreeMap;
use std::fmt::{Display, Formatter};
use std::hash::Hash;
use std::io::{Read, Seek, Write};
use std::num::NonZeroUsize;
use std::path::Path;
use std::ptr::addr_of;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use std::{fs, io};
use utils::rand_provider::RandProvider;
use utils::replay::{replay_version, replay_version_error, ReplayJson};
use utils::scheduler::SeqSchedule;

#[macro_use]
extern crate common;

#[allow(unused_imports)]
#[macro_use]
extern crate inline_tweak;

#[macro_use]
extern crate egui_inspect;

#[macro_use]
extern crate log as extern_log;

mod construction_history;
pub mod diagnostics;
pub mod economy;
pub mod info_views;
pub mod init;
pub mod map;
pub mod map_dynamic;
pub mod multiplayer;
mod rerun;
#[path = "souls/services/mod.rs"]
pub(crate) mod services;
pub mod souls;
pub use services::demand as service_demand;
pub use services::{garbage, health};
#[cfg(test)]
mod tests;
pub mod transportation;
pub mod utils;
mod world;
pub mod world_command;

pub use common::saveload::{
    list_slots_with_revisions, save_dir, slot_paths, SlotCamera, SlotId, SlotMeta, SlotPaths,
    SnapshotKind, SnapshotRevision,
};
pub use economy::population::PopulationScale;
pub use map::{AuthoredTownError, AuthoredTownOptions};
pub use world::*;

pub use utils::par_command_buffer::ParCommandBuffer;
pub use utils::replay::*;

pub fn colors() -> &'static ColorsPrototype {
    prototype::<ColorsPrototypeID>(ColorsPrototypeID::new("colors"))
}

#[derive(
    Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, Hash, From, TryInto,
)]
pub enum SoulID {
    Human(HumanID),
    GoodsCompany(CompanyID),
    FreightStation(FreightStationID),
}

impl Display for SoulID {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            SoulID::Human(id) => write!(f, "{:?}", id),
            SoulID::GoodsCompany(id) => write!(f, "{:?}", id),
            SoulID::FreightStation(id) => write!(f, "{:?}", id),
        }
    }
}

impl From<SoulID> for AnyEntity {
    fn from(value: SoulID) -> Self {
        match value {
            SoulID::Human(id) => AnyEntity::HumanID(id),
            SoulID::GoodsCompany(id) => AnyEntity::CompanyID(id),
            SoulID::FreightStation(id) => AnyEntity::FreightStationID(id),
        }
    }
}

impl TryFrom<AnyEntity> for SoulID {
    type Error = ();

    fn try_from(value: AnyEntity) -> Result<Self, Self::Error> {
        match value {
            AnyEntity::HumanID(id) => Ok(SoulID::Human(id)),
            AnyEntity::CompanyID(id) => Ok(SoulID::GoodsCompany(id)),
            AnyEntity::FreightStationID(id) => Ok(SoulID::FreightStation(id)),
            _ => Err(()),
        }
    }
}

debug_inspect_impl!(SoulID);

pub struct Simulation {
    pub(crate) world: World,
    resources: Resources,
    construction_history: construction_history::ConstructionHistory,
}

const RNG_SEED: u64 = 123;
const INITIAL_TICK: u64 = 1;
const PRE_SCALE_VERSION: &str = "0.11.0";
const PRE_ORIGIN_VERSION: &str = "0.11.1-scale-p1";
const PRE_P7_VERSION: &str = "0.11.1";
#[cfg(test)]
const PRE_FIRE_VERSION: &str = "0.12.0";
const PRE_FLEET_VERSION: &str = "0.13.0";
/// The stock v0.14 releases, before passenger journeys and rail: v0.14.0 and its patch releases
/// share one snapshot layout and prototype registry, and their replays are obsolete.
const PRE_PASSENGER_VERSION: &str = "0.14.0";
/// The releases before the tram introduction: v0.15.0 (incl. its pre-roof dev builds) and the
/// v0.15.1 patch share a snapshot layout that predates the tram, new service and
/// household resources. Their recordings are discarded and the cities load with
/// households disabled.
const PRE_TRAM_VERSION: &str = "0.15.0";
const PRE_TRAM_IDENTITIES: &[&str] = &[
    "0.15.0+commands.9",
    "0.15.0+commands.8",
    "0.15.1+commands.9",
];
const STOCK_PRE_FIRE_REGISTRY: u64 = 0x3043_cb34_6553_1b7d;
const STOCK_PRE_SCALE_REGISTRY: u64 = 0x72b8_f131_c320_71d4;
/// The effective prototype registry of the released v0.14.0 build (tag v0.14.0, 65b92468).
const STOCK_PRE_PASSENGER_REGISTRY: u64 = 0x4eae_9d92_7f82_4d13;
const VERSION: &str = include_str!("../../VERSION");
/// Saved P10 resources: required by the current layout, absent from every older one.
const HOUSEHOLD_RESOURCES: [&str; 7] = [
    "demography",
    "job_tiers",
    "districts",
    "goals",
    "demand_p10",
    "citystats_p10",
    "income_snapshot",
];
const PRE_PROPERTY_PARKING_VERSION: &str = "0.12.0+pathpark.1";
const PROPERTY_PARKING_VERSION: &str = "0.12.0+pathpark.2";
const SURFACE_LOT_SNAPSHOT_VERSION: &str = "0.12.0+pathpark.3";
const PATHPARK_SNAPSHOT_VERSION: &str = "0.12.0+pathpark.4";

fn pre_passenger_release(version: &str) -> bool {
    matches!(version, PRE_PASSENGER_VERSION | "0.14.1" | "0.14.2")
}

fn pathpark_preview_snapshot(version: &str) -> bool {
    matches!(
        version,
        PRE_PROPERTY_PARKING_VERSION
            | PROPERTY_PARKING_VERSION
            | SURFACE_LOT_SNAPSHOT_VERSION
            | PATHPARK_SNAPSHOT_VERSION
    )
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SnapshotSchema {
    Current,
    /// Current layout before passenger journeys, rail and their saved search work.
    PrePassenger,
    P9Wave1,
    PathPark,
    P7P8,
    P6,
    PreOrigin,
    PreScale,
    /// v0.15.0/v0.15.1 snapshots use the passenger layout and legacy recordings.
    PreTram,
}

impl SnapshotSchema {
    fn for_version(version: &str) -> Option<Self> {
        if version == VERSION {
            return Some(Self::Current);
        }
        Some(match version {
            VERSION => Self::Current,
            PRE_TRAM_VERSION | "0.15.1" => Self::PreTram,
            version if pre_passenger_release(version) => Self::PrePassenger,
            PRE_P7_VERSION => Self::P6,
            PRE_ORIGIN_VERSION => Self::PreOrigin,
            PRE_SCALE_VERSION => Self::PreScale,
            version if pathpark_preview_snapshot(version) => Self::PathPark,
            version
                if ["0.12.", "0.13."].iter().any(|prefix| {
                    version.strip_prefix(prefix).is_some_and(|patch| {
                        !patch.is_empty() && patch.bytes().all(|byte| byte.is_ascii_digit())
                    })
                }) =>
            {
                Self::P7P8
            }
            _ => return None,
        })
    }

    fn for_registry(version: &str, fingerprint: Option<u64>) -> Result<Self, SaveLoadError> {
        let schema = Self::for_version(version).ok_or_else(|| SaveLoadError::Incompatible {
            version: version.to_owned(),
        })?;
        // The unreleased P9 Wave 1 build shared the v0.13.0 version string.
        let schema =
            if version == PRE_FLEET_VERSION && Self::P9Wave1.check_registry(fingerprint).is_ok() {
                Self::P9Wave1
            } else {
                schema
            };
        schema.check_registry(fingerprint)?;
        Ok(schema)
    }

    /// Snapshots written with the current map, parking and incident layout.
    fn has_current_layout(self) -> bool {
        matches!(self, Self::Current | Self::PreTram | Self::PrePassenger)
    }

    fn has_tram_overlay(self) -> bool {
        matches!(self, Self::Current)
    }

    /// The 0.14 map layout: the current layout minus the passenger and tram overlays.
    fn map_layout_014(self) -> bool {
        self.has_current_layout()
    }

    fn has_fire_resources(self) -> bool {
        self.has_current_layout()
    }

    fn has_incidents(self) -> bool {
        self.has_current_layout() || self == Self::P9Wave1
    }

    fn registry(self) -> Result<u64, SaveLoadError> {
        let installed = prototypes::try_prototypes().ok_or(SaveLoadError::PrototypeRegistry)?;
        let projection = installed.pre_fire_fingerprint();
        match self {
            Self::Current => Ok(installed.fingerprint()),
            Self::PreTram => Ok(installed.pre_tram_fingerprint()),
            Self::PrePassenger => Ok(installed.pre_passenger_fingerprint()),
            Self::P9Wave1 => Ok(installed.pre_parking_fingerprint()),
            Self::PathPark => Ok(installed.pathpark_fingerprint()),
            Self::PreScale
                if matches!(
                    projection,
                    STOCK_PRE_FIRE_REGISTRY | STOCK_PRE_SCALE_REGISTRY
                ) =>
            {
                Ok(STOCK_PRE_SCALE_REGISTRY)
            }
            Self::P7P8 | Self::P6 | Self::PreOrigin if projection == STOCK_PRE_FIRE_REGISTRY => {
                Ok(STOCK_PRE_FIRE_REGISTRY)
            }
            _ => Err(SaveLoadError::PrototypeRegistry),
        }
    }

    fn check_registry(self, fingerprint: Option<u64>) -> Result<(), SaveLoadError> {
        if fingerprint == Some(self.registry()?)
            || (self == Self::PathPark
                && prototypes::try_prototypes()
                    .is_some_and(|installed| fingerprint == Some(installed.pre_fire_fingerprint())))
        {
            Ok(())
        } else {
            Err(SaveLoadError::PrototypeRegistry)
        }
    }

    fn accepts_legacy_replay(self, version: &str, snapshot_version: &str) -> bool {
        match self {
            Self::Current => false,
            Self::PreTram => PRE_TRAM_IDENTITIES.contains(&version),
            Self::PrePassenger => matches!(
                version.split_once('+'),
                Some((release, "commands.7")) if pre_passenger_release(release)
            ),
            Self::P9Wave1 => version == "0.13.0+commands.3",
            Self::PathPark => {
                version
                    == match snapshot_version {
                        PRE_PROPERTY_PARKING_VERSION => "0.12.0+commands.3",
                        PROPERTY_PARKING_VERSION => "0.12.0+commands.4",
                        SURFACE_LOT_SNAPSHOT_VERSION => "0.12.0+commands.5",
                        _ => "0.12.0+commands.6",
                    }
            }
            Self::P7P8 => version.split_once('+') == Some((snapshot_version, "commands.2")),
            Self::P6 => matches!(version, "0.11.1" | "0.11.1+commands.2"),
            Self::PreOrigin => matches!(version, "0.11.1" | "0.11.1-scale-p1"),
            Self::PreScale => matches!(
                version,
                "0.11.0" | "0.11.0+commands.1" | "0.11.0+commands.2"
            ),
        }
    }
}

fn compatible_save_version(version: &str) -> bool {
    SnapshotSchema::for_version(version).is_some()
}

#[derive(Debug, Copy, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum MapPreset {
    #[default]
    Procedural,
    Flat,
    Waters,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct NewGameOptions {
    pub preset: MapPreset,
    pub seed: u64,
    pub terrain_chunks: u16,
    pub starting_money_bucks: u32,
    pub progression: ProgressionMode,
    pub lot_layout: LotLayout,
    pub land_mode: map::LandMode,
    pub persons_per_agent: u16,
}

impl NewGameOptions {
    pub const MIN_TERRAIN_CHUNKS: u16 = 16;
    pub const MAX_TERRAIN_CHUNKS: u16 = 80;
    pub const MIN_STARTING_MONEY_BUCKS: u32 = 10_000;
    pub const MAX_STARTING_MONEY_BUCKS: u32 = 10_000_000;

    pub fn is_valid(&self) -> bool {
        self.validate().is_ok()
    }

    fn validate(&self) -> Result<(), NewGameError> {
        PopulationScale::try_new(self.persons_per_agent)?;
        if !(Self::MIN_TERRAIN_CHUNKS..=Self::MAX_TERRAIN_CHUNKS).contains(&self.terrain_chunks) {
            return Err(NewGameError::TerrainChunks(self.terrain_chunks));
        }
        if !(Self::MIN_STARTING_MONEY_BUCKS..=Self::MAX_STARTING_MONEY_BUCKS)
            .contains(&self.starting_money_bucks)
        {
            return Err(NewGameError::StartingMoneyBucks(self.starting_money_bucks));
        }
        if self.land_mode == map::LandMode::Tiled {
            if self.preset != MapPreset::Flat {
                return Err(NewGameError::Land(map::LandSetupError::InvalidMode(
                    self.land_mode,
                )));
            }
            if self.terrain_chunks > map::MAX_NATIVE_TILED_SIDE {
                return Err(NewGameError::Land(map::LandSetupError::InvalidExtent(
                    map::TileExtent {
                        width: self.terrain_chunks,
                        height: self.terrain_chunks,
                    },
                )));
            }
            if self.progression == ProgressionMode::Guided && self.starting_money_bucks < 150_000 {
                return Err(NewGameError::Land(
                    map::LandSetupError::InvalidOpeningBudget(self.starting_money_bucks),
                ));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NewGameError {
    TerrainChunks(u16),
    StartingMoneyBucks(u32),
    Bootstrap(Rejection),
    Land(map::LandSetupError),
    PersonsPerAgent(u16),
}

impl Display for NewGameError {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::TerrainChunks(chunks) => write!(
                f,
                "Terrain size {chunks} is outside {}..={} chunks",
                NewGameOptions::MIN_TERRAIN_CHUNKS,
                NewGameOptions::MAX_TERRAIN_CHUNKS
            ),
            Self::StartingMoneyBucks(bucks) => write!(
                f,
                "Starting money {bucks} is outside {}..={} bucks",
                NewGameOptions::MIN_STARTING_MONEY_BUCKS,
                NewGameOptions::MAX_STARTING_MONEY_BUCKS
            ),
            Self::Land(reason) => write!(f, "Could not initialize tiled land ({reason:?})"),
            Self::Bootstrap(reason) => write!(f, "Could not initialize the map ({reason:?})"),
            Self::PersonsPerAgent(n) => {
                write!(
                    f,
                    "Invalid population ratio 1:{n}. Choose 1, 2, 4, 8 or 16."
                )
            }
        }
    }
}

impl std::error::Error for NewGameError {}

impl Default for NewGameOptions {
    fn default() -> Self {
        let legacy = SimulationOptions::LEGACY;
        Self {
            preset: legacy.preset,
            seed: legacy.seed,
            terrain_chunks: legacy.terrain_size,
            starting_money_bucks: legacy.starting_money_bucks,
            progression: legacy.progression,
            lot_layout: LotLayout::Varied,
            land_mode: map::LandMode::Unrestricted,
            persons_per_agent: legacy.persons_per_agent,
        }
    }
}

#[derive(Debug, Copy, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct SimulationOptions {
    pub terrain_size: u16,
    pub save_replay: bool,
    pub preset: MapPreset,
    pub seed: u64,
    pub starting_money_bucks: u32,
    pub progression: ProgressionMode,
    pub land_mode: map::LandMode,
    pub land_recipe: map::LandRecipe,
    pub persons_per_agent: u16,
}

impl SimulationOptions {
    const AUTHORED_TERRAIN_CHUNKS: std::ops::RangeInclusive<u16> =
        1..=NewGameOptions::MAX_TERRAIN_CHUNKS;

    pub const LEGACY: Self = Self {
        terrain_size: 50,
        save_replay: true,
        preset: MapPreset::Procedural,
        seed: 0,
        starting_money_bucks: 150_000,
        progression: ProgressionMode::FreeBuild,
        land_mode: map::LandMode::Unrestricted,
        land_recipe: map::LandRecipe::Unrestricted,
        persons_per_agent: PopulationScale::REALISTIC.persons_per_agent(),
    };

    fn new_game_options(self) -> NewGameOptions {
        NewGameOptions {
            preset: self.preset,
            seed: self.seed,
            terrain_chunks: self.terrain_size,
            starting_money_bucks: self.starting_money_bucks,
            progression: self.progression,
            lot_layout: self.recipe_lot_layout().unwrap_or_default(),
            land_mode: self.land_mode,
            persons_per_agent: self.persons_per_agent,
        }
    }

    fn recipe_lot_layout(self) -> Option<LotLayout> {
        match self.land_recipe {
            map::LandRecipe::Unrestricted => None,
            map::LandRecipe::NativeFlatV1 { lot_layout }
            | map::LandRecipe::AuthoredV1 { lot_layout, .. } => Some(lot_layout),
        }
    }

    fn valid_for_bootstrap(self) -> bool {
        if self.population_scale().is_err() {
            return false;
        }
        // Legacy scenarios and tests can start with a small or empty map.
        match (self.land_mode, self.land_recipe) {
            (map::LandMode::Tiled, map::LandRecipe::NativeFlatV1 { .. }) => {
                return self.new_game_options().is_valid();
            }
            (map::LandMode::Unrestricted, map::LandRecipe::Unrestricted) => {}
            _ => return false,
        }
        self.new_game_options().is_valid()
            || (self.terrain_size < NewGameOptions::MIN_TERRAIN_CHUNKS
                && self.preset == Self::LEGACY.preset
                && self.seed == Self::LEGACY.seed
                && self.starting_money_bucks == Self::LEGACY.starting_money_bucks)
    }

    fn population_scale(self) -> Result<PopulationScale, NewGameError> {
        PopulationScale::try_new(self.persons_per_agent)
    }

    fn valid_for_authored_bootstrap(self) -> bool {
        let minimum_money = if self.progression == ProgressionMode::Guided {
            150_000
        } else {
            NewGameOptions::MIN_STARTING_MONEY_BUCKS
        };
        !self.save_replay
            && self.preset == MapPreset::Flat
            && self.population_scale().is_ok()
            && Self::AUTHORED_TERRAIN_CHUNKS.contains(&self.terrain_size)
            && (minimum_money..=NewGameOptions::MAX_STARTING_MONEY_BUCKS)
                .contains(&self.starting_money_bucks)
    }
}

impl Default for SimulationOptions {
    fn default() -> Self {
        Self::LEGACY
    }
}

#[derive(Debug, Copy, Clone, PartialEq, Eq, Serialize, Deserialize)]
enum MapConstructor {
    NewGame,
    Imported,
    AuthoredFlat,
    AuthoredTown,
    AuthoredTiled,
}

impl MapConstructor {
    fn is_authored(self) -> bool {
        matches!(
            self,
            Self::AuthoredFlat | Self::AuthoredTown | Self::AuthoredTiled
        )
    }
}

/// Immutable creation metadata paired with the terrain preset, size and seed in
/// SimulationOptions. An older unrestricted save can lack its original lot layout.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) struct MapOrigin {
    constructor: MapConstructor,
    initial_lot_layout: Option<LotLayout>,
}

impl MapOrigin {
    fn new(constructor: MapConstructor, lot_layout: LotLayout) -> Self {
        Self {
            constructor,
            initial_lot_layout: Some(lot_layout),
        }
    }

    fn matches_options(self, options: SimulationOptions) -> bool {
        use map::{LandMode, LandRecipe};
        let unrestricted = (options.land_mode, options.land_recipe)
            == (LandMode::Unrestricted, LandRecipe::Unrestricted);
        let authored_free_build = || {
            unrestricted
                && options.progression == ProgressionMode::FreeBuild
                && options.valid_for_authored_bootstrap()
        };
        match self.constructor {
            MapConstructor::NewGame => {
                options.valid_for_bootstrap()
                    && (unrestricted || self.initial_lot_layout == options.recipe_lot_layout())
            }
            MapConstructor::Imported => {
                unrestricted
                    && !options.save_replay
                    && options.preset != MapPreset::Waters
                    && options.new_game_options().is_valid()
            }
            MapConstructor::AuthoredFlat => {
                authored_free_build()
                    && options.starting_money_bucks
                        == SimulationOptions::LEGACY.starting_money_bucks
                    && self.initial_lot_layout == Some(LotLayout::default())
            }
            MapConstructor::AuthoredTown => {
                authored_free_build()
                    && options.terrain_size >= AuthoredTownOptions::MIN_TERRAIN_CHUNKS
                    && self.initial_lot_layout == Some(LotLayout::Uniform)
            }
            MapConstructor::AuthoredTiled => {
                matches!(
                    (options.land_mode, options.land_recipe),
                    (LandMode::Tiled, LandRecipe::AuthoredV1 { lot_layout, .. })
                        if self.initial_lot_layout == Some(lot_layout)
                ) && options.valid_for_authored_bootstrap()
            }
        }
    }

    fn validate_options(self, options: SimulationOptions) -> Result<PopulationScale, String> {
        let scale = options
            .population_scale()
            .map_err(|error| error.to_string())?;
        if self.constructor.is_authored() && scale != PopulationScale::REALISTIC {
            return Err("Authored map constructors must use Realistic population".into());
        }
        if !self.matches_options(options) {
            return Err("Invalid options for the snapshot map constructor".into());
        }
        Ok(scale)
    }

    fn from_legacy(options: SimulationOptions, map: &Map) -> Result<Self, String> {
        // The importer already persisted a dedicated marker for its lane geometry.
        if map.has_imported_lane_reserves() {
            return Ok(Self {
                constructor: MapConstructor::Imported,
                initial_lot_layout: None,
            });
        }

        // Compare constructor contracts against the saved creation options. In
        // particular, neither a later layout change nor the ratio under validation
        // can resolve an overlap between constructors.
        let mut candidates = [
            Self {
                constructor: MapConstructor::NewGame,
                initial_lot_layout: options.recipe_lot_layout(),
            },
            Self::new(MapConstructor::AuthoredFlat, LotLayout::default()),
            Self::new(MapConstructor::AuthoredTown, LotLayout::Uniform),
            Self {
                constructor: MapConstructor::AuthoredTiled,
                initial_lot_layout: options.recipe_lot_layout(),
            },
        ]
        .into_iter()
        .filter(|origin| origin.matches_options(options));
        let origin = candidates
            .next()
            .ok_or("Invalid legacy snapshot map origin")?;
        if candidates.next().is_some() {
            return Err("Ambiguous legacy snapshot map origin".into());
        }
        Ok(origin)
    }
}

impl Simulation {
    /// The immutable population ratio selected when this city was created.
    pub fn population_scale(&self) -> PopulationScale {
        self.read::<SimulationOptions>()
            .population_scale()
            .expect("validated simulation options")
    }

    pub fn schedule() -> SeqSchedule {
        let mut schedule = SeqSchedule::default();
        unsafe {
            for system in &*addr_of!(GSYSTEMS) {
                system.add_to(&mut schedule);
            }
        }
        schedule
    }

    pub fn schedule_with_workers(
        workers: NonZeroUsize,
    ) -> Result<SeqSchedule, ThreadPoolBuildError> {
        let mut schedule = Self::schedule();
        schedule.set_workers(workers)?;
        Ok(schedule)
    }

    pub fn new(gen_terrain: bool) -> Simulation {
        if gen_terrain {
            return Self::new_game(&NewGameOptions::default()).expect("valid default new game");
        }
        Self::new_with_options(SimulationOptions {
            terrain_size: 0,
            ..SimulationOptions::LEGACY
        })
    }

    pub fn new_game(options: &NewGameOptions) -> Result<Self, NewGameError> {
        Self::new_game_with_recording(options, false)
    }

    pub fn new_game_with_replay(options: &NewGameOptions) -> Result<Self, NewGameError> {
        Self::new_game_with_recording(options, true)
    }

    fn new_game_with_recording(
        options: &NewGameOptions,
        save_replay: bool,
    ) -> Result<Self, NewGameError> {
        options.validate()?;
        Self::new_with_lot_layout(
            SimulationOptions {
                terrain_size: options.terrain_chunks,
                save_replay,
                preset: options.preset,
                seed: options.seed,
                starting_money_bucks: options.starting_money_bucks,
                progression: options.progression,
                land_mode: options.land_mode,
                land_recipe: match options.land_mode {
                    map::LandMode::Unrestricted => map::LandRecipe::Unrestricted,
                    map::LandMode::Tiled => map::LandRecipe::NativeFlatV1 {
                        lot_layout: options.lot_layout,
                    },
                },
                persons_per_agent: options.persons_per_agent,
            },
            options.lot_layout,
        )
        .map_err(|reason| match reason {
            Rejection::LandSetup(error) => NewGameError::Land(error),
            reason => NewGameError::Bootstrap(reason),
        })
    }

    /// Creates a blank, replay-disabled Flat world for an authored layout.
    pub fn new_authored_flat(terrain_chunks: u16, seed: u64) -> Result<Self, NewGameError> {
        if !SimulationOptions::AUTHORED_TERRAIN_CHUNKS.contains(&terrain_chunks) {
            return Err(NewGameError::TerrainChunks(terrain_chunks));
        }
        let mut sim = Self::with_initial_resources();
        WorldCommand::bootstrap(
            &mut sim,
            SimulationOptions {
                terrain_size: terrain_chunks,
                save_replay: false,
                preset: MapPreset::Flat,
                seed,
                ..SimulationOptions::LEGACY
            },
            MapOrigin::new(MapConstructor::AuthoredFlat, LotLayout::default()),
        )
        .map_err(NewGameError::Bootstrap)?;
        Ok(sim)
    }
    /// Creates a simulation and loader for a replay from the current version.
    ///
    /// # Panics
    ///
    /// Panics if the replay version or its bootstrap data is invalid.
    pub fn from_replay(replay: Replay) -> (Simulation, SimulationReplayLoader) {
        Self::try_from_replay(replay).unwrap_or_else(|error| panic!("{error}"))
    }

    pub fn try_from_replay(replay: Replay) -> io::Result<(Simulation, SimulationReplayLoader)> {
        if replay.version != replay_version() {
            return Err(replay_version_error(&replay.version));
        }
        replay.check_registry()?;
        let options = replay.bootstrap_options()?;
        let bootstrap_end = replay.bootstrap_end()?;
        let mut sim = Self::with_initial_resources();

        let lot_layout = match replay.commands(1..bootstrap_end).next() {
            Some(WorldCommand::SetLotLayout(layout)) => *layout,
            _ => options.recipe_lot_layout().unwrap_or_default(),
        };
        let origin = MapOrigin::new(MapConstructor::NewGame, lot_layout);
        WorldCommand::bootstrap(&mut sim, options, origin).map_err(|reason| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("Replay Init: {reason:?}"),
            )
        })?;
        sim.apply_command_batch(
            replay.commands(1..bootstrap_end),
            false,
            BudgetCategory::StarterInfrastructure,
            false,
            None,
        );
        if options.preset == MapPreset::Waters {
            sim.check_waters_starters().map_err(|reason| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("Replay starters: {reason:?}"),
                )
            })?;
        }
        if replay.has_timeline() {
            sim.record_constructor_end();
        }
        sim.write::<Replay>().registry = replay.registry;
        sim.world.reconcile_derived("replay bootstrap");
        let loader = SimulationReplayLoader::new(replay, Tick(sim.get_tick()), bootstrap_end);
        Ok((sim, loader))
    }

    pub fn new_with_options(opts: SimulationOptions) -> Simulation {
        Self::new_with_lot_layout(opts, LotLayout::Varied)
            .expect("invalid simulation bootstrap options")
    }

    fn with_initial_resources() -> Self {
        Self::with_world(World::default())
    }

    fn with_world(world: World) -> Self {
        let mut sim = Simulation {
            world,
            resources: Default::default(),
            construction_history: Default::default(),
        };

        unsafe {
            for s in &*addr_of!(INIT_FUNCS) {
                (s.f)(&mut sim);
            }
        }
        services::init(&mut sim);
        sim.read::<service_demand::ServiceDemand>()
            .observe_map(&sim);
        sim.insert(Market::default());
        sim.insert(EcoStats::default());
        sim.activate_households();
        sim
    }

    /// New games run the P10 life course and the education-tiered job matcher
    /// from tick zero. Loaded snapshots restore both from their saved resources.
    pub(crate) fn activate_households(&mut self) {
        self.write::<souls::demography::Demography>().start_at(0);
        self.write::<JobTiers>().activate();
    }

    /// Fixtures that exercise the legacy matcher and unregistered humans start
    /// from the state of a city loaded from a pre-P10 snapshot.
    #[cfg(test)]
    pub(crate) fn deactivate_households(&mut self) {
        *self.write::<souls::demography::Demography>() = Default::default();
        *self.write::<JobTiers>() = Default::default();
    }

    fn new_with_lot_layout(
        opts: SimulationOptions,
        lot_layout: LotLayout,
    ) -> Result<Self, Rejection> {
        let mut sim = Self::with_initial_resources();
        let origin = MapOrigin::new(
            MapConstructor::NewGame,
            opts.recipe_lot_layout().unwrap_or(lot_layout),
        );
        WorldCommand::bootstrap(&mut sim, opts, origin)?;
        if opts.land_mode == map::LandMode::Tiled {
            sim.record_constructor_end();
            sim.world.reconcile_derived("new tiled world");
            return Ok(sim);
        }
        let mut start_commands: Vec<(u32, WorldCommand)> =
            common::saveload::JSON::decode(START_COMMANDS.as_bytes()).unwrap();
        {
            let map = sim.map();
            for (_, command) in &mut start_commands {
                if let WorldCommand::MapMakeMultipleConnections(projects, _) = command {
                    for project in projects.iter_mut().filter(|project| project.is_ground()) {
                        if let Some(height) = map.environment().height(project.pos.xy()) {
                            project.pos.z = height;
                        }
                    }
                }
            }
        }
        // The layout is recorded with the starting commands, so replays bootstrap with it.
        // The default needs no command, which keeps existing replays unchanged.
        let layout =
            (lot_layout != LotLayout::default()).then_some(WorldCommand::SetLotLayout(lot_layout));
        sim.apply_command_batch(
            layout
                .iter()
                .chain(start_commands.iter().map(|(_, cmd)| cmd)),
            false,
            BudgetCategory::StarterInfrastructure,
            false,
            None,
        );
        if opts.preset == MapPreset::Waters {
            sim.check_waters_starters()?;
        }
        sim.record_constructor_end();
        sim.world.reconcile_derived("new world");

        Ok(sim)
    }

    fn check_waters_starters(&self) -> Result<(), Rejection> {
        if let Some((_, reason)) = self.read::<CommandOutcomes>().last.first() {
            return Err(*reason);
        }
        let map = self.map();
        let external = map
            .external_train_stations
            .first()
            .and_then(|&id| map.get(id))
            .ok_or(Rejection::MutationFailed)?;
        let freight = map
            .buildings()
            .values()
            .find(|building| matches!(building.kind, BuildingKind::RailFreightStation(_)))
            .ok_or(Rejection::MutationFailed)?;
        let platform = crate::souls::freight_station::train_stop(&geom::Transform::new_dir(
            freight.obb.center().z(freight.height),
            freight.obb.axis()[1].z(0.0).normalize(),
        ));
        let market = external.obb.center().z(external.height);
        let tick = Tick(self.get_tick());
        if Itinerary::route(tick, platform, market, &map, crate::map::PathKind::Rail).is_none() {
            return Err(Rejection::MutationFailed);
        }
        Ok(())
    }

    fn record_constructor_end(&self) {
        self.write::<Replay>()
            .record_constructor_end(Tick(self.get_tick()));
    }

    /// Splits the world from its resources. Raw human storage edits through
    /// the returned world invalidate its work sets automatically.
    pub(crate) fn world_res(&mut self) -> (&mut World, &mut Resources) {
        (&mut self.world, &mut self.resources)
    }

    pub fn set_info_observation(&self, enabled: bool) {
        let mut observation = self.resources.write::<info_views::Observation>();
        if observation.enabled == enabled {
            return;
        }
        observation.reset(transit::elapsed_ticks(&self.resources).0, enabled, false);
        self.world.humans.poses.lock().unwrap().enabled = enabled;
        self.world.vehicles.poses.lock().unwrap().enabled = enabled;
        drop(observation);
        self.initialize_fire_history();
    }

    pub fn info_observation_enabled(&self) -> bool {
        self.read::<info_views::Observation>().enabled
    }

    pub fn info_observation_started_at(&self) -> Option<u64> {
        let observation = self.read::<info_views::Observation>();
        observation.enabled.then_some(observation.started_at)
    }

    pub fn info_boundary(&self) -> info_views::BoundaryStamp {
        let observation = self.read::<info_views::Observation>();
        info_views::BoundaryStamp {
            source_epoch: observation.source_epoch,
            elapsed_tick: transit::elapsed_ticks(&self.resources).0,
            edit_seq: observation.edit_seq,
        }
    }

    pub fn info_world_token(&self) -> info_views::WorldToken {
        info_views::WorldToken {
            map_identity: self.map().identity(),
            world_epoch: self.read::<info_views::Observation>().world_epoch,
        }
    }

    pub fn info_view_stamp(&self) -> info_views::ViewStamp {
        let observation = self.read::<info_views::Observation>();
        let map = self.map();
        info_views::ViewStamp {
            map_identity: map.identity(),
            world_epoch: observation.world_epoch,
            source_epoch: observation.source_epoch,
            topology_revision: map.directed_route_revision(),
            elapsed_tick: transit::elapsed_ticks(&self.resources).0,
            publication_seq: observation.publication_seq,
            edit_seq: observation.edit_seq,
        }
    }

    /// Advance runtime observation bootstrap without stepping gameplay.
    pub fn maintain_info_views(
        &self,
        budget: &mut info_views::WorkMeter,
    ) -> info_views::BoundaryStamp {
        let stamp = self.info_view_stamp();
        if self.info_observation_enabled() {
            let freight = self
                .write::<economy::cargo::CargoBook>()
                .maintain_manifests(
                    &self.world,
                    &self.read::<map_dynamic::BuildingInfos>(),
                    stamp.world_epoch,
                    budget,
                );
            let traffic = self
                .write::<info_views::traffic::TrafficObservation>()
                .maintain(&self.world, &self.map(), stamp, budget);
            if freight || traffic {
                self.write::<info_views::Observation>().publication_seq += 1;
            }
        }
        stamp.boundary()
    }

    fn reset_info_epoch(&self) {
        let mut observation = self.resources.write::<info_views::Observation>();
        let enabled = observation.enabled;
        observation.reset(transit::elapsed_ticks(&self.resources).0, enabled, true);
    }

    fn publish_info_boundary(&self, paused_edit: bool) {
        if !paused_edit && !self.info_observation_enabled() {
            return;
        }
        let mut observation = self.resources.write::<info_views::Observation>();
        if paused_edit {
            observation.edit_seq += 1;
        }
        observation.publication_seq += 1;
        let enabled = observation.enabled;
        drop(observation);
        if enabled {
            self.maintain_info_views(&mut info_views::WorkMeter::new(info_views::Work::uniform(
                256,
            )));
            self.maintain_regional_views(
                self.info_view_stamp(),
                &mut info_views::WorkMeter::new(info_views::Work::uniform(256)),
            );
        }
    }

    /// Raw resource access for unrestricted authoring and fixtures.
    pub fn unrestricted_world_res(&mut self) -> Option<(&mut World, &mut Resources)> {
        if self.map().land_ownership().is_tiled() {
            return None;
        }
        self.reset_info_epoch();
        Some(self.world_res())
    }

    pub fn world(&self) -> &World {
        &self.world
    }
    pub fn world_mut_unchecked(&mut self) -> &mut World {
        self.reset_info_epoch();
        self.world.invalidate_derived("unchecked world access");
        &mut self.world
    }

    pub fn is_equal(&self, other: &Self) -> bool {
        if self.resources.iter().count() != other.resources.iter().count() {
            return false;
        }

        unsafe {
            for l in &*addr_of!(SAVELOAD_FUNCS) {
                let a = l.encode(self);
                let b = l.encode(other);

                if a != b {
                    std::fs::write(format!("{}_a.json", l.name), &*String::from_utf8_lossy(&a))
                        .unwrap();
                    std::fs::write(format!("{}_b.json", l.name), &*String::from_utf8_lossy(&b))
                        .unwrap();
                    return false;
                }
            }
        }

        true
    }

    pub fn tick<'a>(
        &mut self,
        game_schedule: &mut SeqSchedule,
        commands: impl IntoIterator<Item = &'a WorldCommand>,
    ) -> Duration {
        self.tick_with_command_guard(game_schedule, commands, None)
    }

    pub fn tick_with_command_guard<'a>(
        &mut self,
        game_schedule: &mut SeqSchedule,
        commands: impl IntoIterator<Item = &'a WorldCommand>,
        guard: Option<&world_command::CommandGuard<'_>>,
    ) -> Duration {
        profiling::scope!("simulation::tick");
        let t = Instant::now();
        // It is very important that the first thing being done is applying commands
        // so that instant commands work on single player but the game is still deterministic
        {
            profiling::scope!("applying commands");
            self.apply_command_batch(commands, true, BudgetCategory::Construction, false, guard);
        }

        {
            let mut time = self.write::<GameTime>();
            *time = GameTime::new(Tick(time.tick.0.saturating_add(1)));
        }

        service_demand::ServiceDemand::advance_clock(self);
        game_schedule.execute(self);

        self.write::<Replay>().record_step(Tick(self.get_tick()));
        self.publish_info_boundary(false);

        t.elapsed()
    }

    /// Applies a command batch without advancing the simulation clock.
    pub fn apply_commands<'a>(&mut self, commands: impl IntoIterator<Item = &'a WorldCommand>) {
        self.apply_commands_with_guard(commands, None);
    }

    pub fn apply_commands_with_guard<'a>(
        &mut self,
        commands: impl IntoIterator<Item = &'a WorldCommand>,
        guard: Option<&world_command::CommandGuard<'_>>,
    ) {
        self.apply_command_batch(commands, false, BudgetCategory::Construction, false, guard);
    }

    /// Builds a batch in a fresh authored layout, including the legacy
    /// two-sided pedestrian links used to lay out its junctions.
    /// Batch and link outcomes are recorded in `CommandOutcomes`.
    pub fn apply_authored_connection_batch(
        &mut self,
        command: &WorldCommand,
    ) -> Result<(), Rejection> {
        let WorldCommand::MapMakeMultipleConnections(projects, _) = command else {
            return Err(Rejection::InvalidConnection);
        };
        if self.get_tick() != INITIAL_TICK
            || !self.read::<MapOrigin>().constructor.is_authored()
            || self.read::<Replay>().enabled
            || self.map().land_ownership().is_tiled()
            || projects.iter().any(|project| {
                !matches!(
                    project.kind,
                    map::ProjectKind::Ground | map::ProjectKind::Intersection(_)
                )
            })
        {
            return Err(Rejection::InvalidConnection);
        }
        self.apply_command_batch([command], false, BudgetCategory::Construction, true, None);
        Ok(())
    }

    pub fn edit_water(&mut self, edit: WaterEdit) -> Result<WaterEditOutcome, WaterEditError> {
        self.apply_commands([&WorldCommand::EditWater(edit)]);
        self.read::<CommandOutcomes>()
            .water_edit(0)
            .expect("EditWater always records an indexed outcome")
            .clone()
    }

    pub fn preview_water_edit(&self, edit: &WaterEdit) -> Result<WaterEditPreview, WaterEditError> {
        let map = self.map();
        let zones = self.read::<crate::map::ZoneGrid>();
        let traffic = self.read::<crate::transportation::DrivewayTraffic>();
        if traffic.is_empty() {
            return map.preview_water_edit(edit, &zones);
        }
        let prepared = map.environment().prepare_water_edit(edit)?;
        let mut remaining = crate::map::MAX_WATER_BATCH_WORK;
        traffic.guard_water(&prepared, &mut remaining)?;
        map.preview_prepared_water(&prepared, &zones)
    }

    pub fn carve_river(
        &mut self,
        points: &[Vec2],
        width_m: f32,
        depth_m: f32,
    ) -> Result<WaterBodyId, WaterEditError> {
        self.edit_water(WaterEdit::CarveRiver {
            polyline: WaterStroke::new(points)?,
            width_m,
            depth_m,
            level_dm: None,
        })
        .map(|outcome| outcome.body.expect("creating a river returns its ID"))
    }

    pub fn fill_lake(
        &mut self,
        basin: &Polygon,
        level_dm: i16,
        depth_m: f32,
    ) -> Result<WaterBodyId, WaterEditError> {
        self.edit_water(WaterEdit::FillLake {
            basin: WaterBasin::new(basin.as_slice())?,
            level_dm,
            depth_m,
        })
        .map(|outcome| outcome.body.expect("creating a lake returns its ID"))
    }

    fn apply_command_batch<'a>(
        &mut self,
        commands: impl IntoIterator<Item = &'a WorldCommand>,
        steps_systems: bool,
        construction: BudgetCategory,
        authored_connections: bool,
        guard: Option<&world_command::CommandGuard<'_>>,
    ) {
        let limit = self.command_batch_limit();
        let tiled = limit == world_command::MAX_TILED_COMMANDS;
        let mut commands = commands.into_iter();
        let Some(first) = commands.next() else {
            utils::scheduler::drain_commands(self);
            return;
        };
        let mut batch = Vec::new();
        let remaining = &mut commands;
        let all_commands = if let Some(second) = remaining.next() {
            batch.extend([first, second]);
            batch.extend(remaining.take(limit - 1));
            batch.as_slice()
        } else {
            std::slice::from_ref(&first)
        };
        // The trailing replay marker is metadata, including in a full player batch.
        let mut excess = None;
        let (commands, checkpoint) = match all_commands.split_last() {
            Some((&&WorldCommand::ConstructionCheckpoint { reset }, commands)) => {
                if all_commands.len() > limit {
                    excess = remaining.next();
                }
                if excess.is_none() {
                    (commands, Some(reset))
                } else {
                    (all_commands, None)
                }
            }
            _ => (all_commands, None),
        };
        if commands.len() > limit {
            self.reject_command_batch(commands, excess.into_iter().chain(remaining), tiled);
            return;
        }
        if Self::command_count_exceeds_preparation_limit(commands) {
            self.reject_command_batch(commands, std::iter::empty(), tiled);
            return;
        }
        let wire_errors: Vec<_> = commands
            .iter()
            .map(|command| command.wire_error())
            .collect();
        let wire_commands;
        let admitted = if wire_errors.iter().all(Option::is_none) {
            commands
        } else {
            wire_commands = commands
                .iter()
                .copied()
                .zip(&wire_errors)
                .filter_map(|(command, error)| error.is_none().then_some(command))
                .collect::<Vec<_>>();
            &wire_commands
        };
        if !Self::command_descriptors_fit(admitted.iter().copied()) {
            self.reject_command_batch(commands, std::iter::empty(), tiled);
            return;
        }
        let unguarded = commands
            .iter()
            .zip(&wire_errors)
            .enumerate()
            .filter(|(index, (_, error))| {
                guard.is_none_or(|guard| guard.index != *index) && error.is_none()
            })
            .map(|(_, (command, _))| *command);
        let mut has_construction = unguarded.clone().any(WorldCommand::is_tracked_construction);
        // A history step before a conditional repair needs its own admission decision.
        if let Some(guard) = guard.filter(|guard| {
            let Some(repair) = commands
                .get(guard.index)
                .filter(|_| wire_errors[guard.index].is_none())
            else {
                return false;
            };
            !has_construction
                && repair.is_tracked_construction()
                && commands[..guard.index]
                    .iter()
                    .any(|command| command.is_construction_step())
                && !self.read::<CommandOutcomes>().in_batch()
        }) {
            self.apply_before_guard(commands, checkpoint, steps_systems, construction, guard);
            return;
        }
        let mut water = PrepareBudget::new(admitted, self.map().environment());
        // All unconditional edits contribute batch metadata. A guarded repair
        // contributes only after its check at the command's original position.
        water.shared_topology = unguarded.clone().any(WorldCommand::shares_topology_work);
        water.authored_connections = authored_connections;
        let topology_generation = self.map().walking_topology_generation;
        let driving_generation = self.map().driving_policy_generation;
        let recording_start = self.read::<Replay>().command_count();
        let parent = self.write::<CommandOutcomes>().begin_batch();
        let record = parent.is_none() && {
            let replay = self.read::<Replay>();
            replay.enabled && !replay.migrated_city()
        };
        let mut apron_revision = topology_generation;
        let history_marker = checkpoint.filter(|_| parent.is_none());
        let mut reset_history = history_marker == Some(true);
        if reset_history && guard.is_none() {
            self.construction_history.reset();
            reset_history = false;
        }
        let mut history_entry = construction_history::Entry::default();
        let mut entry_rejection = None;
        let mut world_replaced = false;
        let mut changed_chunks = std::collections::BTreeSet::new();
        let mut attempted = false;
        let mut deferred_topology = None;
        let mut prefix_uses_topology = false;
        let mut driving_revision = self.map().driving_policy_generation;
        for (index, (command, wire_error)) in commands.iter().zip(wire_errors).enumerate() {
            if guard.is_some_and(|guard| guard.index == index && !(guard.check)(self, command)) {
                self.write::<CommandOutcomes>().expire_guard(index);
                continue;
            }
            attempted = true;
            if reset_history {
                self.construction_history.reset();
                reset_history = false;
            }
            let start = self.read::<CommandOutcomes>().command_start();
            let mut history_frame = None;
            let mut observe_chunks = false;
            if let Some(error) = wire_error {
                command.reject_wire(self, error);
            } else {
                has_construction |= command.is_tracked_construction();
                let shares_topology = command.shares_topology_work();
                // Preserve admitted positions, including preparation rejections and no-ops.
                if record {
                    let tick = self.read::<GameTime>().tick;
                    let mut replay = self.write::<Replay>();
                    if prefix_uses_topology
                        && shares_topology
                        && !water.shared_topology
                        && guard.is_some_and(|guard| guard.index == index)
                    {
                        // The recording omits wire rejections and expired guards.
                        deferred_topology = Some(replay.command_count() - recording_start);
                    }
                    prefix_uses_topology |= command.uses_optional_shared_topology();
                    replay.push(tick, (*command).clone());
                }
                water.shared_topology |= shares_topology;
                match command.admitted(tiled, &water) {
                    Ok(()) => {
                        if command.is_construction_step() && (has_construction || parent.is_some())
                        {
                            command.reject(self, Rejection::ConstructionStepRequiresSeparateBatch);
                        } else {
                            if history_marker.is_some()
                                && entry_rejection.is_none()
                                && command.is_tracked_construction()
                            {
                                history_frame =
                                    Some(construction_history::Frame::capture(self, command));
                            }
                            observe_chunks = parent.is_none()
                                && self.construction_history.session_started
                                && command.changes_construction_environment();
                            if observe_chunks {
                                self.map_mut().begin_construction_observation();
                            }
                            let rejection = command.apply_in_batch(self, construction, &mut water);
                            world_replaced |=
                                rejection.is_none() && command.replaces_construction_world();
                        }
                    }
                    Err(reason) => command.reject_unadmitted(self, reason),
                }
            }
            let (generation, driving) = {
                let map = self.map();
                (
                    map.walking_topology_generation,
                    map.driving_policy_generation,
                )
            };
            let topology_changed = generation != apron_revision;
            if topology_changed {
                souls::service_dispatch::reconcile_ambulances(self);
                services::fire::reconcile_idle_aprons(self);
                apron_revision = generation;
            }
            if topology_changed || driving != driving_revision {
                services::garbage::reconcile_access(self);
                driving_revision = driving;
            }
            utils::scheduler::drain_commands(self);
            if observe_chunks {
                let chunks = self.map().construction_updates().collect();
                self.construction_history.invalidate_chunks(&chunks);
                changed_chunks.extend(chunks);
            }
            if let Some(frame) = history_frame {
                entry_rejection = frame.finish(self, command, &mut history_entry).err();
            }
            self.write::<CommandOutcomes>().record_command(index, start);
        }
        if parent.is_none() {
            if world_replaced {
                self.reset_info_epoch();
                self.construction_history.reset();
            } else if let Some(reason) = entry_rejection {
                self.construction_history.record(Err(reason));
            } else if !history_entry.is_empty() {
                history_entry.measure_retained_bytes();
                self.construction_history.record(Ok(history_entry));
                self.construction_history.invalidate_chunks(&changed_chunks);
            }
        }
        if self.map().walking_topology_generation != topology_generation {
            transit::on_topology_changed(self);
            economy::cargo::on_topology_changed(self);
        } else if self.map().driving_policy_generation != driving_generation {
            transit::on_driving_policy_changed(self);
        }
        if record && (attempted || guard.is_none()) {
            if let Some(reset) = history_marker {
                let tick = self.read::<GameTime>().tick;
                self.write::<Replay>()
                    .push(tick, WorldCommand::ConstructionCheckpoint { reset });
            }
            self.write::<Replay>().record_batch(
                recording_start,
                steps_systems,
                Tick(self.get_tick()),
                deferred_topology,
            );
        }
        if parent.is_none() && !steps_systems && attempted {
            self.publish_info_boundary(true);
        }
        self.write::<CommandOutcomes>().finish_batch(parent);
    }

    fn apply_before_guard(
        &mut self,
        commands: &[&WorldCommand],
        checkpoint: Option<bool>,
        steps_systems: bool,
        construction: BudgetCategory,
        guard: &world_command::CommandGuard<'_>,
    ) {
        let marker = checkpoint.map(|reset| WorldCommand::ConstructionCheckpoint { reset });
        let (prefix, suffix) = commands.split_at(guard.index);
        self.apply_command_batch(
            prefix.iter().copied().chain(marker.iter()),
            false,
            construction,
            false,
            None,
        );
        let mut outcomes = std::mem::take(&mut *self.write::<CommandOutcomes>());
        let marker = checkpoint.map(|_| WorldCommand::ConstructionCheckpoint { reset: false });
        self.apply_command_batch(
            suffix.iter().copied().chain(marker.iter()),
            steps_systems,
            construction,
            false,
            Some(&world_command::CommandGuard { index: 0, ..*guard }),
        );
        let suffix = std::mem::take(&mut *self.write::<CommandOutcomes>());
        outcomes.append_group(guard.index, suffix);
        *self.write::<CommandOutcomes>() = outcomes;
    }

    fn reject_command_batch<'a>(
        &mut self,
        commands: &[&WorldCommand],
        excess: impl Iterator<Item = &'a WorldCommand>,
        tiled: bool,
    ) {
        let reason = if tiled {
            Rejection::LandDenied(map::LandDenial::WorkLimit)
        } else {
            Rejection::WaterWorkLimit
        };
        let parent = self.write::<CommandOutcomes>().begin_batch();
        for (index, command) in commands.iter().enumerate() {
            let start = self.read::<CommandOutcomes>().command_start();
            command.reject_unadmitted(self, reason);
            self.write::<CommandOutcomes>().record_command(index, start);
        }
        {
            let mut outcomes = self.write::<CommandOutcomes>();
            outcomes.reject_batch(reason);
            for (offset, command) in excess.enumerate() {
                if matches!(command, WorldCommand::BuyTile { .. }) {
                    outcomes.reject_excess_purchase(commands.len() + offset, reason);
                }
            }
        }
        utils::scheduler::drain_commands(self);
        self.write::<CommandOutcomes>().finish_batch(parent);
    }

    fn command_count_exceeds_preparation_limit(commands: &[&WorldCommand]) -> bool {
        commands.len() > world_command::MAX_TILED_COMMANDS
            && commands.iter().any(|command| {
                matches!(
                    command,
                    WorldCommand::MapUpgradeRoad { .. }
                        | WorldCommand::MapSetJunctionRules { .. }
                        | WorldCommand::MapMakeWalkingPath { .. }
                        | WorldCommand::MapPlaceParkingGarage { .. }
                        | WorldCommand::MapPlaceParkingLot { .. }
                        | WorldCommand::MapForceParkingLot { .. }
                        | WorldCommand::MapConvertRoundabout { .. }
                )
            })
    }

    fn command_descriptors_fit<'a>(commands: impl Iterator<Item = &'a WorldCommand>) -> bool {
        commands
            .map(WorldCommand::wire_descriptors)
            .fold(0usize, usize::saturating_add)
            <= map::MAX_WATER_BATCH_WORK
    }

    /// Inspect the outer simulation batch limits before applying a tape operation.
    /// Individual command rejections still come from the normal indexed outcomes.
    pub fn command_batch_fits(&self, commands: &[&WorldCommand]) -> bool {
        let commands = match commands.split_last() {
            Some((&&WorldCommand::ConstructionCheckpoint { .. }, prefix)) => prefix,
            _ => commands,
        };
        commands.len() <= self.command_batch_limit()
            && !Self::command_count_exceeds_preparation_limit(commands)
            && Self::command_descriptors_fit(
                commands
                    .iter()
                    .copied()
                    .filter(|command| command.wire_error().is_none()),
            )
    }

    pub fn command_batch_limit(&self) -> usize {
        if self.map().land_ownership().is_tiled() {
            world_command::MAX_TILED_COMMANDS
        } else {
            world_command::MAX_WIRE_COMMANDS
        }
    }

    pub fn get_tick(&self) -> u64 {
        self.resources.read::<GameTime>().tick.0
    }

    pub fn hashes(&self) -> BTreeMap<String, u64> {
        let mut hashes = BTreeMap::new();
        let ser = common::saveload::Bincode::encode(&self.world).unwrap();
        hashes.insert("world".to_string(), common::hash_u64(&*ser));

        unsafe {
            for l in &*addr_of!(SAVELOAD_FUNCS) {
                if let Some(hash) = l.hash(self) {
                    hashes.insert(l.name.to_string(), hash);
                }
            }
        }

        hashes
    }

    pub fn load_replay_from_disk(save_name: &str) -> Option<Replay> {
        let path = ReplayJson::filename(&format!("{save_name}_replay"));
        let result = (|| {
            let bytes = read_slot_member(&path)
                .map_err(SaveLoadError::Io)?
                .ok_or(SaveLoadError::NotFound)?;
            decode_snapshot_replay(
                &bytes,
                &CompressedBincode::filename(save_name),
                &Bincode::filename(save_name),
            )
        })();
        match result {
            Ok(replay) => Some(replay),
            Err(error) => {
                log::error!("Could not load replay {}: {error}", path.display());
                None
            }
        }
    }

    pub fn load_from_disk(save_name: &str) -> Result<Self, SaveLoadError> {
        let (file, kind, _) = open_snapshot(
            &CompressedBincode::filename(save_name),
            &Bincode::filename(save_name),
        )?;
        let sim = Self::load_snapshot(file, kind)?;
        log::info!("successfully loaded simulation {save_name}");
        Ok(sim)
    }

    pub fn load_from_slot(root: &Path, id: &SlotId) -> Result<Self, SaveLoadError> {
        let paths = saveload::slot_paths(root, id).map_err(SaveLoadError::Io)?;
        let (file, kind, _) = open_snapshot(&paths.zip, &paths.bc)?;
        Self::load_snapshot(file, kind)
    }

    /// Reopen the normal slot and read its identity from the same file handle.
    pub fn load_revisioned_slot(
        root: &Path,
        id: &SlotId,
    ) -> Result<(Self, SnapshotHeader), SaveLoadError> {
        let paths = saveload::slot_paths(root, id).map_err(SaveLoadError::Io)?;
        let (mut file, kind, _) = open_snapshot(&paths.zip, &paths.bc)?;
        let header = read_snapshot_header(&mut file, kind)?;
        header.check_load_compatibility()?;
        file.rewind().map_err(SaveLoadError::Io)?;
        let simulation = Self::decode_snapshot(&read_snapshot(file, kind)?)?;
        Ok((simulation, header))
    }

    fn load_snapshot(mut file: fs::File, kind: SnapshotKind) -> Result<Self, SaveLoadError> {
        // A readable old header is enough to reject the save. If the prefix is
        // unreadable, the normal load still distinguishes oversized and corrupt files.
        if let Ok(header) = read_snapshot_header(&mut file, kind) {
            header.check_load_compatibility()?;
        }
        file.rewind().map_err(SaveLoadError::Io)?;
        Self::decode_snapshot(&read_snapshot(file, kind)?)
    }

    /// Inspect the bounded prefix of compressed slot bytes.
    pub fn compressed_snapshot_header(bytes: &[u8]) -> Result<SnapshotHeader, SaveLoadError> {
        read_snapshot_header(bytes, SnapshotKind::Zip)
    }

    /// Load compressed slot bytes with the same registry and schema checks as a slot file.
    pub fn load_compressed_snapshot(bytes: &[u8], limit: usize) -> Result<Self, SaveLoadError> {
        let limit = limit.min(MAX_SNAPSHOT_BYTES);
        if bytes.len() > limit {
            return Err(SaveLoadError::SnapshotTooLarge { limit });
        }
        read_snapshot_header(bytes, SnapshotKind::Zip)?.check_load_compatibility()?;
        Self::decode_snapshot(&decompress_snapshot(bytes, limit)?)
    }

    pub fn validate_listed_snapshot(root: &Path, entry: &SlotEntry) -> Result<(), SaveLoadError> {
        open_listed_snapshot(root, entry).map(|_| ())
    }

    pub fn load_listed_snapshot(root: &Path, entry: &SlotEntry) -> Result<Self, SaveLoadError> {
        let (mut file, kind) = open_listed_snapshot(root, entry)?;
        file.rewind().map_err(SaveLoadError::Io)?;
        Self::decode_snapshot(&read_snapshot(file, kind)?)
    }

    pub fn load_replay_from_slot(root: &Path, id: &SlotId) -> Result<Replay, SaveLoadError> {
        let paths = saveload::slot_paths(root, id).map_err(SaveLoadError::Io)?;
        let bytes = read_slot_member(&paths.replay)
            .map_err(SaveLoadError::Io)?
            .ok_or(SaveLoadError::NotFound)?;
        decode_snapshot_replay(&bytes, &paths.zip, &paths.bc)
    }

    /// Validate an in-memory sidecar using the same decoder as a slot reopen.
    pub fn decode_replay_sidecar(
        bytes: &[u8],
        revision: Option<SnapshotRevision>,
    ) -> Result<Replay, SaveLoadError> {
        ReplayJson::decode_sidecar(bytes, revision)
    }

    /// Reads a bounded prefix of the selected snapshot for slot discovery.
    pub fn read_slot_snapshot_header(
        path: &Path,
        kind: SnapshotKind,
    ) -> Result<SnapshotHeader, SaveLoadError> {
        if kind == SnapshotKind::Obstructed {
            return Err(SaveLoadError::Io(nonregular_slot_member(path)));
        }
        let file = open_slot_member(path)
            .map_err(SaveLoadError::Io)?
            .ok_or(SaveLoadError::NotFound)?;
        read_snapshot_header(file, kind)
    }

    fn decode_snapshot(bytes: &[u8]) -> Result<Self, SaveLoadError> {
        let (header, payload) = snapshot_header(bytes)?;
        header.check_load_compatibility()?;
        let version = header.version;
        let enveloped = header.revision.is_some();
        let data: SimulationDeser =
            Bincode::decode_bounded(payload).map_err(|error| SaveLoadError::Corrupt {
                version: Some(version.clone()),
                reason: error.to_string(),
            })?;
        let payload_release = if pathpark_preview_snapshot(&data._header.version) {
            "0.12.0"
        } else {
            &data._header.version
        };
        if enveloped && payload_release != version {
            return Err(SaveLoadError::Corrupt {
                version: Some(version),
                reason: "snapshot payload version does not match the slot header".into(),
            });
        }
        data.check_header_registry(header.registry)?;
        let sim = data.into_sim()?;
        if sim
            .resources
            .try_read::<Map>()
            .ok()
            .is_none_or(|map| map.environment().size().0 == 0)
        {
            return Err(SaveLoadError::Corrupt {
                version: Some(version),
                reason: "the map has no terrain".into(),
            });
        }
        Ok(sim)
    }

    /// Load the world, or back up a refused save before creating its replacement.
    /// The optional message describes the recovery for the caller to display.
    pub fn load_or_new(save_name: &str) -> Result<(Self, Option<String>), String> {
        let error = match Self::load_from_disk(save_name) {
            Ok(sim) => return Ok((sim, None)),
            Err(SaveLoadError::NotFound) => return Ok((Self::new(true), None)),
            Err(SaveLoadError::Io(error)) if error.kind() == io::ErrorKind::InvalidData => {
                let message = format!("Could not read save ({error}). Started a new world with the obstructed save left in place.");
                return Ok((Self::new(true), Some(message)));
            }
            Err(error @ SaveLoadError::Io(_)) => return Err(error.to_string()),
            Err(error) => error,
        };
        let version = match &error {
            SaveLoadError::Incompatible { version } => Some(version.as_str()),
            SaveLoadError::Corrupt { version, .. } => version.as_deref(),
            SaveLoadError::SnapshotTooLarge { .. } | SaveLoadError::PrototypeRegistry => None,
            // The snapshot is readable but its recording cannot drive this
            // build: surface the diagnostic and keep the city untouched,
            // rather than backing it up and starting a new world.
            SaveLoadError::IncompatibleReplay { .. } => {
                return Err(format!("{error}. The save was left untouched."));
            }
            SaveLoadError::NotFound
            | SaveLoadError::SnapshotChanged
            | SaveLoadError::Io(_)
            | SaveLoadError::Encode(_)
            | SaveLoadError::SnapshotWrite(_) => unreachable!("handled above"),
        };
        let backups = saveload::backup_save_files(save_name, version).map_err(|backup_error| {
            format!("{error}. Could not back up the save: {backup_error}")
        })?;
        let message = format!(
            "{error}. Moved {} save file(s) to .bak files in {} and started a new world.",
            backups.len(),
            saveload::save_dir().display()
        );
        log::error!("{message}");
        Ok((Self::new(true), Some(message)))
    }

    pub fn save_to_slot(
        &self,
        root: &Path,
        id: &SlotId,
        revision: SnapshotRevision,
    ) -> Result<SavePhase, SaveLoadError> {
        self.encode_slot(revision)?.publish(root, id)
    }

    /// Captures the current save boundary. The returned data can be encoded off the simulation.
    pub fn capture_slot(&self, revision: SnapshotRevision) -> Result<SlotCapture, SaveLoadError> {
        self.capture_slot_with_limit(revision, MAX_SNAPSHOT_BYTES)
    }

    pub fn capture_slot_with_limit(
        &self,
        revision: SnapshotRevision,
        limit: usize,
    ) -> Result<SlotCapture, SaveLoadError> {
        let header = RegistrySlotSnapshotHeader {
            slot: SlotSnapshotHeader {
                magic: REGISTRY_SLOT_MAGIC,
                version: VERSION.to_owned(),
                revision,
            },
            registry: prototypes::prototypes().fingerprint(),
        };
        // Serialize consecutive wire fields into owned fragments at this boundary.
        // All fragments draw from the same budget, including their map framing.
        let (prefix, resources) = (|| {
            let mut prefix = SlotBuffer::new(limit);
            Bincode::encode_writer(&(header, SaveHeader::current(), &self.world), &mut prefix)?;
            let resources = self.snapshot_resources(false, prefix.remaining())?;
            Ok((prefix.bytes, resources))
        })()
        .map_err(|error| slot_encode_error(error, limit))?;
        let replay = self.read::<Replay>().clone();
        let scale = self.population_scale();
        Ok(SlotCapture {
            prefix,
            resources,
            replay,
            revision,
            game_tick: self.get_tick(),
            population: scale.persons(self.world.humans.len()),
            persons_per_agent: scale.persons_per_agent(),
            money_cents: self.read::<economy::Government>().money.cents(),
        })
    }

    /// Synchronously captures and encodes a save.
    pub fn encode_slot(&self, revision: SnapshotRevision) -> Result<EncodedSlot, SaveLoadError> {
        self.capture_slot(revision)?.encode()
    }

    pub fn save_to_disk(&self, save_name: &str) {
        self.save_snapshot_and_replay(save_name);
    }

    /// Saves through the usual snapshot and replay paths and reports the
    /// publication outcome; only [`SaveOutcome::Refused`] leaves the
    /// previous save untouched.
    pub fn save_snapshot_and_replay(&self, save_name: &str) -> SaveOutcome {
        self.save_snapshot_and_replay_with_limit(save_name, MAX_SNAPSHOT_BYTES)
    }

    /// [Self::save_snapshot_and_replay] with an explicit capture limit.
    pub fn save_snapshot_and_replay_with_limit(
        &self,
        save_name: &str,
        limit: usize,
    ) -> SaveOutcome {
        if self.read::<Replay>().migrated_city() {
            let zip = CompressedBincode::filename(save_name);
            let bc = Bincode::filename(save_name);
            match open_snapshot(&zip, &bc) {
                Ok((file, kind, _)) => {
                    if !current_snapshot_file(file, kind).unwrap_or(false) {
                        log::error!(
                            "Save the migrated city to a new slot to preserve the original"
                        );
                        return SaveOutcome::Refused;
                    }
                }
                Err(SaveLoadError::NotFound) => {}
                Err(error) => {
                    log::error!("Could not check the original snapshot: {error}");
                    return SaveOutcome::Refused;
                }
            }
        }
        // Every save stamps a fresh revision so the published snapshot and
        // its replay sidecar always agree; a stale sidecar never matches.
        let revision = Self::fresh_snapshot_revision();
        let encoded = self
            .capture_slot_with_limit(revision, limit)
            .and_then(|capture| capture.encode_with_limit(limit));
        let encoded = match encoded {
            Ok(encoded) => encoded,
            Err(error) => {
                log::error!("Save {save_name} refused: {error}; the previous save is unchanged");
                return SaveOutcome::Refused;
            }
        };
        let replay = self.read::<Replay>();
        let name = format!("{save_name}_replay");
        let sidecar = if replay.enabled {
            let mut bytes = Vec::new();
            match ReplayJson::write_sidecar(&replay.exportable(), revision, &mut bytes) {
                Ok(()) => Some(bytes),
                Err(error) => {
                    log::error!("Save {save_name} refused: replay export failed: {error}; the previous save is unchanged");
                    return SaveOutcome::Refused;
                }
            }
        } else {
            None
        };
        let zip = CompressedBincode::filename(save_name);
        let sidecar_path = ReplayJson::filename(&name);
        // Gate the save on the previous replay being fully readable, before
        // anything is replaced (HOTFIX-B-f3): an unreadable sidecar aborts
        // here while every artifact is still the previous save. Only a
        // missing (NotFound) previous replay may proceed without it.
        if sidecar.is_some() {
            if let Err(error) = std::fs::read(&sidecar_path) {
                if error.kind() != std::io::ErrorKind::NotFound {
                    log::error!(
                        "Save {save_name} refused: previous replay {name} unreadable: {error}; nothing was replaced"
                    );
                    return SaveOutcome::Refused;
                }
            }
        }
        // Publish the sidecar before the snapshot: a failed sidecar write
        // must not leave the new snapshot paired with a stale replay while
        // claiming the previous save is unchanged. A rename that succeeded
        // is never rolled back: a post-rename durability failure keeps the
        // new files visible and reports uncertain durability; only a
        // pre-rename failure leaves the previous save untouched.
        let mut uncertain = false;
        if let Some(bytes) = &sidecar {
            match saveload::write_atomic(&sidecar_path, bytes) {
                Ok(()) => {}
                Err(saveload::AtomicWriteError::PostCommitDurability(error)) => {
                    uncertain = true;
                    log::warn!(
                        "Replay {name} was replaced but its durability is uncertain: {error}"
                    );
                }
                Err(error) => {
                    log::error!("Could not publish replay {name}: {error}; nothing was replaced");
                    return SaveOutcome::Refused;
                }
            }
        }
        match saveload::write_atomic(&zip, &encoded.into_snapshot_bytes()) {
            Ok(()) => {}
            Err(saveload::AtomicWriteError::PostCommitDurability(error)) => {
                log::warn!(
                    "Save {save_name} was replaced but its durability is uncertain: {error}"
                );
                return SaveOutcome::SavedDurabilityUncertain;
            }
            Err(error) => {
                if uncertain {
                    // The sidecar rename committed: it stays visible (never
                    // roll back a committed rename) even though the snapshot
                    // was refused before its own rename.
                    log::error!(
                        "Could not publish save {save_name}: {error}; the replay sidecar was already replaced and stays visible"
                    );
                    return SaveOutcome::PartiallySaved;
                }
                log::error!("Could not publish save {save_name}: {error}; nothing was replaced");
                return SaveOutcome::Refused;
            }
        }
        if sidecar.is_none() {
            if let Err(error) = remove_replay(&sidecar_path) {
                log::error!("Could not remove replay {name}: {error}");
            }
        }
        if uncertain {
            SaveOutcome::SavedDurabilityUncertain
        } else {
            SaveOutcome::Saved
        }
    }

    /// A fresh, non-zero snapshot revision for every save: time entropy
    /// mixed with a per-process sequence, so two saves never share a
    /// revision even on a coarse clock.
    fn fresh_snapshot_revision() -> SnapshotRevision {
        static SAVE_REVISION_SEQ: AtomicU64 = AtomicU64::new(0);
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|elapsed| u128::from(elapsed.as_nanos()))
            .unwrap_or(0);
        let seq = u128::from(SAVE_REVISION_SEQ.fetch_add(1, Ordering::SeqCst) & 0xFFFFF);
        SnapshotRevision::new((nanos << 20) | seq)
    }

    /// One-time migration for a server that started on a legacy city. The
    /// migrated-city guard refuses to overwrite the original file, so
    /// without this the save can never be persisted. Encodes and verifies
    /// the new working copy first, preserves the original by copying it to
    /// `.bak` files, replaces atomically, and restores the original if the
    /// published copy fails verification. Later saves update the working
    /// copy. A no-op for a city that is not migrated or whose save is
    /// already current.
    pub fn migrate_legacy_save(&self, save_name: &str) -> Result<(), String> {
        self.migrate_legacy_save_with_limit(save_name, MAX_SNAPSHOT_BYTES)
    }

    /// [Self::migrate_legacy_save] with an explicit capture limit. The
    /// failed-publication regression drives this with a one-byte limit: a
    /// refused publication must leave the original world on the startup
    /// path, loadable by the next start.
    pub fn migrate_legacy_save_with_limit(
        &self,
        save_name: &str,
        limit: usize,
    ) -> Result<(), String> {
        if !self.read::<Replay>().migrated_city() {
            return Ok(());
        }
        let zip = CompressedBincode::filename(save_name);
        let bc = Bincode::filename(save_name);
        let preserve = match open_snapshot(&zip, &bc) {
            Ok((file, kind, _)) => !current_snapshot_file(file, kind)
                .map_err(|error| format!("Could not check the save {save_name}: {error}"))?,
            Err(SaveLoadError::NotFound) => false,
            Err(error) => return Err(format!("Could not check the save {save_name}: {error}")),
        };
        if !preserve {
            // Nothing on disk, or already a current working copy.
            return Ok(());
        }
        // Encode the new working copy in memory before the original leaves
        // the startup path: a refused publication cannot strand the world
        // with only .bak files behind it.
        let revision = Self::fresh_snapshot_revision();
        let encoded = self
            .capture_slot_with_limit(revision, limit)
            .and_then(|capture| capture.encode_with_limit(limit))
            .map_err(|error| {
                format!("Could not save the migrated city to {save_name}: {error}; the original is unchanged")
            })?;
        let sidecar = {
            let replay = self.read::<Replay>();
            if replay.enabled {
                let name = format!("{save_name}_replay");
                let mut bytes = Vec::new();
                ReplayJson::write_sidecar(&replay.exportable(), revision, &mut bytes).map_err(|error| {
                    format!("Could not export the migrated replay {name}: {error}; the original is unchanged")
                })?;
                Some(bytes)
            } else {
                None
            }
        };
        // Verify the staged bytes before anything touches the startup
        // path: a capture that does not round-trip to the same city is
        // refused before publication, not discovered after it
        // (HOTFIX-B-f2).
        let snapshot_bytes = encoded.into_snapshot_bytes();
        let staged = Simulation::load_compressed_snapshot(&snapshot_bytes, MAX_SNAPSHOT_BYTES)
            .map_err(|error| {
                format!(
                "Could not verify the staged save {save_name}: {error}; the original is unchanged"
            )
            })?;
        if staged.hashes() != self.hashes() {
            return Err(format!(
                "The staged save {save_name} failed verification: the city hash changed; the original is unchanged"
            ));
        }
        // Preserve the original by copying; it stays on the startup path
        // until the verified working copy replaces it atomically.
        let backups =
            saveload::backup_save_files_copy(save_name, Some(VERSION)).map_err(|error| {
                format!("Could not preserve the original save {save_name}: {error}")
            })?;
        log::info!(
            "Preserved {} original save file(s) for {save_name} as .bak files",
            backups.len()
        );
        // Replace atomically, verify the published copy, and restore the
        // original on any failure so the next start loads the legacy world
        // instead of silently creating a fresh city.
        let publish = self
            .publish_migrated_working_copy(save_name, &snapshot_bytes, sidecar.as_ref())
            .and_then(|_| {
                let reopened = Self::load_from_disk(save_name).map_err(|error| {
                    format!("The migrated save {save_name} failed verification: {error}")
                })?;
                if reopened.hashes() != self.hashes() {
                    return Err(format!(
                        "The migrated save {save_name} failed verification: the city hash changed"
                    ));
                }
                Ok(())
            });
        if let Err(publish_error) = publish {
            let mut error = publish_error;
            if let Err(restore_error) = saveload::restore_saved_files(&backups) {
                log::error!(
                    "Could not restore the original save {save_name}: {restore_error}; \
                     the preserved backups are at: {}",
                    backups
                        .iter()
                        .map(|(backup, _)| backup.display().to_string())
                        .collect::<Vec<_>>()
                        .join(", ")
                );
                error = format!("{error}; restoring the original save failed: {restore_error}");
            }
            // Restore overwrites what was preserved; remove published files
            // that did not exist before so the startup path is exactly the
            // original legacy world again.
            let zip = CompressedBincode::filename(save_name);
            if !backups.iter().any(|(_, original)| original == &zip) {
                let _ = std::fs::remove_file(&zip);
            }
            let sidecar_path = ReplayJson::filename(&format!("{save_name}_replay"));
            if !backups
                .iter()
                .any(|(_, original)| original == &sidecar_path)
            {
                let _ = std::fs::remove_file(&sidecar_path);
            }
            return Err(error);
        }
        log::info!("Migrated save {save_name} and verified the working copy");
        Ok(())
    }

    /// Publish the migrated working copy over the preserved originals.
    fn publish_migrated_working_copy(
        &self,
        save_name: &str,
        bytes: &[u8],
        sidecar: Option<&Vec<u8>>,
    ) -> Result<(), String> {
        let zip = CompressedBincode::filename(save_name);
        saveload::write_atomic(&zip, bytes)
            .map_err(|error| format!("Could not publish save {save_name}: {error}"))?;
        let name = format!("{save_name}_replay");
        match sidecar {
            Some(bytes) => saveload::write_atomic(&ReplayJson::filename(&name), bytes)
                .map_err(|error| format!("Could not publish replay {name}: {error}"))
                .map(|_| ()),
            None => remove_replay(&ReplayJson::filename(&name))
                .map_err(|error| format!("Could not remove replay {name}: {error}"))
                .map(|_| ()),
        }
    }

    pub fn pos<E: WorldTransform>(&self, id: E) -> Option<Vec3> {
        self.world.pos(id)
    }

    pub fn pos_any(&self, id: AnyEntity) -> Option<Vec3> {
        self.world.pos_any(id)
    }

    pub fn get<E: EntityID>(&self, id: E) -> Option<&E::Entity> {
        self.world.get(id)
    }

    pub fn contains(&self, id: AnyEntity) -> bool {
        self.world.contains(id)
    }

    fn allows_resource_write<T: Any>(&self) -> bool {
        use std::any::TypeId;
        if TypeId::of::<T>() == TypeId::of::<SimulationOptions>()
            || TypeId::of::<T>() == TypeId::of::<MapOrigin>()
        {
            return false;
        }
        let protected = [
            TypeId::of::<Map>(),
            TypeId::of::<map::ZoneGrid>(),
            TypeId::of::<map::Environment>(),
        ];
        !protected.contains(&TypeId::of::<T>())
            || !self.resources.contains::<Map>()
            || self
                .resources
                .try_read::<Map>()
                .is_ok_and(|map| !map.land_ownership().is_tiled())
    }

    pub fn write_or_default<T: Any + Send + Sync + Default>(&mut self) -> RefMut<T> {
        assert!(
            self.allows_resource_write::<T>(),
            "resource cannot be updated directly"
        );
        self.resources.write_or_default::<T>()
    }

    pub fn try_write<T: Any + Send + Sync>(&self) -> Option<RefMut<T>> {
        if !self.allows_resource_write::<T>() {
            return None;
        }
        self.resources.try_write().ok()
    }

    pub fn write<T: Any + Send + Sync>(&self) -> RefMut<T> {
        assert!(
            self.allows_resource_write::<T>(),
            "resource cannot be updated directly"
        );
        self.resources.write()
    }

    pub fn read<T: Any + Send + Sync>(&self) -> Ref<T> {
        self.resources.read()
    }

    pub fn map(&self) -> Ref<'_, Map> {
        self.resources.read()
    }

    pub(crate) fn map_mut(&self) -> RefMut<'_, Map> {
        self.resources.write()
    }

    pub(crate) fn zone_grid_mut(&self) -> RefMut<'_, map::ZoneGrid> {
        self.resources.write()
    }

    pub fn insert<T: Any + Send + Sync>(&mut self, res: T) {
        assert!(
            self.allows_resource_write::<T>(),
            "resource cannot be updated directly"
        );
        self.resources.insert(res);
    }
}

impl Simulation {
    fn snapshot_resources(
        &self,
        encode_replay: bool,
        mut remaining: usize,
    ) -> io::Result<FastMap<String, Vec<u8>>> {
        let mut resources = FastMap::default();
        let registry = prototypes::try_prototypes();
        let registered = unsafe { &*addr_of!(SAVELOAD_FUNCS) };
        let departures = map_dynamic::PendingPassengerDepartures::capture(self);
        charge_slot_bytes(
            &mut remaining,
            Bincode::encoded_size(
                &(registered.len()
                    + 1
                    + usize::from(registry.is_some())
                    + usize::from(departures.is_some())),
            )?,
        )?;

        let mut capture = |name: &str, save: &dyn Fn(&mut SlotBuffer) -> io::Result<()>| {
            // Charge the name and the shortest length field before allocating.
            charge_slot_bytes(&mut remaining, Bincode::encoded_size(&(name, 0usize))?)?;
            let mut payload = SlotBuffer::new(slot_payload_limit(remaining)?);
            save(&mut payload)?;
            charge_slot_bytes(&mut remaining, payload.bytes.len())?;
            charge_slot_bytes(
                &mut remaining,
                Bincode::encoded_size(&payload.bytes.len())? - 1,
            )?;
            resources.insert(name.to_string(), payload.bytes);
            Ok::<_, io::Error>(())
        };
        for resource in registered {
            // Insert the placeholder at the original position to preserve the
            // legacy FxHashMap iteration order, including growth on insertion.
            capture(resource.name, &|output| {
                if encode_replay || resource.name != ReplayJson::RESOURCE_NAME {
                    (resource.save)(self, output)?;
                }
                Ok(())
            })?;
        }
        if let Some(registry) = registry {
            capture("prototype_registry", &|output| {
                Bincode::encode_writer(&registry.fingerprint(), output)
            })?;
        }
        capture("map_origin", &|output| {
            Bincode::encode_writer(&*self.read::<MapOrigin>(), output)
        })?;
        if let Some(departures) = departures {
            capture(
                map_dynamic::PendingPassengerDepartures::RESOURCE,
                &|output| Bincode::encode_writer(&departures, output),
            )?;
        }
        Ok(resources)
    }
}

impl Serialize for Simulation {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        log::info!("serializing sim state");
        let t = Instant::now();
        let res = self
            .snapshot_resources(true, usize::MAX)
            .map_err(serde::ser::Error::custom)?;
        log::info!("took {}s to serialize resources", t.elapsed().as_secs_f32());

        let v = SimulationSer {
            header: SaveHeader::current(),
            world: &self.world,
            res,
        }
        .serialize(serializer);
        log::info!("took {}s to serialize in total", t.elapsed().as_secs_f32());
        v
    }
}

#[derive(Serialize, Deserialize)]
struct SaveHeader {
    version: String,
}

impl SaveHeader {
    fn current() -> Self {
        Self {
            version: VERSION.to_owned(),
        }
    }
}

// A legacy Bincode string length cannot start with 0xff. Keep the normal
// Simulation serialization inside the slot envelope for legacy and network callers.
const SLOT_SNAPSHOT_MAGIC: [u8; 12] = *b"\xffEGREGORIA\0\x01";
const REGISTRY_SLOT_MAGIC: [u8; 12] = *b"\xffEGREGORIA\0\x02";

#[derive(Serialize, Deserialize)]
struct SlotSnapshotHeader {
    magic: [u8; 12],
    version: String,
    revision: SnapshotRevision,
}

#[derive(Serialize, Deserialize)]
struct RegistrySlotSnapshotHeader {
    slot: SlotSnapshotHeader,
    registry: u64,
}

#[derive(Debug, PartialEq, Eq)]
pub struct SnapshotHeader {
    pub version: String,
    pub revision: Option<SnapshotRevision>,
    registry: Option<u64>,
}

impl SnapshotHeader {
    pub fn registry_fingerprint(&self) -> Option<u64> {
        self.registry
    }

    pub fn command_protocol() -> &'static str {
        common::saveload::COMMAND_PROTOCOL_REVISION
    }

    pub fn check_compatibility(&self) -> Result<(), SaveLoadError> {
        SnapshotSchema::for_registry(&self.version, self.registry)
            .map(|_| ())
            .or_else(|error| {
                if self.version == "0.12.0" {
                    SnapshotSchema::PathPark.check_registry(self.registry)
                } else {
                    Err(error)
                }
            })
    }

    fn check_load_compatibility(&self) -> Result<(), SaveLoadError> {
        if self.revision.is_none() {
            // Unenveloped debug snapshots carry the fingerprint in the payload.
            return self.check_version();
        }
        self.check_compatibility()
    }

    fn check_version(&self) -> Result<(), SaveLoadError> {
        if !compatible_save_version(&self.version) {
            return Err(SaveLoadError::Incompatible {
                version: self.version.clone(),
            });
        }
        Ok(())
    }
}

fn check_prototype_registry(fingerprint: Option<u64>) -> Result<(), SaveLoadError> {
    if !prototypes::try_prototypes()
        .is_some_and(|current| fingerprint == Some(current.fingerprint()))
    {
        return Err(SaveLoadError::PrototypeRegistry);
    }
    Ok(())
}

fn snapshot_header(mut bytes: &[u8]) -> Result<(SnapshotHeader, &[u8]), SaveLoadError> {
    let slot = if bytes.starts_with(&REGISTRY_SLOT_MAGIC) {
        let header: RegistrySlotSnapshotHeader =
            Bincode::decode_bounded_prefix(&mut bytes).map_err(corrupt_header)?;
        Some((header.slot, Some(header.registry)))
    } else if bytes.starts_with(&SLOT_SNAPSHOT_MAGIC) {
        let header: SlotSnapshotHeader =
            Bincode::decode_bounded_prefix(&mut bytes).map_err(corrupt_header)?;
        Some((header, None))
    } else {
        None
    };
    if let Some((slot, registry)) = slot {
        return Ok((
            SnapshotHeader {
                version: slot.version,
                revision: Some(slot.revision),
                registry,
            },
            bytes,
        ));
    }
    let mut prefix = bytes;
    let SaveHeader { version } =
        Bincode::decode_bounded_prefix(&mut prefix).map_err(corrupt_header)?;
    Ok((
        SnapshotHeader {
            version,
            revision: None,
            registry: None,
        },
        bytes,
    ))
}

fn deserialize_save_header<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<SaveHeader, D::Error> {
    let header = SaveHeader::deserialize(deserializer)?;
    let version = &header.version;
    if !compatible_save_version(version) {
        return Err(serde::de::Error::custom(format!(
            "Save has version {version:?}, expected {VERSION:?}"
        )));
    }
    Ok(header)
}

/// The outcome of [`Simulation::save_snapshot_and_replay`]: whether the save
/// was published durably, published with uncertain durability, or refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SaveOutcome {
    /// Both artifacts were replaced and synced: the save is durable.
    Saved,
    /// The renames succeeded but a final directory sync failed: the new pair
    /// is visible on disk and its crash durability is uncertain. A committed
    /// rename is never rolled back.
    SavedDurabilityUncertain,
    /// The replay sidecar was replaced but the snapshot was refused before
    /// its rename: the pair on disk is inconsistent (new replay, old
    /// snapshot) until the next save; nothing is rolled back.
    PartiallySaved,
    /// Refused before any replacement: the previous save is intact.
    Refused,
}

impl SaveOutcome {
    /// True when the save was published, durably or not: callers must not
    /// claim the previous save is unchanged.
    pub fn is_saved(self) -> bool {
        !matches!(self, SaveOutcome::Refused)
    }
}

#[derive(Debug)]
pub enum SaveLoadError {
    NotFound,
    SnapshotChanged,
    SnapshotTooLarge {
        limit: usize,
    },
    Incompatible {
        version: String,
    },
    IncompatibleReplay {
        version: String,
    },
    PrototypeRegistry,
    Corrupt {
        version: Option<String>,
        reason: String,
    },
    Io(io::Error),
    Encode(io::Error),
    SnapshotWrite(AtomicWriteError),
}

impl Display for SaveLoadError {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotFound => f.write_str("Save not found"),
            Self::SnapshotChanged => f.write_str("Save changed since it was listed"),
            Self::SnapshotTooLarge { limit } => {
                write!(f, "Save exceeds the inflate size limit of {limit} bytes")
            }
            Self::Incompatible { version } => {
                write!(
                    f,
                    "Save version {:?} was made with an older or different game version and cannot be loaded by {:?}",
                    version.trim(),
                    VERSION.trim()
                )
            }
            Self::IncompatibleReplay { version } => {
                write!(f, "{}", replay_version_error(version))
            }
            Self::PrototypeRegistry => {
                f.write_str("Save or replay requires a different prototype registry")
            }
            Self::Corrupt { reason, .. } => write!(f, "Save is corrupt ({reason})"),
            Self::Io(error) => write!(f, "Could not read save ({error})"),
            Self::Encode(error) => write!(f, "Could not encode snapshot ({error})"),
            Self::SnapshotWrite(error) => write!(f, "Could not publish snapshot ({error})"),
        }
    }
}

impl std::error::Error for SaveLoadError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(error) | Self::Encode(error) => Some(error),
            Self::SnapshotWrite(error) => Some(error),
            _ => None,
        }
    }
}

/// Returned after a durable snapshot replacement.
#[derive(Debug)]
pub enum SavePhase {
    Complete,
    SidecarsFailed {
        replay: Option<AtomicWriteError>,
        meta: Option<AtomicWriteError>,
    },
}

/// Owned state for a single revision of a city.
/// Limit Vec growth before writing, including when a serializer emits many small writes.
struct SlotBuffer {
    bytes: Vec<u8>,
    limit: usize,
}

impl SlotBuffer {
    fn new(limit: usize) -> Self {
        Self {
            bytes: Vec::new(),
            limit,
        }
    }

    fn remaining(&self) -> usize {
        self.limit - self.bytes.len()
    }

    #[cold]
    fn grow(&mut self, size: usize) -> io::Result<()> {
        if size > self.remaining() {
            return Err(slot_limit_error());
        }
        let len = self.bytes.len();
        let capacity = self.bytes.capacity().saturating_mul(2).max(4096);
        let capacity = capacity.max(len + size).min(self.limit);
        self.bytes
            .try_reserve_exact(capacity - len)
            .map_err(io::Error::other)
    }
}

impl Write for SlotBuffer {
    #[inline]
    fn write(&mut self, input: &[u8]) -> io::Result<usize> {
        self.write_all(input)?;
        Ok(input.len())
    }

    #[inline(always)]
    fn write_all(&mut self, input: &[u8]) -> io::Result<()> {
        if input.len() > self.bytes.capacity().min(self.limit) - self.bytes.len() {
            self.grow(input.len())?;
        }
        self.bytes.extend_from_slice(input);
        Ok(())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn slot_limit_error() -> io::Error {
    io::Error::from(io::ErrorKind::FileTooLarge)
}

fn charge_slot_bytes(remaining: &mut usize, bytes: usize) -> io::Result<()> {
    *remaining = remaining.checked_sub(bytes).ok_or_else(slot_limit_error)?;
    Ok(())
}

/// Includes the variable-length Bincode length field, whose first byte is already charged.
fn slot_payload_limit(remaining: usize) -> io::Result<usize> {
    let mut payload = remaining;
    while Bincode::encoded_size(&payload)? - 1 > remaining - payload {
        payload -= 1;
    }
    Ok(payload)
}

fn slot_encode_error(error: io::Error, limit: usize) -> SaveLoadError {
    if error.kind() == io::ErrorKind::FileTooLarge {
        SaveLoadError::SnapshotTooLarge { limit }
    } else {
        SaveLoadError::Encode(error)
    }
}

pub struct SlotCapture {
    prefix: Vec<u8>,
    resources: FastMap<String, Vec<u8>>,
    replay: Replay,
    revision: SnapshotRevision,
    game_tick: u64,
    population: u64,
    persons_per_agent: u16,
    money_cents: i64,
}

impl SlotCapture {
    pub fn encode(self) -> Result<EncodedSlot, SaveLoadError> {
        self.encode_with_limit(MAX_SNAPSHOT_BYTES)
    }

    pub fn encode_with_limit(self, limit: usize) -> Result<EncodedSlot, SaveLoadError> {
        let Self {
            prefix: mut bytes,
            mut resources,
            replay,
            revision,
            game_tick,
            population,
            persons_per_agent,
            money_cents,
        } = self;
        let snapshot = (|| {
            // Reject the known contribution before writing any embedded JSON.
            let mut remaining = limit;
            charge_slot_bytes(&mut remaining, bytes.len())?;
            charge_slot_bytes(&mut remaining, Bincode::encoded_size(&resources.len())?)?;
            for (name, payload) in &resources {
                charge_slot_bytes(
                    &mut remaining,
                    Bincode::encoded_size(&(name, payload.len()))?,
                )?;
                charge_slot_bytes(&mut remaining, payload.len())?;
            }

            let mut embedded = SlotBuffer::new(slot_payload_limit(remaining)?);
            ReplayJson::encode_writer(&replay, &mut embedded)?;
            charge_slot_bytes(&mut remaining, embedded.bytes.len())?;
            charge_slot_bytes(
                &mut remaining,
                Bincode::encoded_size(&embedded.bytes.len())? - 1,
            )?;
            *resources
                .get_mut(ReplayJson::RESOURCE_NAME)
                .expect("the replay resource is registered") = embedded.bytes;

            // The final size is known. Preserve wire order and copy payloads directly.
            bytes
                .try_reserve_exact(limit - remaining - bytes.len())
                .map_err(io::Error::other)?;
            Bincode::encode_writer(&resources.len(), &mut bytes)?;
            for (name, payload) in resources {
                Bincode::encode_writer(&(name, payload.len()), &mut bytes)?;
                bytes.extend_from_slice(&payload);
            }
            Ok(CompressedBincode::compress(&bytes))
        })()
        .map_err(|error| slot_encode_error(error, limit))?;
        let migrated_city = replay.migrated_city();
        let replay = (replay.enabled && !migrated_city).then_some(replay);
        Ok(EncodedSlot {
            snapshot,
            replay,
            migrated_city,
            display_name: None,
            camera: None,
            revision,
            game_tick,
            population,
            persons_per_agent,
            money_cents,
        })
    }
}

pub struct EncodedSlot {
    snapshot: Vec<u8>,
    replay: Option<Replay>,
    migrated_city: bool,
    display_name: Option<String>,
    camera: Option<SlotCamera>,
    revision: SnapshotRevision,
    game_tick: u64,
    population: u64,
    persons_per_agent: u16,
    money_cents: i64,
}

impl EncodedSlot {
    /// Returns the complete snapshot for an isolated in-memory restore.
    pub fn into_snapshot_bytes(self) -> Vec<u8> {
        self.snapshot
    }

    pub fn with_display_name(mut self, display_name: String) -> Self {
        self.display_name = Some(display_name);
        self
    }

    pub fn with_camera(mut self, camera: SlotCamera) -> Self {
        self.camera = Some(camera);
        self
    }

    /// Publishes a snapshot followed by its sidecars. The caller coordinates
    /// publication and deletion of the same slot.
    pub fn publish(self, root: &Path, id: &SlotId) -> Result<SavePhase, SaveLoadError> {
        self.publish_with_gate(root, id, || Some(())).unwrap()
    }

    /// Stream replay staging before acquiring the publication gate. The gate
    /// covers snapshot replacement and all sidecar changes.
    pub fn publish_with_gate<G>(
        self,
        root: &Path,
        id: &SlotId,
        acquire: impl FnOnce() -> Option<G>,
    ) -> Option<Result<SavePhase, SaveLoadError>> {
        let paths = match saveload::slot_paths(root, id) {
            Ok(paths) => paths,
            Err(error) => {
                return Some(Err(SaveLoadError::SnapshotWrite(
                    AtomicWriteError::PreCommit(error),
                )))
            }
        };
        let mut acquire = Some(acquire);
        let mut guard = None;
        let mut snapshot_result = None;
        let mut commit_snapshot = || {
            snapshot_result
                .get_or_insert_with(|| {
                    guard = acquire.take().unwrap()();
                    guard.as_ref()?;
                    let preserve_source = || -> io::Result<()> {
                        if !self.migrated_city {
                            return Ok(());
                        }
                        match open_snapshot(&paths.zip, &paths.bc) {
                            Ok((file, kind, _)) => {
                                if !current_snapshot_file(file, kind).map_err(io::Error::other)? {
                                    return Err(io::Error::new(io::ErrorKind::AlreadyExists,
                                        "Save the migrated city to a new slot to preserve the original"));
                                }
                            }
                            Err(SaveLoadError::NotFound) => {}
                            Err(error) => return Err(io::Error::other(error)),
                        }
                        Ok(())
                    };
                    Some(preserve_source().map_err(AtomicWriteError::PreCommit)
                        .and_then(|_| saveload::write_atomic(&paths.zip, &self.snapshot)))
                })
                .as_ref()
                .is_some_and(Result::is_ok)
        };

        // The buffered writer has flushed the full pretty JSON before the
        // gate is taken. If staging fails, still try to publish the snapshot.
        let staged_replay = self.replay.as_ref().map(|replay| {
            saveload::write_atomic_with(&paths.replay, |output| {
                ReplayJson::write_sidecar(&replay.exportable(), self.revision, &mut *output)?;
                output.flush()?;
                if commit_snapshot() {
                    Ok(())
                } else {
                    Err(io::Error::other("Snapshot was not published"))
                }
            })
        });
        commit_snapshot();
        if let Err(error) = snapshot_result.unwrap()? {
            return Some(Err(SaveLoadError::SnapshotWrite(error)));
        }
        let replay = staged_replay
            .unwrap_or_else(|| remove_replay(&paths.replay).map_err(AtomicWriteError::PreCommit));
        let meta = SlotMeta {
            display_name: self.display_name.unwrap_or_else(|| id.to_string()),
            game_tick: self.game_tick,
            population: self.population,
            persons_per_agent: self.persons_per_agent,
            money_cents: self.money_cents,
            saved_at_unix: SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_secs(),
            revision: Some(self.revision.get()),
            camera: self.camera,
        };
        let meta = saveload::write_slot_meta(root, id, &meta);
        Some(Ok(match (replay, meta) {
            (Ok(()), Ok(())) => SavePhase::Complete,
            (replay, meta) => SavePhase::SidecarsFailed {
                replay: replay.err(),
                meta: meta.err(),
            },
        }))
    }
}

fn remove_replay(path: &Path) -> io::Result<()> {
    match fs::remove_file(path) {
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(()),
        result => result,
    }
}

fn open_snapshot<'a>(
    zip: &'a Path,
    bc: &'a Path,
) -> Result<(fs::File, SnapshotKind, &'a Path), SaveLoadError> {
    if let Some(file) = open_slot_member(zip).map_err(SaveLoadError::Io)? {
        return Ok((file, SnapshotKind::Zip, zip));
    }
    let file = open_slot_member(bc)
        .map_err(SaveLoadError::Io)?
        .ok_or(SaveLoadError::NotFound)?;
    Ok((file, SnapshotKind::Bc, bc))
}

fn open_listed_snapshot(
    root: &Path,
    entry: &SlotEntry,
) -> Result<(fs::File, SnapshotKind), SaveLoadError> {
    let paths = saveload::slot_paths(root, &entry.id).map_err(SaveLoadError::Io)?;
    let (mut file, kind, path) =
        open_snapshot(&paths.zip, &paths.bc).map_err(|_| SaveLoadError::SnapshotChanged)?;
    if !entry
        .matches_snapshot_file(path, kind, &file)
        .map_err(SaveLoadError::Io)?
    {
        return Err(SaveLoadError::SnapshotChanged);
    }
    let header =
        read_snapshot_header(&mut file, kind).map_err(|_| SaveLoadError::SnapshotChanged)?;
    if !compatible_save_version(&header.version) || header.revision != entry.revision {
        return Err(SaveLoadError::SnapshotChanged);
    }
    header.check_compatibility()?;
    Ok((file, kind))
}

fn read_snapshot_header(
    file: impl Read,
    kind: SnapshotKind,
) -> Result<SnapshotHeader, SaveLoadError> {
    // The envelope contains magic, a version string and a u128 revision.
    let mut prefix = [0u8; 256];
    let len = if kind == SnapshotKind::Zip {
        CompressedBincode::read_prefix(file, &mut prefix).map_err(corrupt_header)?
    } else {
        let mut bytes = Vec::new();
        file.take(prefix.len() as u64)
            .read_to_end(&mut bytes)
            .map_err(SaveLoadError::Io)?;
        prefix[..bytes.len()].copy_from_slice(&bytes);
        bytes.len()
    };
    snapshot_header(&prefix[..len]).map(|(header, _)| header)
}

const MAX_SNAPSHOT_BYTES: usize = 256 * 1024 * 1024;

fn current_snapshot_file(mut file: fs::File, kind: SnapshotKind) -> Result<bool, SaveLoadError> {
    let header = read_snapshot_header(&mut file, kind)?;
    if header.version != VERSION {
        return Ok(false);
    }
    if header.registry.is_some() && check_prototype_registry(header.registry).is_err() {
        return Ok(false);
    }
    file.rewind().map_err(SaveLoadError::Io)?;
    let bytes = read_snapshot(file, kind)?;
    let (_, payload) = snapshot_header(&bytes)?;
    let snapshot: SimulationDeser = Bincode::decode_bounded(payload).map_err(corrupt_header)?;
    snapshot.check_header_registry(header.registry)?;
    Ok(snapshot.schema()? == SnapshotSchema::Current)
}

fn read_snapshot(mut file: fs::File, kind: SnapshotKind) -> Result<Vec<u8>, SaveLoadError> {
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes).map_err(SaveLoadError::Io)?;
    if kind == SnapshotKind::Bc {
        return Ok(bytes);
    }
    decompress_snapshot(&bytes, MAX_SNAPSHOT_BYTES)
}

fn decompress_snapshot(bytes: &[u8], limit: usize) -> Result<Vec<u8>, SaveLoadError> {
    CompressedBincode::decompress_limited(bytes, limit).map_err(|error| {
        if error.kind() == io::ErrorKind::FileTooLarge {
            SaveLoadError::SnapshotTooLarge { limit }
        } else {
            corrupt_header(error)
        }
    })
}

fn decode_snapshot_replay(bytes: &[u8], zip: &Path, bc: &Path) -> Result<Replay, SaveLoadError> {
    let header = match Simulation::read_slot_snapshot_header(zip, SnapshotKind::Zip) {
        Err(SaveLoadError::NotFound) => Simulation::read_slot_snapshot_header(bc, SnapshotKind::Bc),
        result => result,
    };
    // An unrevisioned debug replay can stand alone when its snapshot cannot be used.
    let revision = header
        .and_then(|header| {
            header.check_compatibility()?;
            Ok(header.revision)
        })
        .ok()
        .flatten();
    ReplayJson::decode_sidecar(bytes, revision)
}

fn corrupt_header(error: io::Error) -> SaveLoadError {
    SaveLoadError::Corrupt {
        version: None,
        reason: error.to_string(),
    }
}

fn nonregular_slot_member(path: &Path) -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidData,
        format!("slot path {} is not a regular file", path.display()),
    )
}

fn open_slot_member(path: &Path) -> io::Result<Option<fs::File>> {
    match saveload::SlotPaths::open_member(path) {
        Ok(file) => Ok(Some(file)),
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error),
    }
}

fn read_slot_member(path: &Path) -> io::Result<Option<Vec<u8>>> {
    let Some(mut file) = open_slot_member(path)? else {
        return Ok(None);
    };
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes)?;
    Ok(Some(bytes))
}

#[derive(Serialize)]
struct SimulationSer<'a> {
    header: SaveHeader,
    world: &'a World,
    res: FastMap<String, Vec<u8>>,
}

#[derive(Deserialize)]
struct SimulationDeser {
    // Bincode reads and validates the leading header before decoding World.
    #[serde(rename = "header", deserialize_with = "deserialize_save_header")]
    _header: SaveHeader,
    world: World,
    #[serde(deserialize_with = "decode_snapshot_resources")]
    res: FastMap<String, Vec<u8>>,
}

fn decode_snapshot_resources<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<FastMap<String, Vec<u8>>, D::Error> {
    struct ResourcesVisitor;
    impl<'de> serde::de::Visitor<'de> for ResourcesVisitor {
        type Value = FastMap<String, Vec<u8>>;

        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            formatter.write_str("unique snapshot resource names and their bytes")
        }

        fn visit_map<A: serde::de::MapAccess<'de>>(
            self,
            mut input: A,
        ) -> Result<Self::Value, A::Error> {
            use serde::de::Error;
            use std::collections::hash_map::Entry;

            let mut resources = FastMap::default();
            while let Some(key) = input.next_key::<String>()? {
                match resources.entry(key) {
                    Entry::Vacant(slot) => {
                        slot.insert(input.next_value::<SnapshotResourceBytes>()?.0);
                    }
                    Entry::Occupied(_) => {
                        return Err(A::Error::custom("duplicate snapshot resource"))
                    }
                }
            }
            Ok(resources)
        }
    }

    deserializer.deserialize_map(ResourcesVisitor)
}

// A bincode byte buffer has the existing Vec<u8> wire layout. Reading the
// checked slice in one operation also avoids walking large resource blobs twice.
struct SnapshotResourceBytes(Vec<u8>);

impl<'de> Deserialize<'de> for SnapshotResourceBytes {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct BytesVisitor;
        impl<'de> serde::de::Visitor<'de> for BytesVisitor {
            type Value = SnapshotResourceBytes;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("snapshot resource bytes")
            }

            fn visit_byte_buf<E: serde::de::Error>(self, bytes: Vec<u8>) -> Result<Self::Value, E> {
                Ok(SnapshotResourceBytes(bytes))
            }

            fn visit_bytes<E: serde::de::Error>(self, bytes: &[u8]) -> Result<Self::Value, E> {
                Ok(SnapshotResourceBytes(bytes.to_vec()))
            }

            fn visit_seq<A: serde::de::SeqAccess<'de>>(
                self,
                input: A,
            ) -> Result<Self::Value, A::Error> {
                use serde::de::value::SeqAccessDeserializer;
                Vec::deserialize(SeqAccessDeserializer::new(input)).map(SnapshotResourceBytes)
            }
        }
        deserializer.deserialize_byte_buf(BytesVisitor)
    }
}

impl<'de> Deserialize<'de> for Simulation {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let snapshot = SimulationDeser::deserialize(deserializer)?;
        if snapshot.schema().map_err(serde::de::Error::custom)? != SnapshotSchema::Current {
            return Err(serde::de::Error::custom(
                "current simulation schema required",
            ));
        }
        snapshot.into_sim().map_err(serde::de::Error::custom)
    }
}

const NEW_SERVICE_RESOURCES: [&str; 5] = [
    "closure_sweeps",
    "service_demand",
    "fleet_garbage",
    "fleet_health",
    "fleet_police",
];

impl SimulationDeser {
    fn registry(&self) -> Result<Option<u64>, SaveLoadError> {
        self.res
            .get("prototype_registry")
            .map(|bytes| Bincode::decode::<u64>(bytes))
            .transpose()
            .map_err(|error| SaveLoadError::Corrupt {
                version: Some(self._header.version.clone()),
                reason: error.to_string(),
            })
    }

    fn check_header_registry(&self, registry: Option<u64>) -> Result<(), SaveLoadError> {
        if registry.is_some() && self.registry()? != registry {
            return Err(SaveLoadError::PrototypeRegistry);
        }
        Ok(())
    }

    fn schema(&self) -> Result<SnapshotSchema, SaveLoadError> {
        SnapshotSchema::for_registry(&self._header.version, self.registry()?)
    }

    fn into_sim(self) -> Result<Simulation, SaveLoadError> {
        let t = Instant::now();
        let corrupt = |reason| SaveLoadError::Corrupt {
            version: Some(self._header.version.clone()),
            reason,
        };
        let version = self._header.version.as_str();
        let registry = self
            .res
            .get("prototype_registry")
            .map(|bytes| Bincode::decode(bytes))
            .transpose()
            .map_err(|error| corrupt(error.to_string()))?;
        let schema = SnapshotSchema::for_registry(version, registry)?;
        let has_incidents = schema.has_incidents();
        // Passenger journeys and rail are present starting with PreTram. The P10
        // household resources exist only in the current layout, which requires all
        // of them; every older layout (PreTram included) loads as a city without
        // households, matched by the earlier job matcher.
        let has_passengers = matches!(schema, SnapshotSchema::Current | SnapshotSchema::PreTram);
        // Waste, care and patrol fleets belong to the current layout only: a legacy
        // profile must not carry them, and the current layout must not miss them.
        for resource in NEW_SERVICE_RESOURCES {
            let present = self.res.contains_key(resource);
            let invalid = match schema {
                SnapshotSchema::Current => !present,
                _ => present,
            };
            if invalid {
                return Err(corrupt(format!(
                    "Unexpected presence or absence of resource {resource}"
                )));
            }
        }
        let has_households = schema == SnapshotSchema::Current;
        for (resource, required) in [
            ("service_incidents", has_incidents),
            ("site_remnants", has_incidents),
            ("fire_fleet", schema.has_current_layout()),
            ("passenger_journey_stats", has_passengers),
            ("passenger_rail", has_passengers),
            ("passenger_rail_refresh", has_passengers),
            ("passenger_tram", schema.has_tram_overlay()),
        ]
        .into_iter()
        .chain(HOUSEHOLD_RESOURCES.map(|resource| (resource, has_households)))
        {
            if self.res.contains_key(resource) != required {
                return Err(corrupt(format!(
                    "Unexpected presence or absence of resource {resource}"
                )));
            }
        }
        // Resource initializers can rebuild derived indexes from the loaded world.
        let mut sim = Simulation::with_world(self.world);
        if !has_households {
            // The initializers above activate the P10 life course for new games
            // and imports; a legacy city loads without those resources and the
            // load loop skips them, so restore the legacy households-off state.
            *sim.write::<souls::demography::Demography>() = Default::default();
            *sim.write::<JobTiers>() = Default::default();
        }

        let map_bytes = self
            .res
            .get("map")
            .ok_or_else(|| corrupt("Missing resource map".into()))?;
        let map = if schema.map_layout_014() {
            Map::decode_snapshot(map_bytes, false)
        } else {
            Map::decode_snapshot(map_bytes, true)
        }
        .map_err(|error| corrupt(format!("Could not decode resource map: {error}")))?;
        let limits = DecodeLimits {
            buildings: map.buildings().len(),
            humans: sim.world.humans.len(),
            roads: map.roads().len(),
            lanes: map.lanes().len(),
            parking_spots: map.parking.spots.len(),
            ..DecodeLimits::default()
        };
        sim.insert(map);

        limits.scope(|| -> Result<(), SaveLoadError> {
            let requires_driveways =
                schema.has_current_layout() || pathpark_preview_snapshot(version);
            let requires_surface_lots = schema.has_current_layout()
                || matches!(
                    version,
                    SURFACE_LOT_SNAPSHOT_VERSION | PATHPARK_SNAPSHOT_VERSION
                );
            let requires_property_parking =
                requires_surface_lots || version == PROPERTY_PARKING_VERSION;
            unsafe {
                for l in &*addr_of!(SAVELOAD_FUNCS) {
                    if l.name == "map" {
                        continue;
                    }
                    if schema != SnapshotSchema::Current {
                        match l.name {
                            "service_incidents" | "site_remnants" if !has_incidents => continue,
                            "fire_fleet" if !schema.has_current_layout() => continue,
                            name if HOUSEHOLD_RESOURCES.contains(&name) => continue,
                            "site_remnants" if schema == SnapshotSchema::P9Wave1 => {
                                let remnants =
                                    crate::souls::demolition::decode_wave1(&self.res[l.name])
                                        .map_err(|error| {
                                            corrupt(format!(
                                                "Could not decode Wave 1 clearance jobs: {error}"
                                            ))
                                        })?;
                                sim.insert(remnants);
                                continue;
                            }
                            ReplayJson::RESOURCE_NAME => {
                                let data = self
                                    .res
                                    .get(l.name)
                                    .ok_or_else(|| corrupt("Missing resource replay".into()))?;
                                let replay =
                                    ReplayJson::decode_legacy_snapshot(data, schema, version)?;
                                sim.insert(replay);
                                continue;
                            }
                            _ => {}
                        }
                    }
                    let Some(data) = self.res.get(l.name) else {
                        let required = (requires_driveways && l.name == "driveway_traffic")
                            || (requires_property_parking && l.name == "property_parking")
                            || (requires_surface_lots && l.name == "surface_lots");
                        if l.optional && !required {
                            continue;
                        }
                        return Err(corrupt(format!("Missing resource {}", l.name)));
                    };
                    if l.name == "property_parking" && !requires_property_parking {
                        use crate::map::building_parking::BuildingParking;
                        let empty = Bincode::encode(&BuildingParking::default())
                            .map_err(|error| corrupt(error.to_string()))?;
                        if data != &empty {
                            return Err(corrupt("unexpected property parking resource".into()));
                        }
                        continue;
                    }
                    if l.name == "driveway_traffic" && !requires_driveways {
                        // Pre-PathPark snapshots omit this entry. The experimental
                        // proof also wrote an empty u64/count pair on stock maps.
                        use crate::transportation::DrivewayTraffic;
                        let empty_legacy = Bincode::decode::<(u64, usize)>(data)
                            .is_ok_and(|(_, count)| count == 0);
                        let empty_current =
                            Bincode::decode::<(DrivewayTraffic, Option<(u64, u64)>)>(data)
                                .is_ok_and(|(traffic, _)| traffic.is_empty());
                        if !empty_legacy && !empty_current {
                            return Err(corrupt("unsupported legacy driveway records".into()));
                        }
                        continue;
                    }
                    (l.load)(&mut sim, data).map_err(|error| {
                        corrupt(format!("Could not decode resource {}: {error}", l.name))
                    })?;
                }
            }

            Ok(())
        })?;

        if !self.res.contains_key("surface_lots") {
            sim.map_mut().restore_legacy_parking_lot_ids();
        }
        let options = *sim.read::<SimulationOptions>();
        let origin: MapOrigin = match self.res.get("map_origin") {
            Some(bytes) => Bincode::decode(bytes).map_err(|error| {
                corrupt(format!("Could not decode snapshot map origin: {error}"))
            })?,
            None if !matches!(schema, SnapshotSchema::PreOrigin | SnapshotSchema::PreScale) => {
                return Err(corrupt("Missing snapshot map origin".into()));
            }
            None => MapOrigin::from_legacy(options, &sim.map()).map_err(&corrupt)?,
        };
        let scale = origin.validate_options(options).map_err(&corrupt)?;
        if self._header.version == PRE_SCALE_VERSION && scale != PopulationScale::REALISTIC {
            return Err(corrupt(
                "pre-SCALE snapshot must use Realistic population".into(),
            ));
        }
        if matches!(
            origin.constructor,
            MapConstructor::AuthoredFlat | MapConstructor::AuthoredTown
        ) && sim.map().environment().size() != (options.terrain_size, options.terrain_size)
        {
            return Err(corrupt(
                "Snapshot terrain extent does not match the map origin".into(),
            ));
        }
        sim.resources.insert(origin);
        sim.read::<Replay>()
            .validate_population_scale(scale)
            .map_err(|error| corrupt(error.to_string()))?;
        if sim.read::<Replay>().enabled
            && *sim.read::<souls::events::FireScenarioRules>() != Default::default()
        {
            return Err(corrupt(
                "Recorded city contains fire scenario overrides".into(),
            ));
        }
        {
            let tram = sim.read::<transit::TramTransit>();
            let mut has_trams = !tram.is_empty();
            for vehicle in sim.world.vehicles.values() {
                if matches!(vehicle.vehicle.kind, transportation::VehicleKind::Tram) {
                    has_trams = true;
                } else if vehicle.it.has_tram_mode() {
                    return Err(corrupt("Invalid saved tram itinerary mode".into()));
                }
            }
            if has_trams {
                if !transportation::tram_grant::tram_snapshot_motion_allowed() {
                    return Err(corrupt("Tram service is disabled".into()));
                }
            }
            if (has_trams || sim.map().has_tram_tracks())
                && !transportation::tram_grant::tram_motion_fixture_only()
            {
                transit::validate_tram_service_snapshot(&sim).map_err(&corrupt)?;
            }
            if has_trams {
                let map = sim.map();
                let mut grid = sim.write::<transportation::TransportGrid>();
                if !tram.grants.validate(
                    &map,
                    &sim.world,
                    &grid,
                    transit::elapsed_ticks(&sim.resources).0,
                ) {
                    return Err(corrupt("Invalid tram junction reservations".into()));
                }
                grid.restore_tram_bodies(&sim.world, &map, &tram.grants);
            }
        }
        validate_loaded_prototypes(&sim).map_err(&corrupt)?;
        sim.read::<service_demand::ServiceDemand>()
            .observe_map(&sim);
        sim.map_mut().restore_prototype_indexes();
        if has_households {
            souls::demography::validate_households(&sim).map_err(&corrupt)?;
        }
        sim.write::<JobTiers>()
            .restore_staged(&sim)
            .map_err(|error| corrupt(format!("Could not decode resource job_tiers: {error}")))?;
        let rebuilt_jobs = sim.read::<JobTiers>().is_tiered_checkpoint();
        if rebuilt_jobs {
            jobtiers::rebuild_after_load(&sim);
        }
        crate::souls::demolition::restore_remnants(&mut sim)
            .map_err(|reason| corrupt(reason.into()))?;
        crate::souls::events::restore_incidents(&sim, !has_incidents)
            .map_err(|reason| corrupt(reason.into()))?;
        if matches!(
            schema,
            SnapshotSchema::PreTram | SnapshotSchema::PrePassenger
        ) {
            services::fire::migrate_legacy_staffing(&mut sim);
        }
        services::restore_services(&sim).map_err(|reason| corrupt(reason.into()))?;
        sim.read::<economy::cargo::FreightTrace>()
            .validate_ownership(
                &sim.read::<economy::cargo::CargoBook>(),
                &sim.world,
                &sim.read::<souls::lifecycle::ClosureSweeps>(),
            )
            .map_err(|message| corrupt(message.into()))?;
        sim.write::<economy::cargo::FreightTrace>()
            .restore_export_space(
                &sim.read::<economy::cargo::CargoBook>(),
                &sim.world,
                &sim.read::<souls::lifecycle::ClosureSweeps>(),
            )
            .map_err(|message| corrupt(message.into()))?;
        let measured_rail = sim.read::<economy::cargo::FreightTrace>().measured_rail;
        transportation::train::restore_train_occupancy(&mut sim, measured_rail)
            .map_err(|reason| corrupt(reason.into()))?;
        crate::map::validate_loaded_land(&sim).map_err(&corrupt)?;
        sim.map()
            .validate_junction_policy_land()
            .map_err(|reason| {
                corrupt(format!("Invalid junction policy land effect: {reason:?}"))
            })?;
        crate::map_dynamic::reconcile_roundabout_snapshot(&mut sim);
        let elapsed = transit::elapsed_ticks(&sim.resources).0;
        sim.write::<crate::transportation::junction_admission::JunctionAdmission>()
            .validate_loaded(
                &sim.map(),
                sim.world(),
                &sim.read::<crate::transportation::TransportGrid>(),
                elapsed,
            )
            .map_err(|reason| corrupt(reason.to_owned()))?;
        sim.map_mut().migrated_roundabout_paths.clear();
        sim.write::<transit::Transit>().rebuild_berth_index();
        let mut parking_work = sim
            .read::<crate::transportation::DrivewayTraffic>()
            .properties
            .load_work_pool(&sim.map());
        sim.read::<crate::transportation::DrivewayTraffic>()
            .properties
            .restore_surface_footprints(&mut sim.map_mut(), &mut parking_work)
            .map_err(|reason| corrupt(reason.to_owned()))?;
        sim.write::<crate::transportation::DrivewayTraffic>()
            .properties
            .restore(
                &sim.map(),
                sim.world(),
                &sim.read::<crate::transportation::TransportGrid>(),
                &mut sim.write::<ParkingManagement>(),
                &mut parking_work,
            )
            .map_err(|reason| corrupt(reason.into_owned()))?;
        sim.read::<crate::transportation::DrivewayTraffic>()
            .properties
            .restore_surface_geometry(&mut sim.map_mut(), &mut parking_work)
            .map_err(|reason| corrupt(reason.to_owned()))?;
        sim.read::<crate::transportation::DrivewayTraffic>()
            .validate_loaded(
                &sim.map(),
                sim.world(),
                &sim.read::<crate::transportation::TransportGrid>(),
                elapsed,
            )
            .map_err(|reason| corrupt(reason.to_owned()))?;
        transit::validate_rail_snapshot(&sim).map_err(|reason| corrupt(reason.into()))?;
        transit::validate_journey_snapshot(&sim).map_err(|reason| corrupt(reason.into()))?;
        if let Some(bytes) = self
            .res
            .get(map_dynamic::PendingPassengerDepartures::RESOURCE)
        {
            let departures: map_dynamic::PendingPassengerDepartures =
                Bincode::decode(bytes).map_err(|error| corrupt(error.to_string()))?;
            departures
                .restore(&mut sim)
                .map_err(|reason| corrupt(reason.into()))?;
        } else if has_passengers {
            map_dynamic::PendingPassengerDepartures::restore_legacy(&mut sim);
        }

        sim.write::<ParkingManagement>()
            .validate_bays(
                &sim.map(),
                sim.world(),
                &sim.read::<map_dynamic::BuildingInfos>(),
                elapsed,
            )
            .map_err(|reason| corrupt(reason.to_owned()))?;
        sim.write::<economy::cargo::CargoBook>()
            .restore_legacy_parking(sim.world(), &sim.map(), &sim.read::<ParkingManagement>());
        if sim
            .map()
            .lane_scoring_pilot()
            .and_then(crate::map::LaneScoringPilot::sampled_at)
            .is_some_and(|sampled| sampled > elapsed)
        {
            return Err(corrupt(
                "Lane scoring sample is ahead of the simulation".into(),
            ));
        }
        sim.map_mut()
            .rebuild_land_frontage()
            .map_err(|reason| corrupt(format!("Invalid land frontage: {reason:?}")))?;
        crate::souls::lifecycle::restore_company_departures(&mut sim);
        sim.write::<ParkingManagement>()
            .restore_vehicle_claims(&sim.world);
        sim.world.reconcile_derived("after resource decode");
        {
            let (world, resources) = sim.world_res();
            crate::economy::warm_walking_components(world, resources);
        }
        let has_tiered_jobs = sim.read::<JobTiers>().is_tiered_checkpoint();
        // A continuation was indexed above; nothing between changes its inputs.
        if has_tiered_jobs && !rebuilt_jobs {
            economy::jobtiers::rebuild_after_load(&sim);
        }
        if sim.read::<souls::demography::Demography>().is_active() {
            // Restore vacancy eligibility before a saved placement search resumes.
            sim.write::<map_dynamic::BuildingInfos>()
                .rebuild_vacant_home_search(
                    &sim.map(),
                    &sim.read::<souls::residence::Residences>(),
                );
        }

        // The map rebuilds above move the route-search counters. Searches that
        // start after the load must record the values the saved city had. The
        // counters only ever grow, so nothing may have cached a result under a
        // revision from the rebuild window.
        debug_assert!(
            sim.read::<ParkingManagement>().reroute_failures.is_empty()
                && sim
                    .read::<transportation::TransportGrid>()
                    .traversal_index_is_cold(),
            "route-search caches were filled during the load"
        );
        // `Router` drive checks are per-entity and not serialized, so they start empty.
        if let Some((topology, policy)) = sim
            .write::<transportation::DrivewayTraffic>()
            .loaded_revision
            .take()
        {
            let mut map = sim.map_mut();
            map.walking_topology_generation = topology;
            map.driving_policy_generation = policy;
        }

        log::info!(
            "took {}s to deserialize in total",
            t.elapsed().as_secs_f32()
        );

        Ok(sim)
    }
}

fn validate_loaded_prototypes(sim: &Simulation) -> Result<(), String> {
    use crate::souls::residence::Residences;
    let demand = sim.read::<service_demand::ServiceDemand>();
    let mut sites = demand.restored_sites();
    for (id, building) in sim.map().buildings() {
        if !building_kind_prototype_exists(building.kind) {
            return Err(format!(
                "building {id:?} requires missing prototype {:?}",
                building.kind
            ));
        }
        if let Some(home) = building.development().and_then(|site| site.home) {
            require_prototype(home)?;
        }
        sites.push(building);
    }
    sites.finish();
    for home in sim.read::<Residences>().by_building.values() {
        require_prototype(home.prototype)?;
    }
    for company in sim.world.companies.values() {
        require_prototype(company.comp.proto)?;
    }
    for station in sim.world.freight_stations.values() {
        require_prototype(station.f.proto)?;
    }
    for wagon in sim.world.wagons.values() {
        require_prototype(wagon.wagon.rolling_stock)?;
    }
    Ok(())
}

fn require_prototype<I>(id: I) -> Result<(), String>
where
    I: prototypes::PrototypeID,
    I::Prototype: prototypes::ConcretePrototype,
{
    prototypes::try_prototype(id)
        .map(|_| ())
        .ok_or_else(|| format!("missing prototype {id:?}"))
}

fn building_kind_prototype_exists(kind: BuildingKind) -> bool {
    match kind {
        BuildingKind::GoodsCompany(id) => prototypes::try_prototype(id).is_some(),
        BuildingKind::RailFreightStation(id) => prototypes::try_prototype(id).is_some(),
        _ => true,
    }
}

// The rail links share junctions by project index so they can be built before merging.
const START_COMMANDS: &str = r#"
[
  [0, {"MapMakeMultipleConnections": [
    [
      {"pos": [4343.2334, 6262.846, 0.0], "kind": "Ground"},
      {"pos": [4222.163, 6318.7007, 0.0], "kind": "Ground"},
      {"pos": [2024.0668, 147.33333, 0.0], "kind": {"Intersection": {"idx": 2, "version": 1}}},
      {"pos": [2831.1282, 2172.9182, 0.0], "kind": "Ground"},
      {"pos": [4098.609, 4876.7466, 0.0], "kind": "Ground"},
      {"pos": [4180.8335, 5765.297, 0.0], "kind": "Ground"},
      {"pos": [4312.9233, 5982.129, 0.0], "kind": "Ground"},
      {"pos": [4418.4004, 6150.2427, 0.0], "kind": "Ground"},
      {"pos": [4080.5332, 6242.0093, 0.0], "kind": "Ground"},
      {"pos": [4134.9575, 5988.7896, 0.0], "kind": "Ground"}
    ],
    [
      [0, 1, null, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}],
      [2, 3, 4972985476040057325, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": [["Rail", 9.0]]}],
      [3, 4, 5005986054842354977, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": [["Rail", 9.0]]}],
      [4, 5, 5008381821963615703, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": [["Rail", 9.0]]}],
      [5, 6, 5009042048632353377, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}],
      [6, 7, 5010742073997638941, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}],
      [7, 0, 5010861869225921041, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}],
      [1, 8, 5008055507530249597, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}],
      [8, 9, 5007338222221478024, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}],
      [9, 5, 5008608536108168175, {"lanes_forward": [["Rail", 9.0]], "lanes_backward": []}]
    ]
  ]}],
  [0, {"MapBuildSpecialBuilding": {"pos": {"corners": [5010057980197058898, 5010739497017993874, 5009490559183158337, 5008809038067256064]}, "kind": {"RailFreightStation": 9010703082962909221}, "gen": {"NoWalkway": {"door_pos": 0}}, "zone": null}}],
  [0, {"AddTrain": {"dist": 150.0, "n_wagons": 7, "lane": {"idx": 3, "version": 1}}}]
]
"#;

#[cfg(test)]
mod p4_fix_ac_tests {
    use super::*;

    #[test]
    fn p8_w2_current_snapshot_requires_passenger_resources() {
        let ctx = crate::tests::TestCtx::new_fast();
        for name in [
            "passenger_journey_stats",
            "passenger_rail",
            "passenger_rail_refresh",
        ] {
            let mut res = ctx.g.snapshot_resources(true, usize::MAX).unwrap();
            assert!(res.remove(name).is_some());
            let bytes = Bincode::encode(&SimulationSer {
                header: SaveHeader::current(),
                world: ctx.g.world(),
                res,
            })
            .unwrap();
            let error = Bincode::decode::<Simulation>(&bytes)
                .err()
                .expect("missing resource accepted");
            assert!(error.to_string().contains(name), "{error}");
        }
    }

    fn save_root() -> std::path::PathBuf {
        let root = std::env::temp_dir().join(format!(
            "egr-p4-fix-ac-{}-{:032x}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&root).unwrap();
        root
    }

    #[cfg(unix)]
    #[test]
    fn p4_fix_final_legacy_snapshot_rejects_symlinks() {
        let root = save_root();
        let name = root.join("world");
        for extension in ["zip", "bc"] {
            let path = name.with_extension(extension);
            let target = root.join("target");
            fs::write(&target, b"bad snapshot").unwrap();
            std::os::unix::fs::symlink(&target, &path).unwrap();
            let error = Simulation::load_from_disk(name.to_str().unwrap())
                .err()
                .expect("legacy snapshot resolved a symlink");
            assert!(matches!(error, SaveLoadError::Io(_)), "{error}");
            fs::remove_file(path).unwrap();
        }
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn p9b_1a_uncommissioned_retrofit_rejects_without_a_mutation() {
        let mut city = crate::tests::TestCtx::new_fast();
        city.build_roads(&[geom::vec3(65., 115., 0.), geom::vec3(325., 115., 0.)]);
        let site = city.build_house_near(geom::vec2(120., 90.));
        let anchor = {
            let map = city.g.map();
            let road = map.get(site).unwrap().connected_road.unwrap();
            map.pick_curb(road, map::RoadSide::Right, 9500).unwrap()
        };
        let request = |quote| WorldCommand::MapRetrofitServiceAccess {
            site,
            anchor,
            quote,
        };
        let before = city.g.hashes();
        for quote in [0, u64::MAX] {
            let commands = world_command::WorldCommands {
                commands: vec![request(quote)],
            };
            let bytes = Bincode::encode(&commands).unwrap();
            let received: world_command::WorldCommands = Bincode::decode(&bytes).unwrap();
            let command = &received.commands[0];
            assert_eq!(
                command.validate_and_price(&city.g),
                Err(Rejection::ServiceAccess(
                    crate::services::access::AccessError::MissingStation
                ))
            );
            city.g.apply_commands([command]);
            assert_eq!(city.g.hashes(), before);
        }
    }

    #[test]
    fn p9b_1a_fix_bounded_decoding_of_save_headers_checks_payload_registry() {
        let city = crate::tests::TestCtx::new_fast();
        let registry = prototypes::prototypes();
        let mut bytes = Bincode::encode(&RegistrySlotSnapshotHeader {
            slot: SlotSnapshotHeader {
                magic: REGISTRY_SLOT_MAGIC,
                version: VERSION.to_owned(),
                revision: SnapshotRevision::new(1),
            },
            registry: registry.fire_fingerprint(),
        })
        .unwrap();
        Bincode::encode_writer(&city.g, &mut bytes).unwrap();
        assert!(matches!(
            Simulation::decode_snapshot(&bytes),
            Err(SaveLoadError::PrototypeRegistry)
        ));
    }

    #[test]
    fn p9b_1a_fix_retrofit_checks_live_quote_before_applying_a_mixed_batch() {
        use crate::economy::Government;
        use crate::map::road_edit::{
            preview_road_edit, road_edit_stamp, RoadEditPreview, RoadEditRequest, RoadUpgrade,
        };
        use crate::map::{BuildingKind, LanePatternBuilder};
        use crate::services::fire::commissioned_apron;
        use crate::world_command::WorldCommands;
        use geom::{vec2, Vec2, OBB};
        use prototypes::{BuildingGen, GoodsCompanyID};

        let (mut city, original) = crate::tests::p9_fire::fire_station_on_parking_loop();
        let road = city.g.map().get(original).unwrap().connected_road.unwrap();
        let site = city
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(vec2(338.0, 127.0), Vec2::Y, 20.0, 20.0),
                BuildingKind::GoodsCompany(GoodsCompanyID::new("fire-station")),
                BuildingGen::NoWalkway {
                    door_pos: vec2(0.0, -9.0),
                },
                None,
                Some(road),
            )
            .unwrap();
        city.g
            .write::<crate::map_dynamic::BuildingInfos>()
            .insert(site);
        let stale = WorldCommand::quote_service_access(&city.g, site).unwrap();
        assert!(stale.validate_and_price(&city.g).is_ok());

        let mut budget = PrepareBudget::for_preview(map::MAX_WATER_BATCH_WORK);
        let expected = road_edit_stamp(&city.g, road, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(LanePatternBuilder::new().speed_limit(13.).build());
        let request = RoadEditRequest::Upgrade {
            road,
            expected,
            change: change.clone(),
        };
        let RoadEditPreview::Upgrade(upgrade) =
            preview_road_edit(&city.g, &request, &mut budget).unwrap()
        else {
            unreachable!()
        };
        city.g.apply_commands([&WorldCommand::MapUpgradeRoad {
            road,
            expected,
            change,
            quote: upgrade.quote,
        }]);
        assert_eq!(city.g.read::<CommandOutcomes>().accepted, [0]);

        let live = WorldCommand::quote_service_access(&city.g, site).unwrap();
        let cost = live.validate_and_price(&city.g).unwrap();
        let WorldCommand::MapRetrofitServiceAccess { anchor, quote, .. } = live else {
            unreachable!()
        };
        let malformed = WorldCommand::MapRetrofitServiceAccess {
            site,
            anchor,
            quote: quote ^ 1,
        };
        let now = *city.g.read::<GameTime>();
        let tax = WorldCommand::SetTaxRate {
            zone: map::ZoneKind::Residential,
            rate_permille: 91,
        };
        let other_tax = WorldCommand::SetTaxRate {
            zone: map::ZoneKind::Commercial,
            rate_permille: 93,
        };
        let baseline = Bincode::encode(&city.g).unwrap();
        let mut control = Simulation::decode_snapshot(&baseline).unwrap();
        control.apply_commands([&tax, &other_tax]);
        for request in [stale, malformed] {
            assert_eq!(
                request.validate_and_price(&city.g),
                Err(Rejection::StaleFireApronQuote)
            );
            let commands = WorldCommands {
                commands: vec![tax.clone(), other_tax.clone(), request],
            };
            // Multiplayer decodes this batch using CompressedBincode before admission.
            let received: WorldCommands = CompressedBincode::decode_limited(
                &CompressedBincode::encode(&commands).unwrap(),
                512 * 1024,
            )
            .unwrap();
            city.g.apply_commands(&received.commands);
            assert_eq!(city.g.read::<CommandOutcomes>().accepted, [0, 1]);
            assert_eq!(city.g.hashes(), control.hashes());

            let mut replayed = Simulation::decode_snapshot(&baseline).unwrap();
            let mut loader = SimulationReplayLoader::checkpoint_playback(
                now.tick,
                SnapshotRevision::new(9),
                0,
                [(0, false, commands.commands.as_slice())],
            )
            .unwrap();
            assert!(loader.advance_tick(&mut replayed, &mut Simulation::schedule()));
            assert_eq!(replayed.hashes(), control.hashes());
        }
        let balance = city.g.read::<Government>().money;
        city.g.apply_commands([&live]);
        assert_eq!(city.g.read::<CommandOutcomes>().accepted, [0]);
        assert!(commissioned_apron(&city.g, site).is_some());
        assert_eq!(city.g.read::<Government>().money, balance - cost);
    }

    #[test]
    fn p9b_1a_legacy_registry_projections_are_frozen() {
        crate::tests::init_test_simulation();
        let registry = prototypes::prototypes();
        assert_eq!(registry.pre_fire_fingerprint(), STOCK_PRE_FIRE_REGISTRY);
        assert_eq!(registry.pre_parking_fingerprint(), 0x7011_07b2_01b7_7429);
        assert_eq!(registry.pathpark_fingerprint(), 0xf8f8_19b2_cb99_cf48);
        assert_eq!(registry.fire_fingerprint(), 0x4eae_9d92_7f82_4d13);
        assert_ne!(registry.fingerprint(), registry.fire_fingerprint());
    }

    #[test]
    fn p9b_1a_legacy_profiles_reject_new_resources() {
        crate::tests::init_test_simulation();
        let frozen = include_bytes!("tests/fixtures/p9b-v0141-moving.bc");
        // INT-C1 D1: the released ladder wins — every 0.14.x profile routes to
        // PrePassenger exactly as v0.15.1 does; the dev-era V0141/PrePatch splits
        // are gone. A legacy profile still refuses the new service resources.
        for version in ["0.14.1", "0.14.0"] {
            let legacy_snapshot = || {
                let mut snapshot: SimulationDeser = Bincode::decode(frozen).unwrap();
                snapshot._header.version = version.into();
                for name in NEW_SERVICE_RESOURCES {
                    snapshot.res.remove(name);
                }
                snapshot.res.insert(
                    "replay".into(),
                    format!(
                        r#"{{"version":"{version}+commands.7","enabled":false,"commands":[]}}"#
                    )
                    .into_bytes(),
                );
                snapshot
            };
            let snapshot = legacy_snapshot();
            assert!(
                snapshot
                    .schema()
                    .is_ok_and(|actual| actual == SnapshotSchema::PrePassenger),
                "{version} routes to PrePassenger"
            );
            snapshot
                .into_sim()
                .unwrap_or_else(|error| panic!("{version}: {error}"));
            for name in NEW_SERVICE_RESOURCES {
                let mut snapshot = legacy_snapshot();
                snapshot.res.insert(name.into(), vec![0]);
                assert!(
                    matches!(
                        snapshot.into_sim(),
                        Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains(name)
                    ),
                    "{version} {name}"
                );
            }
        }
    }

    #[test]
    fn p9b_1a_rejects_malformed_new_resource_lengths() {
        let city = crate::tests::TestCtx::new_fast();
        let encoded = Bincode::encode(&city.g).unwrap();
        let huge = 1u64 << 40;
        let demand_with_huge_map = Bincode::encode(&(
            None::<Tick>,
            0u64,
            None::<map::BuildingID>,
            None::<service_demand::Visit>,
            huge,
        ))
        .unwrap();
        for (name, payload) in [
            ("service_demand", demand_with_huge_map),
            ("fleet_garbage", Bincode::encode(&huge).unwrap()),
            ("fleet_health", Bincode::encode(&huge).unwrap()),
            ("fleet_police", Bincode::encode(&huge).unwrap()),
        ] {
            let mut snapshot: SimulationDeser = Bincode::decode(&encoded).unwrap();
            snapshot.res.insert(name.into(), payload);
            assert!(
                matches!(
                    snapshot.into_sim(),
                    Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains(name)
                ),
                "{name}"
            );
        }
    }

    #[test]
    fn p9b_1a_requires_each_current_service_resource() {
        let city = crate::tests::TestCtx::new_fast();
        let bytes = Bincode::encode(&city.g).unwrap();
        for name in [
            "closure_sweeps",
            "service_demand",
            "fleet_garbage",
            "fleet_health",
            "fleet_police",
        ] {
            let mut snapshot: SimulationDeser = Bincode::decode(&bytes).unwrap();
            snapshot.res.remove(name);
            assert!(
                matches!(
                    snapshot.into_sim(),
                    Err(SaveLoadError::Corrupt { reason, .. }) if reason.contains(name)
                ),
                "{name}"
            );
        }
    }

    #[test]
    fn p9b_1a_preserves_the_plain_snapshot_path_above_256_mib() {
        crate::tests::init_test_simulation();
        let frozen = include_bytes!("tests/fixtures/p9b-v0141-moving.bc");
        let (version, world, mut resources): (String, World, BTreeMap<String, Vec<u8>>) =
            Bincode::decode(frozen).unwrap();
        resources.remove("closure_sweeps");
        // Valid unknown resources survive the outer decoder. Make a sparse file
        // so the test spends its time on the load path and allocates no padding.
        const PAYLOAD: u64 = 257 * 1024 * 1024;
        let root = save_root();
        let path = root.join("large.bc");
        let mut output = io::BufWriter::new(fs::File::create(path).unwrap());
        Bincode::encode_writer(&(version, world, resources.len() + 1), &mut output).unwrap();
        for (name, bytes) in resources {
            Bincode::encode_writer(&(name, bytes.len()), &mut output).unwrap();
            output.write_all(&bytes).unwrap();
        }
        Bincode::encode_writer(&("fixture_padding", PAYLOAD), &mut output).unwrap();
        let prefix = output.stream_position().unwrap();
        output
            .into_inner()
            .unwrap()
            .set_len(prefix + PAYLOAD)
            .unwrap();
        let loaded = Simulation::load_from_slot(&root, &SlotId::new("large").unwrap());
        fs::remove_dir_all(&root).unwrap();
        assert!(loaded.is_ok(), "{:?}", loaded.err());
    }

    #[test]
    fn p9b_1a_v0141_embedded_recording_is_discarded() {
        crate::tests::init_test_simulation();
        let frozen = include_bytes!("tests/fixtures/p9b-v0141-moving.bc");
        let mut snapshot: SimulationDeser = Bincode::decode(frozen).unwrap();
        let registry: u64 = Bincode::decode(&snapshot.res["prototype_registry"]).unwrap();
        snapshot.res.remove("closure_sweeps");
        snapshot.res.insert("replay".into(), format!(
            r#"{{"version":"0.14.1+commands.7","registry":{registry},"enabled":true,"commands":[[1,{{"ObsoleteCommand":[]}}]]}}"#
        ).into_bytes());
        let city = snapshot.into_sim().unwrap();
        assert!(city.read::<Replay>().obsolete_recording_discarded());
    }

    #[test]
    fn p4_fix_final_inflate_reports_size_limit() {
        let bytes = CompressedBincode::encode(&vec![0u8; 256 * 1024 * 1024]).unwrap();
        let root = save_root();
        let zip = root.join("world.zip");
        fs::write(&zip, bytes).unwrap();
        let result = Simulation::load_from_disk(root.join("world").to_str().unwrap());
        fs::remove_dir_all(root).unwrap();
        let error = result.err().expect("oversize snapshot was accepted");
        assert!(
            matches!(error, SaveLoadError::SnapshotTooLarge { .. }),
            "{error}"
        );
    }

    #[test]
    fn p4_fix_ac_discovery_reads_header_even_if_zlib_trailer_is_missing() {
        let root = save_root();
        let path = root.join("city.zip");
        let revision = SnapshotRevision::new(42);
        let header = SlotSnapshotHeader {
            magic: SLOT_SNAPSHOT_MAGIC,
            version: VERSION.to_owned(),
            revision,
        };
        let mut compressed = CompressedBincode::encode(&(header, vec![0u8; 1024 * 1024])).unwrap();
        compressed.truncate(compressed.len() - 4);
        fs::write(&path, compressed).unwrap();
        let header = Simulation::read_slot_snapshot_header(&path, SnapshotKind::Zip);
        fs::remove_dir_all(root).unwrap();
        assert_eq!(header.unwrap().revision, Some(revision));
    }

    #[test]
    fn p4_fix_ac_debug_replay_recovers_without_a_usable_snapshot() {
        let root = save_root();
        let slot = SlotId::legacy();
        let paths = saveload::slot_paths(&root, &slot).unwrap();
        drop(crate::tests::TestCtx::new());
        let mut replay = Replay::default();
        replay.registry = Some(prototypes::prototypes().fingerprint());
        fs::write(&paths.replay, ReplayJson::encode(&replay).unwrap()).unwrap();
        fs::write(&paths.zip, b"corrupt snapshot").unwrap();
        let recovered = Simulation::load_replay_from_slot(&root, &slot);
        assert!(recovered.is_ok(), "{:?}", recovered.err());
        let path_name = root.join(slot.as_str());
        assert!(Simulation::load_replay_from_disk(path_name.to_str().unwrap()).is_some());

        let revision = SnapshotRevision::new(42);
        let write_snapshot = |version: &str| {
            let header = RegistrySlotSnapshotHeader {
                slot: SlotSnapshotHeader {
                    magic: REGISTRY_SLOT_MAGIC,
                    version: version.to_owned(),
                    revision,
                },
                registry: prototypes::prototypes().fingerprint(),
            };
            fs::write(&paths.zip, CompressedBincode::encode(&header).unwrap()).unwrap();
        };
        write_snapshot("0.0.0");
        assert!(Simulation::load_replay_from_slot(&root, &slot).is_ok());
        fs::write(
            &paths.replay,
            ReplayJson::encode_sidecar(&replay, revision).unwrap(),
        )
        .unwrap();
        assert!(Simulation::load_replay_from_slot(&root, &slot).is_err());

        write_snapshot(VERSION);
        assert!(Simulation::load_replay_from_slot(&root, &slot).is_ok());
        fs::remove_dir_all(root).unwrap();
    }
}

#[cfg(test)]
#[test]
fn af2_opening_balance_matches_starter_infrastructure_ledger() {
    use crate::economy::{Budget, BudgetCategory, Government};
    use prototypes::Money;

    drop(crate::tests::TestCtx::new());
    let options = NewGameOptions {
        preset: MapPreset::Flat,
        starting_money_bucks: 150_000,
        ..Default::default()
    };
    let city = Simulation::new_game(&options).unwrap();
    let budget = city.read::<Budget>();
    let treasury = city.read::<Government>().money;
    let spent = i128::from(Money::new_bucks(i64::from(options.starting_money_bucks)).inner())
        - i128::from(treasury.inner());
    assert!(spent > 0);
    assert_eq!(budget.total(BudgetCategory::Construction), 0);
    assert_eq!(
        budget.days()[&0].get(&BudgetCategory::StarterInfrastructure),
        Some(&-spent)
    );
}
