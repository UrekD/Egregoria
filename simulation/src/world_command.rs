use crate::map::building_parking::{
    spend_parking_work, GarageKind, ParkingLayout, ParkingRebase, SurfaceLotDraft,
};
use crate::map::districts::{
    validate_district_color, validate_district_name, validate_district_paint_area,
    validate_district_policy, DCell, DistrictID, DistrictMeter, Districts, Policy,
    PreparedDistrictEdit, MAX_DISTRICT_NAME_BYTES, PAINT_WIRE_DESCRIPTORS,
};
use std::collections::{BTreeMap, BTreeSet};
use std::io::{self, Write};
use std::ops::Range;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

use common::saveload::{Bincode, Encoder};
use prototypes::{try_prototype, Money, RollingStockID, Tick};
use serde::{Deserialize, Serialize};

use geom::{vec3, AABB, Polygon, Vec2, Vec3, OBB};
use prototypes::BuildingGen;
use prototypes::GameTime;
use WorldCommand::*;

#[cfg(test)]
thread_local! {
    static TEST_TRAM_COMMANDS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[cfg(test)]
pub(crate) fn with_tram_commands_fixture<T>(f: impl FnOnce() -> T) -> T {
    struct Reset(bool);
    impl Drop for Reset {
        fn drop(&mut self) {
            TEST_TRAM_COMMANDS.set(self.0);
        }
    }
    let _reset = Reset(TEST_TRAM_COMMANDS.replace(true));
    f()
}

use crate::economy::cargo::{
    CargoBook, DepotRestock, Endpoint, FreightTerminalPolicy, WarehousePolicy,
};
use crate::economy::progression::{can_build, BuildCapability, ProgressionState};
use crate::economy::{Budget, BudgetCategory, Government};
use crate::map::procgen::{load_parismap, load_testfield};
use crate::map::road_edit::{
    prepare_junction_edit, prepare_upgrade, EditReceipt, JunctionEditReceipt, JunctionEditStamp,
    PreparedJunctionEdit, PreparedRoadEdit, RoadEditStamp, RoadQuote, RoadUpgrade,
};
use crate::map::{
    Building, BuildingID, BuildingKind, ConnectionError, Density, Environment, IntersectionID,
    JunctionRuleError, JunctionRules, LandDenial, LandTileId, LaneID, LaneKind, LanePattern,
    LanePatternBuilder, LightPolicy, LotID, LotLayout, Map, MapProject, PathEndpoint,
    PreparedEffects, ProjectKind, RoadID, TerraformKind, TilePurchased, TurnPolicy, WaterEdit,
    WaterEditError, WaterEditOutcome, WaterTopologyWork, Zone, ZoneGrid, ZoneKind, ZonePaintError,
    UpdateType, MAX_WATER_BATCH_WORK,
};
use crate::map_dynamic::{transit, BuildingInfos, LineID, ParkingManagement, StopID};
use crate::multiplayer::chat::Message;
use crate::multiplayer::MultiplayerState;
use crate::services::access::{
    check_apron, AccessBudget, AccessError, FireApronPreview, APRON_WORK,
};
use crate::services::fire::{is_fire_station, prepare_new_apron, prepare_retrofit, FireApronQuote};
use crate::souls::demolition::{
    prepare_demolition, start_demolition, DemolitionQuote, DemolitionReceipt,
};
use crate::souls::residence;
use crate::souls::service_dispatch::{commission, commissioned_apron, relocate_station};
use crate::transportation::testing_vehicles::RandomVehicles;
use crate::transportation::train::{spawn_train, RailWagonKind};
use crate::transportation::{spawn_parked_vehicle_with_spot, unpark, VehicleKind};
use crate::utils::rand_provider::RandProvider;
use crate::{
    CompanyID, MapConstructor, MapOrigin, MapPreset, Replay, Simulation, SimulationOptions, SoulID,
};

pub(crate) const MAX_TILED_COMMANDS: usize = 256;
pub(crate) const MAX_WIRE_COMMANDS: usize = 65_536;
use crate::map_dynamic::transit::{RailPlatformSpec, RailSchedule, MAX_PASSENGER_STOCK};

const MAX_WAGONS: usize = 256;
const MAX_LINE_STOPS: usize = 30;
const MAX_ZONE_VERTICES: usize = 256;
/// How far from the origin a road command may reach: the largest map, and the margin the
/// building index keeps beyond it. Anything further is refused before it is measured.
const MAX_ROAD_COORD: f32 = 512.0 * crate::NewGameOptions::MAX_TERRAIN_CHUNKS as f32 + 1_500.0;
const MIN_ROAD_COORD: f32 = -1_500.0;

/// A runtime-only predicate run on the simulation owner immediately before
/// the indexed command is recorded or applied.
#[derive(Clone, Copy)]
pub struct CommandGuard<'a> {
    pub index: usize,
    pub check: &'a dyn Fn(&Simulation, &WorldCommand) -> bool,
}

// The native and headless replay drivers share the same operation envelope.
pub const REPLAY_WORK_LIMIT: usize = 32_768;

pub fn fits_replay_batch(commands: &[(Tick, WorldCommand)]) -> bool {
    const REPLAY_COMMANDS: usize = 16_384;
    const REPLAY_BYTES: usize = 4 * 1024 * 1024;

    struct LimitedWriter(usize);
    impl Write for LimitedWriter {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0 = self.0.checked_sub(data.len()).ok_or(io::ErrorKind::InvalidData)?;
            Ok(data.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    commands.len() <= REPLAY_COMMANDS
        && command_preparation_fits(
            commands.iter().map(|(_, command)| command),
            REPLAY_WORK_LIMIT,
            true,
        )
        && Bincode::encode_writer(&commands, LimitedWriter(REPLAY_BYTES)).is_ok()
}

/// The shared admission decision for map imports. Both the live driver and
/// the replay driver consult this before choosing an execution path, so a
/// rejected import cannot change the Undo outcome between them: a rejected
/// import stays on the inline path where construction history is recorded.
pub fn import_admission(map: &Map, commands: &[WorldCommand]) -> Option<Rejection> {
    commands
        .iter()
        .find_map(|command| match command {
            MapLoadParis | MapLoadTestField { .. } => command.validate(map).err(),
            _ => None,
        })
}

/// The shared staging decision for map imports, used by both the live and
/// the replay driver: a group stages on a copy of the world only when its
/// first command is the map import (exactly one import in the group) and
/// the group's preparation work stays inside the replay work limit. Any
/// other group — a plain edit, or an import trailing other commands —
/// always runs inline, so the two drivers never diverge on the same batch.
/// Whether a staged import may publish is decided by [import_admission]
/// against the readable map — never blind — and a rejected import stays on
/// the inline path where construction history is recorded.
pub fn staged_map_import(commands: &[WorldCommand]) -> bool {
    staged_map_import_group(commands.iter())
}

/// The shared staging decision in replay-operation form; see
/// [staged_map_import].
pub fn stages_map_import_as_background(commands: &[(Tick, WorldCommand)]) -> bool {
    staged_map_import_group(commands.iter().map(|(_, command)| command))
}

fn staged_map_import_group<'a>(commands: impl Iterator<Item = &'a WorldCommand>) -> bool {
    let collected: Vec<&WorldCommand> = commands.collect();
    let mut imports = 0;
    let mut commands_before_import = false;
    for command in collected.iter().copied() {
        match command {
            WorldCommand::MapLoadParis => {
                if commands_before_import || imports > 0 {
                    return false;
                }
                imports += 1;
            }
            WorldCommand::MapLoadTestField { size, .. } => {
                if commands_before_import || imports > 0 || *size > 100 {
                    return false;
                }
                imports += 1;
            }
            // A group may carry non-map commands after the import (economy
            // edits and the like); anything before the import keeps the
            // group inline so the staged copy cannot diverge from the live
            // city.
            _ => commands_before_import = true,
        }
    }
    imports == 1 && command_preparation_fits(collected.iter().copied(), REPLAY_WORK_LIMIT, true)
}

// Include generated objects and indexed outcomes as well as the command itself.
pub fn command_preparation_fits<'a>(
    commands: impl Iterator<Item = &'a WorldCommand>,
    limit: usize,
    replay: bool,
) -> bool {
    let mut remaining = limit;
    for command in commands {
        use WorldCommand::*;
        let expanded = match command {
            // An Init in a playback batch is rejected without bootstrapping.
            Init(_) if !replay => return false,
            SpawnRandomCars { n_cars } if replay || *n_cars <= 512 => *n_cars,
            AddTrain { n_wagons, .. } if replay || *n_wagons <= 128 => *n_wagons as usize,
            SpawnTrain { wagons, .. } if replay || wagons.len() <= 128 => wagons.len(),
            SpawnRandomCars { .. } | AddTrain { .. } | SpawnTrain { .. } => return false,
            MapLoadParis => 11_348 + 17_958,
            MapLoadTestField { size, .. } => {
                let size = *size as usize;
                size.saturating_mul(size.saturating_add(size.saturating_sub(1).saturating_mul(2)))
            }
            MapMakeConnection { pat, .. } | MapReplaceConnection { pat, .. } => pat.lanes().count(),
            MapMakeMultipleConnections(projects, links) => {
                if projects.len().saturating_add(links.len()) > remaining {
                    return false;
                }
                links.iter().fold(projects.len(), |work, (_, _, _, pat)| {
                    work.saturating_add(2).saturating_add(pat.lanes().count())
                })
            }
            Terraform { radius, .. } => ((radius / 100.0).powi(2) as usize).min(400),
            ZonePaint { area, .. } => {
                // Cells are 8 m square. Charge for the footprint and cap the
                // cost of shapes that the map will reject before applying.
                ((area.axis()[0].mag() * area.axis()[1].mag() / 256.0) as usize).min(625)
            }
            UpdateZone { zone, .. }
            | MapBuildSpecialBuilding {
                zone: Some(zone), ..
            } => zone.poly.0.len(),
            TransitCreateLine { stops } | TransitEditLine { stops, .. } => stops.len(),
            // These can scan or rebuild a significant part of the existing map.
            SetLotLayout(_) | EditWater(_) => 1_024,
            _ => 0,
        };
        let Some(left) = remaining.checked_sub(expanded.saturating_add(1)) else {
            return false;
        };
        remaining = left;
    }
    true
}
fn in_road_domain(point: Vec2) -> bool {
    point.is_finite()
        && (MIN_ROAD_COORD..=MAX_ROAD_COORD).contains(&point.x)
        && (MIN_ROAD_COORD..=MAX_ROAD_COORD).contains(&point.y)
}

#[derive(Clone, Default, Serialize, Deserialize)]
#[serde(transparent)]
pub struct WorldCommands {
    #[serde(deserialize_with = "bounded_frame_wire")]
    pub(crate) commands: Vec<WorldCommand>,
}

// Legacy construction DTOs retain their separate descriptor capacity.
fn bounded_batch_wire<'de, D, T>(deserializer: D) -> Result<Vec<T>, D::Error>
where
    D: serde::Deserializer<'de>,
    T: Deserialize<'de>,
{
    bounded_command_vec::<_, _, MAX_WIRE_COMMANDS>(deserializer)
}

pub(crate) fn bounded_command_vec<'de, D, T, const LIMIT: usize>(
    deserializer: D,
) -> Result<Vec<T>, D::Error>
where
    D: serde::Deserializer<'de>,
    T: Deserialize<'de>,
{
    use serde::de::{DeserializeSeed, Error, SeqAccess, Visitor};
    struct RejectExtra;
    impl<'de> DeserializeSeed<'de> for RejectExtra {
        type Value = ();

        fn deserialize<D: serde::Deserializer<'de>>(self, _: D) -> Result<(), D::Error> {
            Err(D::Error::custom("command sequence exceeds its limit"))
        }
    }
    struct Bounded<T, const LIMIT: usize>(std::marker::PhantomData<T>);
    impl<'de, T: Deserialize<'de>, const LIMIT: usize> Visitor<'de> for Bounded<T, LIMIT> {
        type Value = Vec<T>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "a sequence with at most {LIMIT} entries")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            let hint = input.size_hint().unwrap_or(0);
            if hint > LIMIT {
                return Err(A::Error::invalid_length(hint, &self));
            }
            let mut entries = Vec::with_capacity(hint.min(256));
            while entries.len() < LIMIT {
                let Some(entry) = input.next_element()? else {
                    return Ok(entries);
                };
                entries.push(entry);
            }
            input.next_element_seed(RejectExtra)?;
            Ok(entries)
        }
    }
    deserializer.deserialize_seq(Bounded::<T, LIMIT>(std::marker::PhantomData))
}

fn bounded_command_string<'de, D: serde::Deserializer<'de>, const LIMIT: usize>(
    deserializer: D,
) -> Result<String, D::Error> {
    use serde::de::{Error, Visitor};

    struct Bounded<const LIMIT: usize>;
    impl<'de, const LIMIT: usize> Visitor<'de> for Bounded<LIMIT> {
        type Value = String;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "a string with at most {LIMIT} bytes")
        }

        fn visit_str<E: Error>(self, value: &str) -> Result<String, E> {
            if value.len() > LIMIT {
                return Err(E::invalid_length(value.len(), &self));
            }
            Ok(value.to_owned())
        }
    }

    deserializer.deserialize_str(Bounded::<LIMIT>)
}

fn bounded_frame_wire<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Vec<WorldCommand>, D::Error> {
    use serde::de::{DeserializeSeed, Error, SeqAccess, Visitor};

    struct Frame;
    impl<'de> Visitor<'de> for Frame {
        type Value = Vec<WorldCommand>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("a command frame within the wire descriptor budget")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut input: A) -> Result<Self::Value, A::Error> {
            if let Some(count) = input
                .size_hint()
                .filter(|&count| count > MAX_TILED_COMMANDS)
            {
                return Err(A::Error::invalid_length(count, &self));
            }
            let mut commands = Vec::new();
            let mut remaining = MAX_WATER_BATCH_WORK;
            while commands.len() < MAX_TILED_COMMANDS && remaining > 0 {
                let Some(command): Option<WorldCommand> = input.next_element()? else {
                    return Ok(commands);
                };
                if matches!(
                    command,
                    ConstructionCheckpoint { .. } | UndoConstruction | RedoConstruction
                ) {
                    return Err(A::Error::custom(
                        "construction history is local to the player session",
                    ));
                }
                if let Err(reason) = command.validate_district_wire() {
                    return Err(A::Error::custom(format_args!(
                        "invalid district edit: {reason:?}"
                    )));
                }
                remaining = remaining
                    .checked_sub(command.wire_descriptors())
                    .ok_or_else(|| {
                        A::Error::custom("command frame exceeds its descriptor budget")
                    })?;
                commands.push(command);
            }
            struct Extra;
            impl<'de> DeserializeSeed<'de> for Extra {
                type Value = ();

                fn deserialize<D: serde::Deserializer<'de>>(self, _: D) -> Result<(), D::Error> {
                    Err(D::Error::custom(
                        "command frame exceeds its descriptor budget",
                    ))
                }
            }
            input.next_element_seed(Extra)?;
            Ok(commands)
        }
    }
    deserializer.deserialize_seq(Frame)
}

// Match the serialized Zone fields while bounding the polygon in command input.
#[derive(Deserialize)]
#[serde(rename = "Zone")]
struct CommandZone {
    #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_ZONE_VERTICES>")]
    poly: Vec<Vec2>,
    area: f32,
    #[serde(default = "Zone::default_fill_direction")]
    filldir: Vec2,
}

impl CommandZone {
    fn decode<'de, D: serde::Deserializer<'de>>(deserializer: D) -> Result<Zone, D::Error> {
        Self::deserialize(deserializer).map(Self::into_zone)
    }

    fn decode_optional<'de, D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> Result<Option<Zone>, D::Error> {
        Option::<Self>::deserialize(deserializer).map(|zone| zone.map(Self::into_zone))
    }

    fn into_zone(self) -> Zone {
        Zone {
            poly: Polygon(self.poly),
            area: self.area,
            filldir: self.filldir,
        }
    }
}

// Keep the variant names, order, and fields shared by the live and replay decoders.
macro_rules! define_world_command {
    (
        $(#[$attr:meta])*
        $vis:vis enum $name:ident;
        zone = $zone:literal,
        optional_zone = $optional_zone:literal,
    ) => {
        $(#[$attr])*
        $vis enum $name {
            Init(Box<SimulationOptions>),
            MapRemoveIntersection(IntersectionID),
            MapRemoveRoad(RoadID),
            MapRemoveBuilding(BuildingID),
            MapBuildHouse(LotID),
            Terraform {
                kind: TerraformKind,
                center: Vec2,
                radius: f32,
                amount: f32,
                level: f32,                  // only for flatten
                slope: Option<(Vec3, Vec3)>, // start and end of slope
            },
            SendMessage {
                message: Message,
            },
            SpawnRandomCars {
                n_cars: usize,
            },
            AddTrain {
                dist: f32,
                n_wagons: u32,
                lane: LaneID,
            },
            SpawnTrain {
                #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_WAGONS>")]
                wagons: Vec<RollingStockID>,
                lane: LaneID,
                dist: f32,
            },
            MapMakeConnection {
                from: MapProject,
                to: MapProject,
                inter: Option<Vec2>,
                pat: LanePattern,
            }, // todo: allow lane pattern builder
            MapMakeMultipleConnections(
                #[serde(deserialize_with = "bounded_batch_wire")] Vec<MapProject>,
                #[serde(deserialize_with = "bounded_batch_wire")]
                Vec<(usize, usize, Option<Vec2>, LanePattern)>,
            ),
            MapUpdateIntersectionPolicy {
                inter: IntersectionID,
                turn: TurnPolicy,
                light: LightPolicy,
            },
            MapBuildSpecialBuilding {
                pos: OBB,
                kind: BuildingKind,
                gen: BuildingGen,
                #[serde(default, deserialize_with = $optional_zone)]
                zone: Option<Zone>,
                #[serde(default)]
                connected_road: Option<RoadID>,
            },
            MapLoadParis,
            MapLoadTestField {
                pos: Vec2,
                size: u32,
                spacing: f32,
            },
            UpdateZone {
                building: BuildingID,
                #[serde(deserialize_with = $zone)]
                zone: Zone,
            },
            SetGameTime(GameTime),
            ZonePaint {
                area: OBB,
                kind: Option<ZoneKind>,
                density: Density,
            },
            SetTaxRate {
                zone: ZoneKind,
                rate_permille: u16,
            },
            TransitAddStop {
                pos: Vec3,
                dir: Vec2,
            },
            TransitRemoveStop {
                stop: StopID,
            },
            TransitCreateLine {
                #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_LINE_STOPS>")]
                stops: Vec<StopID>,
            },
            TransitEditLine {
                line: LineID,
                #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_LINE_STOPS>")]
                stops: Vec<StopID>,
            },
            TransitRemoveLine {
                line: LineID,
            },
            TransitSetVehicles {
                line: LineID,
                n: u8,
            },
            TransitSetFare {
                line: LineID,
                fare: Money,
            },
            SetWarehousePolicy {
                building: BuildingID,
                policy: WarehousePolicy,
            },
            /// Sizes new lots and regenerates the empty lots along every frontage road.
            SetLotLayout(LotLayout),
            EditWater(WaterEdit),
            BuyTile {
                tile: LandTileId,
            },
            MapUpgradeRoad {
                road: RoadID,
                expected: RoadEditStamp,
                change: RoadUpgrade,
                quote: RoadQuote,
            },
            MapSetJunctionRules {
                junction: IntersectionID,
                expected: JunctionEditStamp,
                rules: JunctionRules,
                quote: RoadQuote,
            },
            SetFreightTerminalPolicy {
                terminal: Endpoint,
                expected_policy_revision: u64,
                policy: FreightTerminalPolicy,
            },
            SetWarehouseRestock {
                depot: Endpoint,
                expected_revision: u64,
                limits: DepotRestock,
            },
            MapStartDemolition {
                site: BuildingID,
                quote: DemolitionQuote,
            },
            MapRetrofitFireApron {
                site: BuildingID,
                quote: FireApronQuote,
            },
            MapMakeWalkingPath {
                from: PathEndpoint,
                to: PathEndpoint,
                control: Option<[i32; 2]>,
            },
            MapPlaceParkingGarage { kind: GarageKind, entrance: crate::map::CurbAnchor },
            SetBuildingParkingOpen { building: BuildingID, open: bool },
            MapPlaceParkingLot { draft: SurfaceLotDraft, quote: u64 },
            TransitAddRailPlatform {
                platform: RailPlatformSpec,
            },
            TransitCreateRailLine {
                #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_LINE_STOPS>")]
                calls: Vec<StopID>,
                #[serde(deserialize_with = "bounded_command_vec::<_, _, MAX_PASSENGER_STOCK>")]
                consist: Vec<RollingStockID>,
                schedule: RailSchedule,
            },
            TransitSetRailSchedule {
                line: LineID,
                expected_pattern: u64,
                schedule: RailSchedule,
            },
            MapForceParkingLot { draft: SurfaceLotDraft, quote: u64 },
            MapConvertRoundabout {
                inter: IntersectionID,
                turn: TurnPolicy,
                light: LightPolicy,
                force: bool,
                quote: Option<u64>,
            },
            ConstructionCheckpoint { reset: bool },
            UndoConstruction,
            RedoConstruction,
            MoveBuilding { building: BuildingID, destination: BuildingMove },
            /// Bulldoze one prop of a building's lot: `model` is the manifest name of the
            /// building's model and `name` the full empty name (`prop_<kind>_NN`).
            RemoveProp { building: BuildingID, model: String, name: String },
            /// Bring back every prop removed from a building's lot.
            RestoreProps { building: BuildingID },
            TransitAddTramStop { pos: Vec3, dir: Vec3 },
            MapRetrofitServiceAccess {
                site: BuildingID,
                anchor: crate::map::CurbAnchor,
                quote: u64,
            },
            DistrictCreate {
                #[serde(deserialize_with = "bounded_command_string::<_, MAX_DISTRICT_NAME_BYTES>")]
                name: String,
                color: u8,
            },
            DistrictPaint {
                area: OBB,
                district: Option<DistrictID>,
            },
            DistrictSetPolicy {
                id: DistrictID,
                policy: Policy,
            },
            DistrictEdit {
                id: DistrictID,
                #[serde(deserialize_with = "bounded_command_string::<_, MAX_DISTRICT_NAME_BYTES>")]
                name: String,
                color: u8,
            },
            DistrictRemove {
                id: DistrictID,
            },
            /// Player placement with a quoted, exact growable clearance.
            MapReplaceConnection {
                from: MapProject,
                to: MapProject,
                inter: Option<Vec2>,
                pat: LanePattern,
                quote: Option<u64>,
            },
        }
    };
}

define_world_command! {
    #[derive(Debug, Clone, Serialize, Deserialize)]
    pub enum WorldCommand;
    zone = "CommandZone::decode",
    optional_zone = "CommandZone::decode_optional",
}

define_world_command! {
    #[derive(Deserialize)]
    #[serde(remote = "WorldCommand")]
    pub(crate) enum ReplayCommandDto;
    zone = "Deserialize::deserialize",
    optional_zone = "Deserialize::deserialize",
}

pub(crate) struct ReplayWorldCommand;

impl ReplayWorldCommand {
    pub(crate) fn deserialize<'de, D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> Result<WorldCommand, D::Error> {
        let command = ReplayCommandDto::deserialize(deserializer)?;
        if let Err(reason) = command.validate_district_wire() {
            return Err(serde::de::Error::custom(format_args!(
                "invalid district edit: {reason:?}"
            )));
        }
        Ok(command)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rejection {
    MissingReference,
    InvalidConnection,
    WaterConnection(ConnectionError),
    InvalidBatchIndex,
    InvalidBuilding,
    InvalidZone,
    InvalidTaxRate,
    UnsupportedDensity { kind: ZoneKind, density: Density },
    UnsupportedTax(ZoneKind),
    InvalidTrain,
    InvalidTerraform,
    TooManyRandomCars,
    CostOverflow,
    InsufficientFunds,
    MutationFailed,
    TransitNotImplemented,
    UnexpectedInit,
    InvalidInitOptions,
    Locked { milestone: u8 },
    InvalidWarehouse,
    InvalidFreightTerminal,
    InvalidFreightPolicy,
    StaleFreightPolicy,
    OccupiedTrack,
    WaterEditFailed,
    WetFootprint,
    TileLocked,
    WaterWorkLimit,
    WaterConfigured,
    WaterTerrainConflict,
    WaterServiceSite(crate::map::WaterSiteError),
    LandDenied(LandDenial),
    LandSetup(crate::map::LandSetupError),
    TileUnavailable,
    TileAlreadyOwned,
    TileNotAdjacent,
    InvalidCommandEncoding,
    BuildingOverlap,
    ProtectedPlacementBuilding,
    RoadOverlap,
    FootpathAttached,
    MixedUseUnavailable,
    InvalidRoadPattern,
    RoadWorkLimit,
    StaleRoadEdit,
    StaleRoadQuote,
    RoadTopologyUnavailable,
    InvalidJunctionRules(JunctionRuleError),
    BusyConflict,
    LegacyBuildingRemoval,
    StaleDemolitionQuote,
    DemolitionWorkLimit,
    FireAccess(AccessError),
    StaleFireApronQuote,
    ParkingLotAccess,
    ParkingEntranceTooClose,
    ParkingLotSite(crate::map::building_parking::LotFault),
    NoConstructionHistory,
    ConstructionChanged,
    ConstructionSiteInUse,
    ConstructionTrafficInUse,
    ConstructionHistoryLimit,
    ConstructionStepRequiresSeparateBatch,
    BuildingCannotMove,
    ModeMismatch,
    TramCurve,
    TramClearance,
    TramCrossing,
    TramJunctionComplexity,
    TramJunctionPolicy,
    TramOccupied,
    RailTramConflict,
    RoundaboutTrackConflict,
    CurbEditUnsupported,
    TransitWorkLimit,
    ServiceAccess(AccessError),
    UnknownDistrict,
    DistrictRemoving,
    BadDistrictName,
    BadDistrictColor,
    DistrictPolicyOutOfRange,
    PolicyNotActive,
    DistrictIdExhausted,
    DistrictWorkLimit,
    DistrictCellUnowned(DCell),
    DistrictOutOfMap(DCell),
    DemolitionInProgress,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum BuildingMove {
    Site {
        center: Vec2,
        facing: Vec2,
        frontage: Option<RoadID>,
    },
    Garage {
        entrance: crate::map::CurbAnchor,
    },
}

impl From<LandDenial> for Rejection {
    fn from(reason: LandDenial) -> Self {
        Self::LandDenied(reason)
    }
}

impl From<ZonePaintError> for Rejection {
    fn from(error: ZonePaintError) -> Self {
        match error {
            ZonePaintError::InvalidArea => Self::InvalidZone,
            ZonePaintError::UnsupportedDensity { kind, density } => {
                Self::UnsupportedDensity { kind, density }
            }
            ZonePaintError::TileLocked(_) => Self::TileLocked,
            ZonePaintError::WetFootprint => Self::WetFootprint,
        }
    }
}

impl Rejection {
    fn water_error(error: &WaterEditError) -> Self {
        match error {
            WaterEditError::Limit => Self::WaterWorkLimit,
            WaterEditError::LandDenied(reason) => Self::LandDenied(*reason),
            WaterEditError::OccupiedFootprint { .. } => Self::WetFootprint,
            _ => Self::WaterEditFailed,
        }
    }

    pub(crate) fn water_connection_error(error: ConnectionError) -> Self {
        match error {
            ConnectionError::WorkLimit => Self::WaterWorkLimit,
            ConnectionError::LandDenied(reason) => Self::LandDenied(reason),
            ConnectionError::InvalidEndpoint => Self::InvalidConnection,
            ConnectionError::OccupiedServiceAccess => Self::BusyConflict,
            ConnectionError::InvalidTramPattern => Self::InvalidRoadPattern,
            ConnectionError::TramCurve => Self::TramCurve,
            ConnectionError::TramClearance => Self::TramClearance,
            ConnectionError::TramCrossing => Self::TramCrossing,
            ConnectionError::TramJunctionComplexity => Self::TramJunctionComplexity,
            ConnectionError::TramJunctionPolicy => Self::TramJunctionPolicy,
            ConnectionError::RailTramConflict => Self::RailTramConflict,
            ConnectionError::TransitWorkLimit => Self::TransitWorkLimit,
            other => Self::WaterConnection(other),
        }
    }
}

pub struct PrepareBudget {
    guard_terraform: bool,
    reject_surface: bool,
    pub(crate) shared_topology: bool,
    preview_topology: bool,
    preview_siting: Option<crate::map::WaterSitingProof>,
    pub(crate) authored_connections: bool,
    demolition_preparations: u8,
    remaining: usize,
    district: DistrictMeter,
    pub(crate) track_district_strokes: bool,
    pub(crate) stroke: Option<Box<crate::construction_history::Entry>>,
}

impl PrepareBudget {
    pub fn for_preview(work_units: usize) -> Self {
        Self {
            guard_terraform: false,
            reject_surface: false,
            shared_topology: false,
            preview_topology: false,
            preview_siting: None,
            authored_connections: false,
            demolition_preparations: 32,
            remaining: work_units.min(MAX_WATER_BATCH_WORK),
            district: DistrictMeter::default(),
            track_district_strokes: false,
            stroke: None,
        }
    }

    pub(crate) fn spend_road_work(&mut self, work: usize) -> Result<(), Rejection> {
        crate::map::spend_water_work(&mut self.remaining, work)
            .map_err(|_| Rejection::RoadWorkLimit)
    }

    pub(crate) fn road_work_remaining(&mut self) -> &mut usize {
        &mut self.remaining
    }

    pub(crate) fn new(commands: &[&WorldCommand], environment: &Environment) -> Self {
        let guard_terraform = environment.has_water_configuration()
            || commands.iter().any(|command| {
                matches!(
                    command,
                    EditWater(
                        WaterEdit::SetSeaLevel { level_dm: Some(_) }
                            | WaterEdit::CarveRiver { .. }
                            | WaterEdit::FillLake { .. }
                    )
                )
            });
        let mut batch = Self {
            guard_terraform,
            reject_surface: false,
            shared_topology: commands
                .iter()
                .any(|command| command.shares_topology_work()),
            preview_topology: false,
            preview_siting: None,
            authored_connections: false,
            demolition_preparations: 32,
            remaining: MAX_WATER_BATCH_WORK,
            district: DistrictMeter::default(),
            track_district_strokes: false,
            stroke: None,
        };
        if !guard_terraform || commands.len() < 2 {
            return batch;
        }

        let initial_sea = environment.sea_level_dm();
        let mut possibly_configured_sea = initial_sea.is_some();
        let mut sea_level_may_change = false;
        let mut sea_rebuilds = 0;
        let mut reserved = 0usize;
        for command in commands {
            let work = match command {
                EditWater(WaterEdit::SetSeaLevel { level_dm }) => {
                    if !sea_level_may_change && *level_dm == initial_sea {
                        continue;
                    }
                    sea_level_may_change = true;
                    possibly_configured_sea |= level_dm.is_some();
                    sea_rebuilds += 1;
                    // A full rebuild may also re-evaluate every river's sea contacts.
                    MAX_WATER_BATCH_WORK
                }
                EditWater(edit) => {
                    sea_rebuilds += usize::from(possibly_configured_sea);
                    if possibly_configured_sea {
                        MAX_WATER_BATCH_WORK
                    } else {
                        dry_water_edit_reservation(edit)
                    }
                }
                Terraform { kind, radius, .. } => {
                    sea_rebuilds += usize::from(possibly_configured_sea);
                    if possibly_configured_sea || *kind == TerraformKind::Erode {
                        MAX_WATER_BATCH_WORK
                    } else {
                        let side = (radius.clamp(0.0, 2_000.0) / 256.0).ceil() as usize + 2;
                        side * side * 1024 * 18
                    }
                }
                _ => continue,
            };
            reserved = reserved.saturating_add(work);
            if sea_rebuilds > 1 || reserved > MAX_WATER_BATCH_WORK {
                batch.reject_surface = true;
                break;
            }
        }
        batch
    }
}

fn dry_water_edit_reservation(edit: &WaterEdit) -> usize {
    // The per-tile allowance covers base writes, contact checks and both river
    // banks at a contact, even beside an existing river at the vertex cap.
    const PER_TILE: usize = 2_100;
    let cells = |min: Vec2, max: Vec2| {
        let side = ((max - min) / 16.0).max(Vec2::ZERO);
        let count = |length: f32| (length.ceil() as usize).saturating_add(2);
        count(side.x).saturating_mul(count(side.y))
    };
    let (vertices, coverage, tests) = match edit {
        WaterEdit::CarveRiver {
            polyline, width_m, ..
        } => {
            let radius = Vec2::splat(width_m.clamp(32.0, 512.0) * 0.5 + 16.0);
            let span = polyline.points().windows(2).fold(0usize, |total, segment| {
                total.saturating_add(cells(
                    segment[0].min(segment[1]) - radius,
                    segment[0].max(segment[1]) + radius,
                ))
            });
            (polyline.points().len(), span, span.saturating_mul(2))
        }
        WaterEdit::FillLake { basin, .. } => {
            let mut min = basin.points()[0];
            let mut max = min;
            for &point in basin.points() {
                min = min.min(point);
                max = max.max(point);
            }
            let coverage = cells(min, max);
            (
                basin.points().len(),
                coverage,
                coverage.saturating_mul(basin.points().len()),
            )
        }
        _ => return MAX_WATER_BATCH_WORK,
    };
    (vertices * vertices)
        .saturating_add(coverage.min(crate::map::MAX_FRESHWATER_CANDIDATES) * PER_TILE)
        .saturating_add(tests)
        .min(MAX_WATER_BATCH_WORK)
}

#[derive(Clone, Debug, Default)]
pub struct PlacementClearance {
    pub buildings: BTreeSet<BuildingID>,
    /// Houses that stay but lose the driveway the new road runs over.
    pub driveways: BTreeSet<BuildingID>,
    pub vacant_lots: BTreeSet<LotID>,
    pub trees: Vec<Vec2>,
    pub parked_cars: BTreeSet<crate::VehicleID>,
    pub moving_cars: BTreeSet<crate::VehicleID>,
    pub cost: Money,
}

#[derive(Clone, Debug)]
pub struct SurfaceLotPlacementPreview {
    pub quote: u64,
    pub cost: Money,
    pub clearance: PlacementClearance,
}

#[derive(Clone, Debug)]
pub struct ActionPreview {
    pub cost: Money,
    pub road: Option<crate::map::RoadPreview>,
    pub road_cost: Option<crate::economy::RoadConstructionCost>,
    pub junction_placement: Option<crate::map::JunctionPlacementPreview>,
    pub paint: Option<crate::map::EligiblePaintCells>,
    pub water: Option<crate::map::WaterEditPreview>,
    pub fire_apron: Option<Box<FireApronPreview>>,
    pub clearance: PlacementClearance,
    pub roundabout_quote: Option<u64>,
    pub replacement_quote: Option<u64>,
}

impl ActionPreview {
    fn priced(cost: Money) -> Self {
        Self {
            cost,
            road: None,
            road_cost: None,
            junction_placement: None,
            paint: None,
            water: None,
            fire_apron: None,
            clearance: PlacementClearance::default(),
            roundabout_quote: None,
            replacement_quote: None,
        }
    }
}

/// Parking entrances follow the roads a new connection splits, retrims or merges.
pub(crate) fn reanchor_parking(sim: &mut Simulation, rebase: Option<ParkingRebase>) {
    let Some(rebase) = rebase else {
        return;
    };
    let (world, resources) = sim.world_res();
    let occupied = resources
        .write::<crate::transportation::DrivewayTraffic>()
        .properties
        .reanchor(
            &mut resources.write::<Map>(),
            rebase,
            &mut resources.write::<ParkingManagement>(),
            world,
            &mut resources.write::<crate::transportation::TransportGrid>(),
        );
    for id in occupied {
        crate::transportation::evacuate_site_parking(sim, id);
        sim.write::<crate::transportation::DrivewayTraffic>()
            .properties
            .retire(
                &mut sim.map_mut(),
                id,
                &mut sim.write::<ParkingManagement>(),
            );
    }
}

/// A command stages its parking-sensitive edits on one map copy. After a refused edit,
/// the next candidate starts from the live map and pays for a new copy. The accepted
/// rebase is kept until the live edits finish.
#[derive(Default)]
struct ParkingStage {
    twin: Option<Map>,
    reach: BTreeSet<RoadID>,
    rebase: Option<ParkingRebase>,
    cleared: BTreeSet<BuildingID>,
    close_private: bool,
}

impl ParkingStage {
    fn accept(&mut self, reach: BTreeSet<RoadID>, rebase: Option<ParkingRebase>) {
        self.reach.extend(reach);
        if rebase.is_some() {
            self.rebase = rebase;
        }
    }

    /// The live map did not take what the copy took.
    fn diverged(&mut self) {
        self.twin = None;
    }

    /// Returns the rebase to install if the live edit succeeds. No copy is needed
    /// until a candidate reaches parking. Once made, the copy follows later edits.
    fn stage<T>(
        &mut self,
        sim: &Simulation,
        live: &Map,
        reach: &BTreeSet<RoadID>,
        remaining: &mut usize,
        edit: impl FnOnce(&mut Map, &mut usize) -> Result<T, Rejection>,
    ) -> Result<Option<(T, ParkingRebase)>, Rejection> {
        let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
        if traffic.properties.is_empty() {
            return Ok(None);
        }
        // Earlier live edits have not rebased their entrances yet. Charge for scanning
        // their reach even when the new edit reaches no entrance.
        spend_parking_work(remaining, self.reach.len().saturating_add(reach.len()))?;
        let all: BTreeSet<_> = self.reach.union(reach).copied().collect();
        if self.twin.is_none() && !traffic.properties.touches_roads(&all) {
            return Ok(None);
        }
        let mut twin = if let Some(twin) = self.twin.take() {
            twin
        } else {
            spend_parking_work(remaining, live.stage_cost())?;
            live.clone()
        };
        let made = edit(&mut twin, remaining)?;
        let rebase = traffic.properties.prepare_rebase(
            &mut twin,
            &all,
            &sim.read::<ParkingManagement>(),
            &self.cleared,
            self.close_private,
            remaining,
        )?;
        self.twin = Some(twin);
        Ok(Some((made, rebase)))
    }
}

/// Stages a single edit using the work left after its geometry was prepared. With
/// `driveways` the edit closes those, and any other private driveway it leaves no curb for.
pub(crate) fn stage_single(
    sim: &Simulation,
    remaining: &mut usize,
    mut cleared: BTreeSet<BuildingID>,
    driveways: Option<&BTreeSet<BuildingID>>,
    reach: impl FnOnce(&Map, &mut usize) -> Result<BTreeSet<RoadID>, WaterEditError>,
    edit: impl FnOnce(&mut Map, &mut usize) -> Result<(), Rejection>,
) -> Result<Option<ParkingRebase>, Rejection> {
    if sim
        .read::<crate::transportation::DrivewayTraffic>()
        .properties
        .is_empty()
    {
        return Ok(None);
    }
    let map = sim.map();
    let reach = reach(&map, remaining).map_err(|_| Rejection::RoadWorkLimit)?;
    cleared.extend(driveways.into_iter().flatten());
    let mut stage = ParkingStage {
        cleared,
        close_private: driveways.is_some(),
        ..Default::default()
    };
    let mut rebase = stage
        .stage(sim, &map, &reach, remaining, edit)?
        .map(|((), rebase)| rebase);
    if let Some(driveways) = driveways.filter(|driveways| !driveways.is_empty()) {
        rebase
            .get_or_insert_with(ParkingRebase::default)
            .close(driveways.iter().copied());
    }
    Ok(rebase)
}

pub(crate) enum PreparedAction<'a> {
    Purchase(TilePurchased, crate::map::land_frontage::PreparedFrontage),
    Paint(crate::map::EligiblePaintCells),
    DistrictEdit(PreparedDistrictEdit),
    Connection {
        from: crate::map::ConnectionEndpoint,
        to: crate::map::ConnectionEndpoint,
        elbow: Option<Vec2>,
        pattern: &'a LanePattern,
        topology: Box<crate::map::PreparedTopologyEdit>,
        clearance: PlacementClearance,
        quote: Option<u64>,
        total: Money,
        replay_work: usize,
        cost: crate::economy::RoadConstructionCost,
    },
    WalkingPath {
        path: crate::map::PreparedWalkingPath,
        replay_work: usize,
        cost: crate::economy::RoadConstructionCost,
    },
    SpecialBuilding(crate::map::PreparedSpecialBuilding, Option<Box<FireApronPreview>>, Money),
    RetrofitFireApron(BuildingID, Box<FireApronPreview>, Money),
    RetrofitGarbageAccess(BuildingID, crate::garbage::GarbageAccess, Money),
    ParkingFacility {
        building: crate::map::PreparedSpecialBuilding,
        layout: ParkingLayout,
        cost: Money,
        surface: bool,
        force: bool,
        clearance: PlacementClearance,
        moves: BTreeMap<crate::VehicleID, geom::Transform>,
    },
    RoadEdit(PreparedRoadEdit),
    JunctionEdit(PreparedJunctionEdit),
    IntersectionPolicy(
        Box<crate::map::Intersection>,
        Option<crate::map::JunctionPlacementPreview>,
        PlacementClearance,
        Money,
        Option<(Polygon, u64, bool)>,
    ),
    Move {
        site: BuildingID,
        source: crate::map::PreparedBuildingRemoval,
        target: crate::map::PreparedSpecialBuilding,
        aprons: Option<Vec<FireApronPreview>>,
        parking: Option<ParkingLayout>,
        cost: Money,
    },
    Command(&'a WorldCommand, Money),
    Transit(&'a WorldCommand, transit::PreparedTransit, Money),
}

impl PreparedAction<'_> {
    fn commit(
        self,
        sim: &mut Simulation,
        construction: BudgetCategory,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        match self {
            Self::Purchase(purchase, frontage) => {
                sim.map_mut().buy_prepared_tile(purchase.tile);
                WorldCommand::charge_construction(sim, purchase.paid, BudgetCategory::LandPurchase);
                sim.map_mut().commit_land_frontage(frontage);
            }
            Self::Paint(cells) => {
                // Render-only: invalidate the yard plates under the painted cells.
                let chunks = crate::map::chunks_covering(cells.cells().iter().map(|&key| {
                    AABB::centered(
                        crate::map::zonegrid::cell_center(key),
                        Vec2::splat(crate::map::ZONE_CELL_SIZE),
                    )
                }));
                sim.zone_grid_mut().paint_prepared(cells);
                sim.map_mut()
                    .subscribers
                    .dispatch_chunks(UpdateType::Yard, chunks.into_iter());
            }
            Self::DistrictEdit(edit) => {
                if budget.track_district_strokes {
                    if let PreparedDistrictEdit::Paint(target, paint) = &edit {
                        let districts = sim.resources.read::<Districts>();
                        budget.stroke =
                            crate::construction_history::ConstructionHistory::prepare_stroke(
                                &districts, *target, paint,
                            );
                    }
                }
                WorldCommand::charge_construction(sim, edit.cost(), construction);
                edit.commit(&mut sim.write::<Districts>());
            }
            Self::Connection {
                from,
                to,
                elbow,
                pattern,
                topology,
                replay_work,
                clearance,
                quote,
                total,
                ..
            } => {
                let traffic = crate::map_dynamic::RoadEditTraffic::capture(
                    sim,
                    &sim.map(),
                    [from.project_kind(), to.project_kind()],
                );
                let rebase = stage_single(
                    sim,
                    &mut budget.remaining,
                    clearance.buildings.clone(),
                    quote.map(|_| &clearance.driveways),
                    |map, remaining| map.retrim_reach([from, to], remaining),
                    |twin, remaining| {
                        spend_parking_work(remaining, replay_work)?;
                        let topology = Some(topology.staged_on(twin));
                        twin.make_resolved_connection(from, to, elbow, pattern, topology, None)
                            .map_err(Rejection::water_connection_error)?;
                        for &id in &clearance.buildings {
                            twin.clear_prepared_building(id);
                        }
                        Ok(())
                    },
                )?;
                let outcome = sim
                    .map_mut()
                    .make_resolved_connection(from, to, elbow, pattern, Some(*topology), None)
                    .map_err(Rejection::water_connection_error)?;
                // All fallible road and parking checks have succeeded. Clearing
                // afterwards also prevents restoring a lot under the new deck.
                WorldCommand::clear_placement_sites(sim, &clearance.buildings, rebase.as_ref());
                let joints: BTreeSet<_> =
                    [outcome.src, outcome.dst].into_iter().flatten().collect();
                reanchor_parking(sim, rebase);
                traffic.reconcile(sim, &joints, false);
                if pattern.has_tram() {
                    debug_assert!(transit::revalidate_tram_stops_now(sim).is_ok());
                }
                WorldCommand::charge_construction(sim, total, construction);
            }
            Self::IntersectionPolicy(next, preview, clearance, cost, footprint) => {
                let junction = next.id;
                let rebase = if let Some(preview) = &preview {
                    stage_single(
                        sim,
                        &mut budget.remaining,
                        clearance.buildings.clone(),
                        footprint.as_ref().map(|_| &clearance.driveways),
                        |map, remaining| {
                            map.reach_around(
                                BTreeSet::from([junction]),
                                preview.topology.changed_roads.clone(),
                                remaining,
                            )
                        },
                        |twin, _| {
                            for &id in &clearance.buildings {
                                twin.clear_prepared_building(id);
                            }
                            if let Some((polygon, _, _)) = &footprint {
                                twin.clear_roundabout_site(polygon);
                            }
                            twin.commit_intersection_policy((*next).clone());
                            Ok(())
                        },
                    )?
                } else {
                    None
                };
                WorldCommand::clear_placement_sites(sim, &clearance.buildings, rebase.as_ref());
                // Cars from the cleared sites may stand on the roads that change next.
                let traffic = preview.as_ref().map(|_| {
                    crate::map_dynamic::RoadEditTraffic::capture(
                        sim,
                        &sim.map(),
                        [ProjectKind::Intersection(junction)],
                    )
                });
                let forced = footprint.as_ref().is_some_and(|(_, _, force)| *force);
                if let Some((polygon, _, _)) = footprint {
                    sim.map_mut().clear_roundabout_site(&polygon);
                }
                {
                    let mut map = sim.map_mut();
                    let joint = map.get(junction).expect("prepared junction exists");
                    if joint.turn_policy != next.turn_policy || joint.light_policy != next.light_policy {
                        map.commit_intersection_policy(*next);
                    }
                }
                if forced
                    && !(clearance.buildings.is_empty() && clearance.parked_cars.is_empty())
                {
                    sim.write::<CommandOutcomes>()
                        .record_irreversible_clearance();
                }
                reanchor_parking(sim, rebase);
                if let Some(traffic) = traffic {
                    traffic.reconcile(sim, &BTreeSet::from([junction]), false);
                }
                WorldCommand::charge_construction(sim, cost, construction);
            }
            Self::WalkingPath {
                path: prepared,
                replay_work,
                cost,
            } => {
                let rebase = stage_single(
                    sim,
                    &mut budget.remaining,
                    BTreeSet::new(),
                    None,
                    |map, remaining| prepared.reach(map, remaining),
                    |twin, remaining| {
                        spend_parking_work(remaining, replay_work)?;
                        twin.commit_walking_path(prepared.staged_on(twin))
                            .map(|_| ())
                            .map_err(Rejection::water_connection_error)
                    },
                )?;
                let traffic = crate::map_dynamic::RoadEditTraffic::capture(
                    sim,
                    &sim.map(),
                    prepared.affected_projects(),
                );
                let connected = sim
                    .map_mut()
                    .commit_walking_path(prepared)
                    .map_err(Rejection::water_connection_error)?;
                let road = connected.road;
                let joints: BTreeSet<_> = connected.junctions.into_iter().collect();
                reanchor_parking(sim, rebase);
                traffic.remap_split_targets(sim, &connected.split_lanes);
                traffic.reconcile(sim, &joints, false);
                sim.write::<crate::transportation::junction_admission::JunctionAdmission>()
                    .discard_removed_crossings(&sim.map());
                WorldCommand::charge_construction(sim, cost.total(), construction);
                let mut outcomes = sim.write::<CommandOutcomes>();
                let index = outcomes.command_ranges.len();
                outcomes.walking_paths.insert(index, Ok(road));
            }
            Self::SpecialBuilding(prepared, apron, cost) => {
                let id = sim.map_mut().commit_special_building(prepared);
                sim.write::<BuildingInfos>().insert(id);
                if let Some(apron) = apron {
                    commission(sim, id, *apron).expect("prepared frontage is still available");
                } else {
                    crate::services::garbage::commission_new(sim, id);
                    crate::souls::service_dispatch::commission_new_clinic(sim, id);
                }
                WorldCommand::charge_construction(sim, cost, construction);
            }
            Self::RetrofitFireApron(site, apron, cost) => {
                commission(sim, site, *apron)?;
                WorldCommand::charge_construction(sim, cost, construction);
            }
            Self::RetrofitGarbageAccess(site, aprons, cost) => {
                crate::services::garbage::commission(sim, site, aprons);
                WorldCommand::charge_construction(sim, cost, construction);
            }
            Self::ParkingFacility {
                mut building,
                layout,
                cost,
                surface,
                force,
                clearance,
                moves,
            } => {
                let irreversible = force
                    && (!clearance.buildings.is_empty()
                        || !clearance.parked_cars.is_empty()
                        || !moves.is_empty());
                if !moves.is_empty() {
                    for (id, pose) in moves {
                        crate::transportation::move_vehicle_to_lane(sim, id, pose);
                    }
                    sim.write::<crate::transportation::TransportGrid>()
                        .maintain_deterministic();
                }
                WorldCommand::clear_placement_sites(sim, &clearance.buildings, None);
                let id = {
                    let mut map = sim.map_mut();
                    if !clearance.buildings.is_empty() {
                        map.refresh_lot_clearance(&mut building);
                    }
                    map.commit_special_building(building)
                };
                sim.write::<BuildingInfos>().insert(id);
                let masked_bays = layout.masked_bays().iter().copied().collect();
                sim.write::<crate::transportation::DrivewayTraffic>()
                    .properties
                    .install(
                        id,
                        layout,
                        &mut sim.write::<crate::map_dynamic::ParkingManagement>(),
                    );
                let mut remaining = MAX_WATER_BATCH_WORK;
                crate::transportation::reanchor_curb_parking(
                    sim,
                    &masked_bays,
                    false,
                    &mut remaining,
                );
                WorldCommand::charge_construction(sim, cost, construction);
                let mut outcomes = sim.write::<CommandOutcomes>();
                if irreversible {
                    outcomes.record_irreversible_clearance();
                }
                let index = outcomes.command_ranges.len();
                if surface {
                    let lot = sim
                        .map()
                        .public_parking_lot(id)
                        .expect("new public lot identity");
                    outcomes.parking_lots.insert(index, Ok(lot));
                } else {
                    outcomes.parking_garages.insert(index, Ok(id));
                }
            }
            Self::RoadEdit(prepared) => {
                // H7: master's budgeted commit wins (map/road_edit.rs defines it); tram's
                // post-commit tram-lane revalidation is appended after it.
                let receipt = prepared.commit(sim, &mut budget.remaining)?;
                if sim.map().get(receipt.road).is_some_and(|road| {
                    road.lanes_iter().any(|(_, kind)| kind.is_tram())
                }) {
                    debug_assert!(transit::revalidate_tram_stops_now(sim).is_ok());
                }
                WorldCommand::charge_construction(sim, receipt.debit, construction);
                let mut outcomes = sim.write::<CommandOutcomes>();
                let index = outcomes.command_ranges.len();
                outcomes.road_edits.insert(index, Ok(receipt));
            }
            Self::JunctionEdit(prepared) => {
                let receipt = prepared.commit(sim)?;
                let mut outcomes = sim.write::<CommandOutcomes>();
                let index = outcomes.command_ranges.len();
                outcomes.junction_edits.insert(index, Ok(receipt));
            }
            Self::Move {
                site,
                source,
                target,
                aprons,
                parking,
                cost,
            } => {
                if let Some(aprons) = &aprons {
                    crate::souls::lifecycle::check_site_move(sim, site)?;
                    crate::services::fire::check_relocation(sim, site, aprons)?;
                }
                let id = sim.map_mut().commit_building_move(source, target);
                if let Some(aprons) = aprons {
                    relocate_station(sim, id, aprons);
                }
                if let Some(layout) = parking {
                    crate::souls::lifecycle::relocate_garage(sim, id, layout);
                }
                crate::souls::lifecycle::reanchor_moved_site(sim, id);
                WorldCommand::charge_construction(sim, cost, construction);
            }
            Self::Command(command, cost) => {
                command.apply_one(sim, construction, cost, None, budget)?
            }
            Self::Transit(command, prepared, cost) => {
                command.apply_one(sim, construction, cost, Some(prepared), budget)?
            }
        }
        Ok(())
    }
}

pub type LinkOutcome = (usize, Result<(), (&'static str, Rejection)>);

/// Final live roads for each indexed link, and resolved project junctions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectionBatchOutcome {
    pub links: Vec<Result<Vec<RoadID>, Rejection>>,
    pub projects: Vec<Option<IntersectionID>>,
}

struct CommandOutcomeRanges {
    rejections: Range<usize>,
    links: Range<usize>,
}

#[derive(Default)]
pub struct CommandOutcomes {
    /// Process-wide sequence of the most recent nonempty outer batch, including across world loads.
    pub sequence: u64,
    /// Rejections from the most recent nonempty batch, in command order.
    /// Leave this list intact while using indexed attribution. Use [Self::clear]
    /// to discard the batch's outcome details.
    pub last: Vec<(&'static str, Rejection)>,
    /// Input indices of commands that completed without any rejection.
    pub accepted: Vec<usize>,
    command_ranges: Vec<CommandOutcomeRanges>,
    links: Vec<LinkOutcome>,
    batch_in_progress: bool,
    batch_rejection: Option<Rejection>,
    irreversible_clearance: Option<usize>,
    expired_guards: Vec<usize>,
    connections: BTreeMap<usize, ConnectionBatchOutcome>,
    tile_purchases: BTreeMap<usize, Result<TilePurchased, Rejection>>,
    water_edits: BTreeMap<usize, Result<WaterEditOutcome, WaterEditError>>,
    road_edits: BTreeMap<usize, Result<EditReceipt, Rejection>>,
    junction_edits: BTreeMap<usize, Result<JunctionEditReceipt, Rejection>>,
    demolitions: BTreeMap<usize, Result<DemolitionReceipt, Rejection>>,
    walking_paths: BTreeMap<usize, Result<RoadID, Rejection>>,
    parking_garages: BTreeMap<usize, Result<BuildingID, Rejection>>,
    parking_lots: BTreeMap<usize, Result<crate::map::ParkingLotID, Rejection>>,
}

impl CommandOutcomes {
    pub(crate) fn reject_excess_purchase(&mut self, index: usize, reason: Rejection) {
        self.tile_purchases.insert(index, Err(reason));
    }

    pub(crate) fn reject_batch(&mut self, reason: Rejection) {
        self.batch_rejection = Some(reason);
    }

    pub fn batch_rejection(&self) -> Option<Rejection> {
        self.batch_rejection
    }

    pub fn expired_guards(&self) -> &[usize] {
        &self.expired_guards
    }

    pub(crate) fn expire_guard(&mut self, index: usize) {
        self.expired_guards.push(index);
        let start = self.command_start();
        self.last.push(("InfoViewGuard", Rejection::StaleRoadEdit));
        self.record_command(index, start);
    }

    pub fn batch_seq(&self) -> u64 {
        self.sequence
    }

    /// Rejections for the given input index in the most recent nonempty batch.
    /// Returns an empty slice for accepted commands and indices outside the batch.
    pub fn rejections_for(&self, index: usize) -> &[(&'static str, Rejection)] {
        self.command_ranges
            .get(index)
            .and_then(|ranges| self.last.get(ranges.rejections.clone()))
            .unwrap_or_default()
    }

    /// Results of the attempted links in a multi-connection command, in input order.
    /// Each entry carries its zero-based link index. A command-level rejection
    /// before link processing yields an empty slice.
    pub fn link_outcomes(&self, index: usize) -> &[LinkOutcome] {
        self.command_ranges
            .get(index)
            .map(|ranges| &self.links[ranges.links.clone()])
            .unwrap_or_default()
    }

    pub fn connection_batch(&self, index: usize) -> Option<&ConnectionBatchOutcome> {
        self.connections.get(&index)
    }

    /// The result of an EditWater command at the given input index.
    pub fn water_edit(&self, index: usize) -> Option<&Result<WaterEditOutcome, WaterEditError>> {
        self.water_edits.get(&index)
    }

    pub fn tile_purchase(&self, index: usize) -> Option<Result<TilePurchased, Rejection>> {
        self.tile_purchases.get(&index).copied()
    }

    pub fn parking_lot(&self, index: usize) -> Option<Result<crate::map::ParkingLotID, Rejection>> {
        self.parking_lots.get(&index).copied()
    }

    pub fn parking_garage(&self, index: usize) -> Option<Result<BuildingID, Rejection>> {
        self.parking_garages.get(&index).copied()
    }

    pub fn road_edit(&self, index: usize) -> Option<&Result<EditReceipt, Rejection>> {
        self.road_edits.get(&index)
    }

    pub fn junction_edit(&self, index: usize) -> Option<&Result<JunctionEditReceipt, Rejection>> {
        self.junction_edits.get(&index)
    }

    pub fn demolition(&self, index: usize) -> Option<Result<DemolitionReceipt, Rejection>> {
        self.demolitions.get(&index).copied()
        }
    pub fn walking_path(&self, index: usize) -> Option<Result<RoadID, Rejection>> {
        self.walking_paths.get(&index).copied()
    }

    /// Discards the completed batch's outcomes while preserving its sequence.
    pub fn clear(&mut self) {
        self.last.clear();
        self.accepted.clear();
        self.batch_rejection = None;
        self.irreversible_clearance = None;
        self.expired_guards.clear();
        self.command_ranges.clear();
        self.links.clear();
        self.connections.clear();
        self.water_edits.clear();
        self.tile_purchases.clear();
        self.road_edits.clear();
        self.junction_edits.clear();
        self.demolitions.clear();
        self.walking_paths.clear();
        self.parking_garages.clear();
        self.parking_lots.clear();
    }

    fn record_irreversible_clearance(&mut self) {
        self.irreversible_clearance = Some(self.command_ranges.len());
    }

    pub(crate) fn has_irreversible_clearance(&self) -> bool {
        self.irreversible_clearance == Some(self.command_ranges.len())
    }

    pub(crate) fn begin_batch(&mut self) -> Option<Self> {
        static NEXT_SEQUENCE: AtomicU64 = AtomicU64::new(1);
        // A callback can apply a nested batch. Keep the outer outcomes intact
        // while the nested commands and their callbacks run.
        let parent = self.batch_in_progress.then(|| std::mem::take(self));
        self.clear();
        self.sequence = NEXT_SEQUENCE.fetch_add(1, Ordering::Relaxed);
        self.batch_in_progress = true;
        parent
    }

    pub(crate) fn finish_batch(&mut self, parent: Option<Self>) {
        if let Some(parent) = parent {
            *self = parent;
        } else {
            self.batch_in_progress = false;
        }
    }

    pub(crate) fn in_batch(&self) -> bool {
        self.batch_in_progress
    }

    pub(crate) fn append_group(&mut self, offset: usize, group: Self) {
        let rejection_offset = self.last.len();
        let link_offset = self.links.len();
        self.sequence = group.sequence;
        self.batch_rejection = self.batch_rejection.or(group.batch_rejection);
        self.last.extend(group.last);
        self.links.extend(group.links);
        self.accepted
            .extend(group.accepted.into_iter().map(|index| offset + index));
        self.expired_guards
            .extend(group.expired_guards.into_iter().map(|index| offset + index));
        self.command_ranges
            .extend(
                group
                    .command_ranges
                    .into_iter()
                    .map(|range| CommandOutcomeRanges {
                        rejections: range.rejections.start + rejection_offset
                            ..range.rejections.end + rejection_offset,
                        links: range.links.start + link_offset..range.links.end + link_offset,
                    }),
            );
        fn append<T>(
            destination: &mut BTreeMap<usize, T>,
            group: BTreeMap<usize, T>,
            offset: usize,
        ) {
            destination.extend(
                group
                    .into_iter()
                    .map(|(index, outcome)| (offset + index, outcome)),
            );
        }
        append(&mut self.connections, group.connections, offset);
        append(&mut self.tile_purchases, group.tile_purchases, offset);
        append(&mut self.water_edits, group.water_edits, offset);
        append(&mut self.road_edits, group.road_edits, offset);
        append(&mut self.junction_edits, group.junction_edits, offset);
        append(&mut self.demolitions, group.demolitions, offset);
        append(&mut self.walking_paths, group.walking_paths, offset);
        append(&mut self.parking_garages, group.parking_garages, offset);
        append(&mut self.parking_lots, group.parking_lots, offset);
    }

    pub(crate) fn command_start(&self) -> (usize, usize) {
        (self.last.len(), self.links.len())
    }

    pub(crate) fn record_command(
        &mut self,
        index: usize,
        (rejection_start, link_start): (usize, usize),
    ) {
        let rejection_end = self.last.len();
        if rejection_start == rejection_end {
            self.accepted.push(index);
        }
        self.command_ranges.push(CommandOutcomeRanges {
            rejections: rejection_start..rejection_end,
            links: link_start..self.links.len(),
        });
    }

    fn record_link(&mut self, index: usize, result: Result<(), (&'static str, Rejection)>) {
        if let Err(rejection) = result {
            self.last.push(rejection);
        }
        self.links.push((index, result));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::TestCtx;

    fn check_terrain_edges(seeds: impl IntoIterator<Item = u64>) {
        use crate::map::TerrainChunkID;
        use geom::vec2;

        drop(TestCtx::new());
        for seed in seeds {
            for terrain_size in [16, 20] {
                for preset in [MapPreset::Flat, MapPreset::Procedural, MapPreset::Waters] {
                    let mut sim = Simulation::with_initial_resources();
                    let options = SimulationOptions {
                        terrain_size,
                        preset,
                        seed,
                        ..SimulationOptions::LEGACY
                    };
                    generate_terrain(&mut sim, options)
                        .unwrap_or_else(|err| panic!("{options:?}: {err:?}"));
                    let map = sim.map();
                    let env = map.environment();
                    let edge = f32::from(terrain_size) * TerrainChunkID::SIZE_F32;
                    let last = edge - 1.0;
                    for x in [0.0, last] {
                        for y in [0.0, last] {
                            let point = vec2(x, y);
                            assert!(env.true_height(point).is_some(), "{options:?} {point:?}");
                            let sea = preset == MapPreset::Waters && x == last;
                            assert_eq!(env.is_water(point), sea, "{options:?} {point:?}");
                        }
                    }
                    for point in [vec2(edge, last), vec2(last, edge)] {
                        assert!(env.true_height(point).is_none(), "{options:?} {point:?}");
                        assert!(!env.is_water(point), "{options:?} {point:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn seeded_terrain_edges() {
        check_terrain_edges([0, 5, u64::MAX]);
    }

    #[test]
    #[ignore = "full terrain generation sweep"]
    fn seeded_terrain_edges_sweep() {
        for start in (0..2048).step_by(128) {
            check_terrain_edges(start..start + 128);
            eprintln!("Checked {} seeds", start + 128);
        }
    }

    #[test]
    fn district_quote_admission_apply_prepare_once() {
        let mut sim = TestCtx::new().g;
        let mut frame = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let id = DistrictID(0);
        let create = DistrictCreate { name: "Riverside".into(), color: 2 };
        // Exercise the post-admission path while the live/replay protocol stays staged.
        assert_eq!(create.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut frame), None);
        let area = OBB::new(Vec2::splat(48.0), Vec2::X, 32.0, 32.0);
        let paint = DistrictPaint { area, district: Some(id) };
        let local = sim.read::<Districts>().prepare_paint(
            &sim.map(), &area, Some(id), &mut DistrictMeter::default(),
        ).unwrap();
        let mut preview = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let PreparedAction::DistrictEdit(edit) = paint.prepare_single(&sim, &mut preview).unwrap() else {
            panic!("expected prepared paint");
        };
        assert_eq!(edit.cost(), local.cost);
        assert_eq!(Government::quote_district_edit(&paint, &sim), Ok(local.cost));
        assert_eq!(Government::action_cost(&paint, &sim), local.cost);
        let before = sim.read::<Government>().money;
        assert_eq!(paint.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut frame), None);
        assert_eq!(frame.district.spent, local.work);
        assert_eq!(sim.read::<Government>().money, before + Money::new_inner(-local.cost.inner()));
        assert_eq!(sim.read::<Districts>().at(area.center()), Some(id));
    }

    #[test]
    fn district_rejected_edit_leaves_money_and_policy_intact() {
        let mut sim = TestCtx::new().g;
        let mut frame = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let id = DistrictID(0);
        DistrictCreate { name: "Riverside".into(), color: 2 }
            .apply_in_batch(&mut sim, BudgetCategory::Construction, &mut frame);
        sim.write::<Government>().money = Money::ZERO;
        let before = sim.hashes();
        let policy = Policy { tax_delta_permille: [1, 2, 3, 4], ..Policy::default() };
        let edit = DistrictSetPolicy { id, policy };
        assert_eq!(edit.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut frame), Some(Rejection::InsufficientFunds));
        assert_eq!(sim.hashes(), before);
    }

    #[test]
    fn district_policy_removed_or_repainted_mid_frame_uses_current_state() {
        use crate::map::districts::ParkingRule;

        let mut sim = TestCtx::new().g;
        let mut frame = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let a = DistrictID(0);
        let b = DistrictID(1);
        let area = OBB::new(Vec2::splat(48.0), Vec2::X, 32.0, 32.0);
        let paint = |id| DistrictPaint { area, district: Some(id) };
        let policy = Policy { tax_delta_permille: [17, 0, 0, 0], ..Policy::default() };
        let check = |sim: &mut Simulation, frame: &mut PrepareBudget, command: WorldCommand, expected| {
            assert_eq!(command.apply_in_batch(sim, BudgetCategory::Construction, frame), expected);
        };
        for name in ["Riverside", "Market"] {
            check(&mut sim, &mut frame, DistrictCreate { name: name.into(), color: 2 }, None);
        }
        check(&mut sim, &mut frame, paint(a), None);
        check(&mut sim, &mut frame, DistrictSetPolicy { id: a, policy }, None);
        check(&mut sim, &mut frame, DistrictEdit { id: b, name: "South Market".into(), color: 3 }, None);
        assert_eq!(sim.read::<Districts>().defs[&b].name, "South Market");
        assert_eq!(sim.read::<Districts>().policy_at(area.center()), policy);

        let quote = sim.read::<Districts>().prepare_paint(&sim.map(), &area, Some(b), &mut DistrictMeter::default()).unwrap();
        assert_eq!((quote.replaced, quote.freed), (1, 0));
        assert!(quote.cost > Money::ZERO);
        check(&mut sim, &mut frame, paint(b), None);
        assert_eq!(sim.read::<Districts>().policy_at(area.center()), Policy::default());
        check(&mut sim, &mut frame, DistrictRemove { id: b }, None);
        assert_eq!(sim.read::<Districts>().at(area.center()), None);
        for command in [
            paint(b),
            DistrictSetPolicy { id: b, policy },
            DistrictEdit { id: b, name: "Closed".into(), color: 0 },
            DistrictRemove { id: b },
        ] {
            check(&mut sim, &mut frame, command, Some(Rejection::DistrictRemoving));
        }
        let forbid = Policy { street_parking: ParkingRule::Forbid, ..Policy::default() };
        check(&mut sim, &mut frame, DistrictSetPolicy { id: a, policy: forbid }, Some(Rejection::PolicyNotActive));

        let quote = sim.read::<Districts>().prepare_paint(&sim.map(), &area, Some(a), &mut DistrictMeter::default()).unwrap();
        assert_eq!((quote.replaced, quote.freed, quote.cost), (0, 1, Money::ZERO));
        let before = sim.read::<Government>().money;
        check(&mut sim, &mut frame, paint(a), None);
        assert_eq!(sim.read::<Government>().money, before);
        crate::map::districts::districts_removal_update(&mut sim);
        assert_eq!(sim.read::<Districts>().policy_at(area.center()), policy);
        assert!(!sim.read::<Districts>().defs.contains_key(&b));
    }

    #[test]
    fn district_frame_work_limit_rejects_later_commands() {
        let mut sim = TestCtx::new().g;
        let mut frame = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let area = OBB::new(Vec2::splat(224.0), Vec2::X, ZoneGrid::MAX_PAINT_SIDE, ZoneGrid::MAX_PAINT_SIDE);
        let paint = DistrictPaint { area, district: None };
        let mut meter = DistrictMeter::default();
        let prepared = sim.read::<Districts>().prepare_paint(&sim.map(), &area, None, &mut meter).unwrap();
        for _ in 0..crate::map::districts::DISTRICT_FRAME_LIMIT / prepared.work {
            assert_eq!(paint.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut frame), None);
        }
        assert_eq!(paint.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut frame), Some(Rejection::DistrictWorkLimit));
    }
    use crate::{ParCommandBuffer, VehicleEnt, VehicleID};

    #[test]
    fn p9_fire_move_refuses_a_curb_reserved_after_preparation() {
        let (mut test, station) = crate::tests::p9_fire::fire_station_on_parking_loop();
        let sim = &mut test.g;
        let road = sim
            .map()
            .roads()
            .values()
            .find(|road| road.points().first().y == 410.0 && road.points().last().y == 410.0)
            .unwrap()
            .id;
        let command = WorldCommand::MoveBuilding {
            building: station,
            destination: BuildingMove::Site {
                center: geom::vec2(220.0, 378.0),
                facing: -Vec2::Y,
                frontage: Some(road),
            },
        };
        let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let prepared = command.prepare_single(sim, &mut budget).unwrap();
        let PreparedAction::Move {
            aprons: Some(aprons),
            ..
        } = &prepared
        else {
            panic!("expected a prepared station move");
        };
        let spot = aprons[0].parking_displacements[0];
        let reservation = sim.write::<ParkingManagement>().reserve_exact(spot).unwrap();
        let before = sim.hashes();
        assert_eq!(
            prepared.commit(sim, BudgetCategory::Construction, &mut budget),
            Err(Rejection::FireAccess(AccessError::OccupiedCurb))
        );
        assert_eq!(sim.hashes(), before);
        sim.write::<ParkingManagement>().free(reservation);
        command
            .prepare_single(sim, &mut budget)
            .and_then(|prepared| prepared.commit(sim, BudgetCategory::Construction, &mut budget))
            .unwrap();
        assert_eq!(sim.map().get(station).unwrap().connected_road, Some(road));
    }

    #[test]
    fn p12_r2_valid_guard_keeps_one_construction_undo() {
        check_guarded_construction_undo(true, false);
    }

    #[test]
    fn p12_r2_expired_guard_keeps_one_construction_undo() {
        check_guarded_construction_undo(false, false);
    }

    #[test]
    fn p12_r3_guarded_construction_undo_keeps_prefix_preflight() {
        check_guarded_construction_undo(true, true);
    }

    fn p12_construction_world() -> Simulation {
        crate::tests::init_test_simulation();
        Simulation::new_with_options(crate::SimulationOptions {
            terrain_size: 16,
            preset: crate::MapPreset::Flat,
            seed: 41,
            ..crate::SimulationOptions::LEGACY
        })
    }

    fn p12_ground(sim: &Simulation, x: f32, y: f32) -> MapProject {
        let xy = geom::vec2(x, y);
        MapProject::ground(xy.z(sim.map().environment().height(xy).unwrap()))
    }

    fn p12_wide_connection(sim: &Simulation) -> WorldCommand {
        let pattern = LanePattern {
            lanes_forward: vec![(LaneKind::Driving, 9.0); 17],
            lanes_backward: vec![(LaneKind::Driving, 9.0); 16],
            local_one_way: false,
        };
        MapMakeMultipleConnections(
            vec![p12_ground(sim, 120.0, 360.0), p12_ground(sim, 280.0, 360.0)],
            vec![(0, 1, None, pattern)],
        )
    }

    fn p12_quoted_upgrade(sim: &Simulation, road: RoadID) -> WorldCommand {
        use crate::map::road_edit::{preview_road_upgrade, road_edit_stamp};

        let mut budget = PrepareBudget::for_preview(65_536);
        let expected = road_edit_stamp(sim, road, &mut budget).unwrap();
        let change = RoadUpgrade::Replace(LanePatternBuilder::new().speed_limit(13.0).build());
        let quote = preview_road_upgrade(sim, road, expected, &change, &mut budget)
            .unwrap()
            .quote;
        MapUpgradeRoad {
            road,
            expected,
            change,
            quote,
        }
    }

    fn p12_build_repair_target(sim: &mut Simulation, y: f32) -> RoadID {
        let existing: BTreeSet<_> = sim.map().roads().keys().collect();
        sim.apply_commands([&MapMakeConnection {
            from: p12_ground(sim, 120.0, y),
            to: p12_ground(sim, 280.0, y),
            inter: None,
            pat: LanePatternBuilder::default().build(),
        }]);
        sim.map()
            .roads()
            .keys()
            .find(|road| !existing.contains(road))
            .expect("repair target built")
    }

    fn assert_p12_wide_connection_rejected(sim: &Simulation) {
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(
            outcomes.rejections_for(0),
            &[("MapMakeMultipleConnections", Rejection::WaterWorkLimit)]
        );
        assert_eq!(
            outcomes.connection_batch(0).unwrap().links,
            [Err(Rejection::WaterWorkLimit)]
        );
    }

    #[test]
    fn p12_r3_ordinary_batch_prepares_a_connection_before_a_quoted_upgrade() {
        let mut sim = p12_construction_world();
        let road = p12_build_repair_target(&mut sim, 180.0);
        let connection = p12_wide_connection(&sim);
        let upgrade = p12_quoted_upgrade(&sim, road);

        sim.tick(&mut Simulation::schedule(), [&connection, &upgrade]);

        assert_p12_wide_connection_rejected(&sim);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [1]);
        assert!(matches!(outcomes.road_edit(1), Some(Ok(_))));
        assert_eq!(sim.map().roads().len(), 5);
    }

    #[test]
    fn p12_r3_replays_the_ordinary_batch_recorded_before_round_two() {
        let mut snapshot = p12_construction_world();
        let road = p12_build_repair_target(&mut snapshot, 180.0);
        let connection = p12_wide_connection(&snapshot);
        let upgrade = p12_quoted_upgrade(&snapshot, road);

        // b0b13ff1 recorded both commands in one advancing batch, even though
        // the connection was rejected and only the upgrade changed the city.
        let mut recording = snapshot.read::<Replay>().clone();
        let tick = Tick(snapshot.get_tick());
        let start = recording.command_count();
        recording.push(tick, connection);
        recording.push(tick, upgrade.clone());
        recording.record_batch(start, true, tick, None);

        snapshot.tick(&mut Simulation::schedule(), [&upgrade]);
        assert_eq!(snapshot.read::<CommandOutcomes>().accepted, [0]);
        assert_eq!(snapshot.map().roads().len(), 5);
        recording.record_step(Tick(snapshot.get_tick()));
        *snapshot.write::<Replay>() = recording.clone();

        let revision = crate::SnapshotRevision::new(1);
        let sidecar = crate::ReplayJson::encode_sidecar(&recording, revision).unwrap();
        let recording = Simulation::decode_replay_sidecar(&sidecar, Some(revision)).unwrap();
        let (mut replayed, mut cursor) = Simulation::from_replay(recording);
        let mut schedule = Simulation::schedule();
        while !cursor.advance_tick(&mut replayed, &mut schedule) {}

        assert_eq!(replayed.map().roads().len(), 5);
        assert_p12_wide_connection_rejected(&replayed);
        assert_eq!(replayed.hashes(), snapshot.hashes());
    }

    #[test]
    fn p12_r3_replays_topology_enabled_at_the_guarded_repair() {
        use crate::map::road_edit::road_edit_stamp;

        let mut sim = p12_construction_world();
        let road = p12_build_repair_target(&mut sim, 180.0);
        let original_roads = sim.map().roads().len();
        let original_stamp = road_edit_stamp(&sim, road, &mut PrepareBudget::for_preview(65_536));
        let invalid = SetGameTime(GameTime::new(Tick(u64::MAX)));
        let connection = p12_wide_connection(&sim);
        let upgrade = p12_quoted_upgrade(&sim, road);
        let mut batch = WorldCommands::from(vec![invalid, connection, upgrade]);
        batch.track_construction(&sim);
        let guard = CommandGuard {
            index: 2,
            check: &|_, _| true,
        };

        sim.tick_with_command_guard(&mut Simulation::schedule(), batch.iter(), Some(&guard));
        assert_eq!(sim.read::<CommandOutcomes>().accepted, [1, 2]);
        assert_eq!(sim.map().roads().len(), original_roads + 1);

        // The rejected clock edit is omitted from replay, moving the repair to index 1.
        let revision = crate::SnapshotRevision::new(1);
        let sidecar = crate::ReplayJson::encode_sidecar(&sim.read::<Replay>(), revision).unwrap();
        let recording = Simulation::decode_replay_sidecar(&sidecar, Some(revision)).unwrap();
        let (mut replayed, mut cursor) = Simulation::from_replay(recording);
        let mut schedule = Simulation::schedule();
        while !cursor.advance_tick(&mut replayed, &mut schedule) {}
        assert_eq!(replayed.read::<CommandOutcomes>().accepted, [0, 1]);
        assert_eq!(replayed.hashes(), sim.hashes());

        for world in [&mut sim, &mut replayed] {
            world.apply_commands([&UndoConstruction]);
            assert_eq!(world.read::<CommandOutcomes>().accepted, [0]);
            assert_eq!(world.map().roads().len(), original_roads);
            assert_eq!(
                road_edit_stamp(world, road, &mut PrepareBudget::for_preview(65_536)),
                original_stamp,
            );
        }
        assert_eq!(replayed.hashes(), sim.hashes());
    }

    fn p12_gameplay_hashes(sim: &Simulation) -> BTreeMap<String, u64> {
        let mut hashes = sim.hashes();
        hashes.remove(crate::ReplayJson::RESOURCE_NAME);
        hashes
    }

    fn check_guarded_construction_undo(valid: bool, preflight: bool) {
        use crate::map::road_edit::road_edit_stamp;

        let mut sim = p12_construction_world();
        let mut ordinary = p12_construction_world();
        let existing_road_count = sim.map().roads().len();
        let road = p12_build_repair_target(&mut sim, 180.0);
        p12_build_repair_target(&mut ordinary, 180.0);
        let later_repair = preflight.then(|| {
            let later_road = p12_build_repair_target(&mut sim, 760.0);
            p12_build_repair_target(&mut ordinary, 760.0);
            p12_quoted_upgrade(&sim, later_road)
        });
        let endpoint = |x, y| p12_ground(&sim, x, y);
        let pattern = LanePatternBuilder::default().build();
        let independent = MapMakeMultipleConnections(
            vec![endpoint(120.0, 360.0), endpoint(280.0, 360.0)],
            vec![(0, 1, None, pattern.clone())],
        );
        let connection = MapMakeConnection {
            from: endpoint(120.0, 560.0),
            to: endpoint(280.0, 560.0),
            inter: None,
            pat: pattern,
        };
        let (junction, turn) = {
            let map = sim.map();
            let junction = map.get(map.get(road).unwrap().src).unwrap();
            (junction.id, junction.turn_policy)
        };
        let repair = p12_quoted_upgrade(&sim, road);
        let MapUpgradeRoad { expected, .. } = repair else {
            unreachable!()
        };
        let prefix = if preflight {
            p12_wide_connection(&sim)
        } else if valid {
            independent
        } else {
            MapUpdateIntersectionPolicy {
                inter: junction,
                turn,
                light: LightPolicy::StopSigns,
            }
        };
        let mut ordinary_batch = WorldCommands::from(vec![prefix.clone()]);
        if valid {
            ordinary_batch.push(repair.clone());
        }
        ordinary_batch.push(connection.clone());
        let mut batch = WorldCommands::from(vec![prefix, repair, connection]);
        if let Some(later_repair) = later_repair {
            ordinary_batch.push(later_repair.clone());
            batch.push(later_repair);
        }
        ordinary_batch.track_construction(&ordinary);
        batch.track_construction(&sim);
        let world_token = if valid {
            sim.info_world_token()
        } else {
            ordinary.info_world_token()
        };
        let guard = CommandGuard {
            index: 1,
            check: &|sim, _| {
                sim.info_world_token() == world_token
                    && road_edit_stamp(sim, road, &mut PrepareBudget::for_preview(65_536))
                        == Ok(expected)
            },
        };
        let state = |sim: &Simulation| {
            let map = sim.map();
            (map.roads().len(), map.get(junction).unwrap().light_policy)
        };
        let initial = state(&sim);
        assert_eq!(
            initial,
            (
                existing_road_count + 1 + usize::from(preflight),
                LightPolicy::Auto,
            )
        );
        let start = sim.get_tick();
        sim.tick_with_command_guard(&mut Simulation::schedule(), batch.iter(), Some(&guard));
        ordinary.tick(&mut Simulation::schedule(), ordinary_batch.iter());
        assert_eq!(sim.get_tick(), start + 1);
        assert_eq!(state(&sim), state(&ordinary));
        assert_eq!(
            state(&sim).0,
            initial.0 + if valid && !preflight { 2 } else { 1 }
        );
        if preflight {
            assert_p12_wide_connection_rejected(&sim);
            assert_eq!(sim.read::<CommandOutcomes>().accepted, [1, 2, 3]);
        } else if valid {
            assert_eq!(sim.read::<CommandOutcomes>().accepted, [0, 1, 2]);
        } else {
            assert_eq!(state(&sim).1, LightPolicy::StopSigns);
            assert_eq!(sim.read::<CommandOutcomes>().accepted, [0, 2]);
            assert_eq!(sim.read::<CommandOutcomes>().expired_guards(), [1]);
        }
        assert_eq!(p12_gameplay_hashes(&sim), p12_gameplay_hashes(&ordinary));

        sim.apply_commands([&UndoConstruction]);
        ordinary.apply_commands([&UndoConstruction]);
        assert_eq!(state(&ordinary), initial);
        assert_eq!(
            state(&sim),
            state(&ordinary),
            "one Undo should restore the full frame"
        );

        let (mut replayed, mut cursor) = Simulation::from_replay(sim.read::<crate::Replay>().clone());
        let mut schedule = Simulation::schedule();
        while !cursor.advance_tick(&mut replayed, &mut schedule) {}
        assert_eq!(sim.hashes(), replayed.hashes());
        assert_eq!(p12_gameplay_hashes(&sim), p12_gameplay_hashes(&ordinary));
    }

    #[test]
    fn p12_r2_live_refuses_an_out_of_range_calendar_edit() {
        let mut sim = TestCtx::new().g;
        let original = *sim.read::<GameTime>();
        let command = SetGameTime(GameTime {
            tick: Tick(u64::MAX - 1),
            ..original
        });
        sim.apply_commands([&command]);
        assert_eq!(sim.get_tick(), original.tick.0);
        assert_eq!(
            sim.read::<CommandOutcomes>().rejections_for(0),
            &[("SetGameTime", Rejection::InvalidCommandEncoding)],
        );
        sim.tick(&mut Simulation::schedule(), [&command]);
        assert_eq!(sim.get_tick(), original.tick.0 + 1);
    }

    #[test]
    fn scale_t0_rejections_follow_batch_input_indices() {
        let mut sim = TestCtx::new().g;
        let accepted = WorldCommand::SetGameTime(*sim.read::<GameTime>());
        let rejected = WorldCommand::MapBuildHouse(LotID::default());
        let pattern = LanePatternBuilder::default().build();
        let multi = WorldCommand::MapMakeMultipleConnections(
            vec![
                MapProject::ground(vec3(100.0, 100.0, 0.0)),
                MapProject::ground(vec3(100.5, 100.0, 0.0)),
                MapProject {
                    pos: vec3(300.0, 100.0, 0.0),
                    kind: ProjectKind::Road(RoadID::default()),
                },
            ],
            vec![(0, 1, None, pattern.clone()), (0, 2, None, pattern)],
        );
        sim.apply_commands([&rejected, &accepted, &multi, &rejected]);

        let house = ("MapBuildHouse", Rejection::MissingReference);
        let invalid = ("MapMakeMultipleConnections", Rejection::InvalidConnection);
        let missing = ("MapMakeMultipleConnections", Rejection::MissingReference);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [1]);
        assert_eq!(outcomes.last, [house, invalid, missing, house]);
        assert_eq!(outcomes.rejections_for(0), [house]);
        assert!(outcomes.rejections_for(1).is_empty());
        assert_eq!(outcomes.rejections_for(2), [invalid, missing]);
        assert_eq!(outcomes.rejections_for(3), [house]);
        assert!(outcomes.rejections_for(4).is_empty());
        let sequence = outcomes.batch_seq();
        drop(outcomes);

        sim.apply_commands([]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.batch_seq(), sequence);
        assert_eq!(outcomes.rejections_for(2), [invalid, missing]);
        drop(outcomes);

        sim.apply_commands([&accepted, &rejected]);
        let outcomes = sim.read::<CommandOutcomes>();
        assert_eq!(outcomes.accepted, [0]);
        assert_eq!(outcomes.last, [house]);
        assert!(outcomes.rejections_for(0).is_empty());
        assert_eq!(outcomes.rejections_for(1), [house]);
        assert!(outcomes.rejections_for(2).is_empty());
    }

    #[test]
    fn scale_t0_callback_rejection_belongs_to_command_that_drains_it() {
        let mut sim = TestCtx::new().g;
        let command = WorldCommand::SetGameTime(*sim.read::<GameTime>());
        sim.read::<ParCommandBuffer<VehicleEnt>>()
            .exec_ent(VehicleID::default(), |sim| {
                WorldCommand::MapBuildHouse(LotID::default())
                    .reject(sim, Rejection::MissingReference);
            });

        sim.apply_commands([&command, &command]);

        let outcomes = sim.read::<CommandOutcomes>();
        let rejection = ("MapBuildHouse", Rejection::MissingReference);
        assert_eq!(outcomes.accepted, [1]);
        assert_eq!(outcomes.last, [rejection]);
        assert_eq!(outcomes.rejections_for(0), [rejection]);
        assert!(outcomes.rejections_for(1).is_empty());
    }

    #[test]
    fn scale_t0_nested_batches_preserve_outer_outcomes() {
        let mut sim = TestCtx::new().g;
        let accepted = WorldCommand::SetGameTime(*sim.read::<GameTime>());
        let rejected = WorldCommand::MapBuildHouse(LotID::default());
        sim.read::<ParCommandBuffer<VehicleEnt>>()
            .exec_ent(VehicleID::default(), |sim| {
                let nested_accepted = WorldCommand::SetGameTime(*sim.read::<GameTime>());
                let nested_rejected = WorldCommand::MapRemoveRoad(RoadID::default());
                nested_rejected.apply(sim);
                nested_accepted.apply(sim);
            });

        sim.apply_commands([&rejected, &accepted]);

        let outcomes = sim.read::<CommandOutcomes>();
        let house = ("MapBuildHouse", Rejection::MissingReference);
        assert_eq!(outcomes.accepted, [1]);
        assert_eq!(outcomes.last, [house]);
        assert_eq!(outcomes.rejections_for(0), [house]);
        assert!(outcomes.rejections_for(1).is_empty());
    }

    #[test]
    fn scale_t0_link_outcomes_distinguish_a_success_between_identical_rejections() {
        let mut sim = TestCtx::new().g;
        let accepted = WorldCommand::SetGameTime(*sim.read::<GameTime>());
        let pattern = LanePatternBuilder::default().build();
        let projects = vec![
            MapProject::ground(vec3(100.0, 100.0, 0.0)),
            MapProject::ground(vec3(100.5, 100.0, 0.0)),
            MapProject::ground(vec3(310.0, 100.0, 0.0)),
            MapProject::ground(vec3(310.5, 100.0, 0.0)),
        ];
        let multi = WorldCommand::MapMakeMultipleConnections(
            projects.clone(),
            vec![
                (0, 1, None, pattern.clone()),
                (0, 2, None, pattern.clone()),
                (2, 3, None, pattern.clone()),
            ],
        );
        let malformed = WorldCommand::MapMakeMultipleConnections(
            projects,
            vec![(0, 2, None, pattern.clone()), (0, 4, None, pattern)],
        );
        let road_count = sim.map().roads().len();

        sim.apply_commands([&accepted, &multi, &malformed, &accepted]);

        let mut outcomes = sim.write::<CommandOutcomes>();
        let kind = "MapMakeMultipleConnections";
        let invalid = (kind, Rejection::InvalidConnection);
        let invalid_index = (kind, Rejection::InvalidBatchIndex);
        assert_eq!(sim.map().roads().len(), road_count + 1);
        assert_eq!(outcomes.accepted, [0, 3]);
        assert_eq!(outcomes.last, [invalid, invalid, invalid_index]);
        assert_eq!(outcomes.rejections_for(1), [invalid, invalid]);
        assert_eq!(outcomes.rejections_for(2), [invalid_index]);
        assert_eq!(
            outcomes.link_outcomes(1),
            [(0, Err(invalid)), (1, Ok(())), (2, Err(invalid))]
        );
        for index in [0, 2, 3, 4] {
            assert!(outcomes.link_outcomes(index).is_empty());
        }

        let sequence = outcomes.batch_seq();
        outcomes.clear();
        assert_eq!(outcomes.batch_seq(), sequence);
        assert!(outcomes.accepted.is_empty());
        assert!(outcomes.last.is_empty());
        assert!(outcomes.rejections_for(1).is_empty());
        assert!(outcomes.link_outcomes(1).is_empty());
    }
}

impl AsRef<[WorldCommand]> for WorldCommands {
    fn as_ref(&self) -> &[WorldCommand] {
        &self.commands
    }
}

impl WorldCommands {
    /// Marks a native player batch for undo and records any save/load history boundary.
    /// The marker goes last so existing command outcome indices remain stable.
    pub fn track_construction(&mut self, sim: &Simulation) {
        if !matches!(self.commands.last(), Some(ConstructionCheckpoint { .. }))
            && self
                .iter()
                .any(|command| command.is_tracked_construction() || command.is_construction_step())
        {
            self.push(ConstructionCheckpoint {
                reset: !sim.construction_history.session_started,
            });
        }
    }

    pub fn push(&mut self, cmd: WorldCommand) {
        self.commands.push(cmd);
    }

    pub fn extend(&mut self, cmds: impl IntoIterator<Item = WorldCommand>) {
        self.commands.extend(cmds);
    }

    pub fn append(&mut self, mut src: WorldCommands) {
        self.commands.append(&mut src.commands);
    }

    /// Discards every command for which `keep` returns false. Networked
    /// sessions use it to strip local-only edits from the command queue.
    pub fn retain(&mut self, keep: impl FnMut(&WorldCommand) -> bool) {
        self.commands.retain(keep);
    }

    pub fn merge(&mut self, src: &WorldCommands) {
        self.commands.extend_from_slice(&src.commands);
    }

    pub fn iter(&self) -> impl Iterator<Item = &WorldCommand> {
        self.commands.iter()
    }

    pub fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }

    pub fn map_load_paris(&mut self) {
        self.commands.push(MapLoadParis)
    }

    pub fn map_load_testfield(&mut self, pos: Vec2, size: u32, spacing: f32) {
        self.commands.push(MapLoadTestField { pos, size, spacing })
    }

    pub fn set_game_time(&mut self, gt: GameTime) {
        self.commands.push(SetGameTime(gt))
    }

    pub fn add_train(&mut self, dist: f32, n_wagons: u32, laneid: LaneID) {
        self.commands.push(AddTrain {
            dist,
            n_wagons,
            lane: laneid,
        })
    }

    pub fn map_build_special_building(
        &mut self,
        obb: OBB,
        kind: BuildingKind,
        gen: BuildingGen,
        zone: Option<Zone>,
        connected_road: Option<RoadID>,
    ) {
        self.commands.push(MapBuildSpecialBuilding {
            pos: obb,
            kind,
            gen,
            zone,
            connected_road,
        })
    }

    pub fn map_remove_intersection(&mut self, id: IntersectionID) {
        self.commands.push(MapRemoveIntersection(id))
    }

    pub fn map_remove_road(&mut self, id: RoadID) {
        self.commands.push(MapRemoveRoad(id))
    }

    pub fn map_start_demolition(&mut self, site: BuildingID, quote: DemolitionQuote) {
        self.commands.push(MapStartDemolition { site, quote })
    }

    pub fn map_build_house(&mut self, id: LotID) {
        self.commands.push(MapBuildHouse(id))
    }

    pub fn map_make_connection(
        &mut self,
        from: MapProject,
        to: MapProject,
        interpoint: Option<Vec2>,
        pat: LanePattern,
    ) {
        self.commands.push(MapMakeConnection {
            from,
            to,
            inter: interpoint,
            pat,
        })
    }

    pub fn map_update_intersection_policy(
        &mut self,
        id: IntersectionID,
        tp: TurnPolicy,
        lp: LightPolicy,
    ) {
        self.commands.push(MapUpdateIntersectionPolicy {
            inter: id,
            turn: tp,
            light: lp,
        })
    }
}

impl WorldCommand {
    pub(crate) fn shares_topology_work(&self) -> bool {
        matches!(
            self,
            MapUpgradeRoad { .. } | MapSetJunctionRules { .. } | MapMakeWalkingPath { .. }
        )
    }

    pub(crate) fn uses_optional_shared_topology(&self) -> bool {
        matches!(
            self,
            MapUpdateIntersectionPolicy { .. } | MapMakeMultipleConnections(..)
        )
    }

    pub(crate) fn is_tracked_construction(&self) -> bool {
        matches!(
            self,
            MapRemoveIntersection(_)
                | MapRemoveRoad(_)
                | MapRemoveBuilding(_)
                | MapBuildHouse(_)
                | MapMakeConnection { .. }
                | MapReplaceConnection { .. }
                | MapMakeMultipleConnections(..)
                | MapUpdateIntersectionPolicy { .. }
                | MapConvertRoundabout { .. }
                | MapBuildSpecialBuilding { .. }
                | UpdateZone { .. }
                | ZonePaint { .. }
                | DistrictPaint { .. }
                | MapUpgradeRoad { .. }
                | MapSetJunctionRules { .. }
                | MapStartDemolition { .. }
                | MapMakeWalkingPath { .. }
                | MapPlaceParkingGarage { .. }
                | MapPlaceParkingLot { .. }
                | MapForceParkingLot { .. }
                | MoveBuilding { .. }
                | RemoveProp { .. }
                | RestoreProps { .. }
        )
    }

    pub(crate) fn is_construction_step(&self) -> bool {
        matches!(self, UndoConstruction | RedoConstruction)
    }

    pub(crate) fn replaces_construction_world(&self) -> bool {
        matches!(self, MapLoadParis | MapLoadTestField { .. })
    }

    pub(crate) fn changes_construction_environment(&self) -> bool {
        matches!(
            self,
            Terraform { .. } | EditWater(_) | BuyTile { .. } | SetLotLayout(_)
        )
    }

    /// Returns true if the command can be applied without any systems needed to be run afterward
    pub fn is_instant(&self) -> bool {
        if matches!(
            self,
            DistrictCreate { .. } | DistrictEdit { .. } | DistrictSetPolicy { .. }
        ) {
            return self.validate_district_wire().is_ok();
        }
        matches!(
            self,
            MapBuildHouse(_)
                | MapUpdateIntersectionPolicy { .. }
                | UpdateZone { .. }
                | SetGameTime(_)
                | ZonePaint { .. }
                | SetTaxRate { .. }
                | TransitAddStop { .. }
                | TransitAddTramStop { .. }
                | TransitAddRailPlatform { .. }
                | TransitCreateRailLine { .. }
                | TransitSetRailSchedule { .. }
                | TransitRemoveStop { .. }
                | TransitCreateLine { .. }
                | TransitEditLine { .. }
                | TransitRemoveLine { .. }
                | TransitSetVehicles { .. }
                | TransitSetFare { .. }
                | SetWarehousePolicy { .. }
                | SetFreightTerminalPolicy { .. }
                | SetWarehouseRestock { .. }
                | SetLotLayout(_)
                | EditWater(_)
                | BuyTile { .. }
                | MapUpgradeRoad { .. }
                | MapSetJunctionRules { .. }
                | MapStartDemolition { .. }
                | MapRetrofitFireApron { .. }
                | MapRetrofitServiceAccess { .. }
                | MapMakeWalkingPath { .. }
                | MapPlaceParkingGarage { .. }
                | MapPlaceParkingLot { .. }
                | MapForceParkingLot { .. }
                | MapConvertRoundabout { .. }
                | SetBuildingParkingOpen { .. }
                | ConstructionCheckpoint { .. }
                | UndoConstruction
                | RedoConstruction
                | MoveBuilding { .. }
                | RemoveProp { .. }
                | RestoreProps { .. }
        )
    }

    pub fn apply(&self, sim: &mut Simulation) {
        sim.apply_commands(std::iter::once(self));
    }

    #[cfg(test)]
    pub(crate) fn apply_in_batch(
        &self,
        sim: &mut Simulation,
        construction: BudgetCategory,
        water: &mut PrepareBudget,
    ) -> Option<Rejection> {
        self.apply_recorded(sim, construction, water, None)
    }

    pub(crate) fn apply_recorded(
        &self,
        sim: &mut Simulation,
        construction: BudgetCategory,
        water: &mut PrepareBudget,
        history: Option<&mut crate::construction_history::Frame>,
    ) -> Option<Rejection> {
        if matches!(self, ConstructionCheckpoint { .. }) {
            self.reject(sim, Rejection::InvalidCommandEncoding);
            return Some(Rejection::InvalidCommandEncoding);
        }
        if self.is_construction_step() {
            let result = crate::construction_history::ConstructionHistory::step(
                sim,
                matches!(self, RedoConstruction),
            );
            if let Err(reason) = result {
                self.reject(sim, reason);
            }
            return result.err();
        }
        if let Err(reason) = self.guard_driveways(sim, &mut water.remaining) {
            self.reject_unadmitted(sim, reason);
            return Some(reason);
        }
        if let MapStartDemolition { site, quote } = *self {
            // Closing a station takes its platforms away like removing it does.
            let serving = {
                let rail = sim.read::<crate::map_dynamic::transit::RailTransit>();
                !rail.runs.is_empty()
                    && rail.protects_station(&sim.read::<crate::map_dynamic::Transit>(), site)
            };
            let result = if serving {
                Err(Rejection::OccupiedTrack)
            } else if water.demolition_preparations == 0 {
                Err(Rejection::DemolitionWorkLimit)
            } else {
                water.demolition_preparations -= 1;
                start_demolition(sim, site, quote, &mut water.remaining)
            };
            return match result {
                Ok(receipt) => {
                    let mut outcomes = sim.write::<CommandOutcomes>();
                    let index = outcomes.command_ranges.len();
                    outcomes.demolitions.insert(index, Ok(receipt));
                    None
                }
                Err(reason) => {
                    self.reject_unadmitted(sim, reason);
                    Some(reason)
                }
            };
        }
        if let EditWater(edit) = self {
            let outcome = if water.reject_surface {
                Err(WaterEditError::Limit)
            } else {
                let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
                let has_platforms = !sim
                    .read::<crate::map_dynamic::transit::RailTransit>()
                    .platforms
                    .is_empty();
                let mut map = sim.map_mut();
                if traffic.is_empty() && !has_platforms {
                    map.apply_water_edit(edit, &mut sim.zone_grid_mut(), &mut water.remaining)
                } else {
                    map.environment()
                        .prepare_water_edit(edit)
                        .and_then(|prepared| {
                            traffic.guard_water(&prepared, &mut water.remaining)?;
                            sim.read::<crate::map_dynamic::transit::RailTransit>().guard_water(
                                &sim.read::<crate::map_dynamic::Transit>(),
                                &prepared,
                                &mut water.remaining,
                            )?;
                            // The tiles are gone once the edit is committed.
                            let areas: Vec<_> = if has_platforms && prepared.changed() {
                                prepared
                                    .affected_tiles()
                                    .map(|tile| {
                                        let corner = tile.corner();
                                        (corner, tile.center() * 2.0 - corner)
                                    })
                                    .collect()
                            } else {
                                Vec::new()
                            };
                            let outcome = map.commit_water_edit(
                                prepared,
                                &mut sim.zone_grid_mut(),
                                &mut water.remaining,
                            )?;
                            crate::map_dynamic::transit::platforms_edited(&sim.resources, areas);
                            Ok(outcome)
                        })
                }
            };
            let rejection = outcome.as_ref().err().map(Rejection::water_error);
            if let Some(reason) = rejection {
                self.reject(sim, reason);
            }
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.water_edits.insert(index, outcome);
            return rejection;
        }

        if let Terraform {
            kind,
            center,
            radius,
            amount,
            level,
            slope,
        } = *self
        {
            if water.reject_surface {
                self.reject(sim, Rejection::WaterWorkLimit);
                return Some(Rejection::WaterWorkLimit);
            }
            let area = Self::terraform_area(center, radius, slope);
            if let Err(reason) = sim
                .read::<crate::map_dynamic::transit::RailTransit>()
                .guard_terrain(&sim.read::<crate::map_dynamic::Transit>(), area)
            {
                self.reject(sim, reason);
                return Some(reason);
            }
            let tick = sim.read::<GameTime>().tick;
            let mut map = sim.map_mut();
            if map.needs_topology_preparation() {
                let result = map
                    .environment()
                    .prepare_water_terraform(tick, kind, center, radius, amount, level, slope)
                    .and_then(|prepared| {
                        sim.read::<crate::transportation::DrivewayTraffic>()
                            .guard_water(&prepared, &mut water.remaining)?;
                        map.commit_water_edit(
                            prepared,
                            &mut sim.zone_grid_mut(),
                            &mut water.remaining,
                        )
                    });
                let rejection = result.err().map(Self::terraform_error);
                if let Some(reason) = rejection {
                    self.reject(sim, reason);
                } else {
                    crate::map_dynamic::transit::platforms_edited(&sim.resources, [area]);
                }
                return rejection;
            }
        }

        let result = if let MapMakeMultipleConnections(projects, links) = self {
            self.apply_connections(sim, projects, links, construction, water)
                .map(|_| ())
        } else {
            self.prepare_single(sim, water).and_then(|prepared| {
                let purchase = match &prepared {
                    PreparedAction::Purchase(purchase, _) => Some(*purchase),
                    _ => None,
                };
                if let Some(frame) = history {
                    match &prepared {
                        PreparedAction::Connection { clearance, .. }
                        | PreparedAction::IntersectionPolicy(_, _, clearance, _, _) => {
                            frame.capture_clearance(sim, &clearance.buildings);
                        }
                        _ => {}
                    }
                }
                prepared.commit(sim, construction, water)?;
                if let Some(purchase) = purchase {
                    let mut outcomes = sim.write::<CommandOutcomes>();
                    let index = outcomes.command_ranges.len();
                    outcomes.tile_purchases.insert(index, Ok(purchase));
                }
                Ok(())
            })
        };
        let rejection = result.err();
        if let Some(reason) = rejection {
            self.reject_unadmitted(sim, reason);
        } else if let Terraform {
            center,
            radius,
            slope,
            ..
        } = *self
        {
            crate::map_dynamic::transit::platforms_edited(
                &sim.resources,
                [Self::terraform_area(center, radius, slope)],
            );
        }
        rejection
    }

    /// The ground a terraform command may reshape.
    fn terraform_area(center: Vec2, radius: f32, slope: Option<(Vec3, Vec3)>) -> (Vec2, Vec2) {
        let (mut low, mut high) = (center, center);
        for point in std::iter::once(center).chain(slope.into_iter().flat_map(|(a, b)| [a.xy(), b.xy()])) {
            (low, high) = (low.min(point), high.max(point));
        }
        let reach = Vec2::splat(radius.max(0.0));
        (low - reach, high + reach)
    }

    fn terraform_error(error: WaterEditError) -> Rejection {
        match error {
            WaterEditError::InvalidInput | WaterEditError::OutOfBounds => {
                Rejection::InvalidTerraform
            }
            WaterEditError::Limit => Rejection::WaterWorkLimit,
            WaterEditError::OccupiedFootprint { .. } => Rejection::WetFootprint,
            WaterEditError::LandDenied(reason) => Rejection::LandDenied(reason),
            _ => Rejection::WaterTerrainConflict,
        }
    }

    fn is_district_command(&self) -> bool {
        matches!(
            self,
            DistrictCreate { .. }
                | DistrictPaint { .. }
                | DistrictSetPolicy { .. }
                | DistrictEdit { .. }
                | DistrictRemove { .. }
        )
    }

    // Only state-independent checks belong on the wire. Ownership, district
    // existence and affordability depend on earlier commands in the batch.
    pub(crate) fn validate_district_wire(&self) -> Result<(), Rejection> {
        match self {
            DistrictCreate { name, color } | DistrictEdit { name, color, .. } => {
                validate_district_name(name)?;
                validate_district_color(*color)
            }
            DistrictPaint { area, .. } => validate_district_paint_area(area),
            DistrictSetPolicy { policy, .. } => validate_district_policy(*policy),
            _ => Ok(()),
        }
    }

    pub(crate) fn wire_descriptors(&self) -> usize {
        let lanes =
            |pattern: &LanePattern| pattern.lanes_forward.len() + pattern.lanes_backward.len();
        let nested = match self {
            MapMakeConnection { pat, .. } | MapReplaceConnection { pat, .. } => lanes(pat),
            MapUpgradeRoad {
                change: RoadUpgrade::Replace(pat) | RoadUpgrade::TramEdit(pat),
                ..
            } => lanes(pat),
            MapSetJunctionRules { rules, .. } => rules.approaches().len() + rules.forbidden().len(),
            MapMakeMultipleConnections(projects, links) => {
                projects.len()
                    + links.len()
                    + links.iter().map(|link| lanes(&link.3)).sum::<usize>()
            }
            MapBuildSpecialBuilding {
                zone: Some(zone), ..
            }
            | UpdateZone { zone, .. } => zone.poly.len(),
            SpawnTrain { wagons, .. } => wagons.len(),
            TransitCreateLine { stops } | TransitEditLine { stops, .. } => stops.len(),
            TransitCreateRailLine { calls, consist, .. } => {
                calls.len().saturating_add(consist.len())
            }
            DistrictPaint { .. } => PAINT_WIRE_DESCRIPTORS,
            EditWater(WaterEdit::CarveRiver { polyline, .. }) => polyline.points().len(),
            EditWater(WaterEdit::FillLake { basin, .. }) => basin.points().len(),
            _ => 0,
        };
        1 + nested
    }

    pub(crate) fn wire_error(&self) -> Option<Result<Rejection, WaterEditError>> {
        if let EditWater(edit) = self {
            return crate::map::validate_water_edit_wire(edit).err().map(Err);
        }
        if matches!(self, MapMakeMultipleConnections(projects, links)
            if projects.len() > MAX_WIRE_COMMANDS || links.len() > MAX_WIRE_COMMANDS)
        {
            return Some(Ok(Rejection::WaterWorkLimit));
        }
        let finite_pattern = |pattern: &LanePattern| {
            pattern.lanes_forward.len() <= 32
                && pattern.lanes_backward.len() <= 32
                && pattern
                    .lanes_forward
                    .iter()
                    .chain(&pattern.lanes_backward)
                    .all(|(_, speed)| speed.is_finite())
        };
        let finite_zone = |zone: &Zone| {
            zone.poly.len() <= MAX_ZONE_VERTICES
                && zone.poly.as_slice().iter().all(|point| point.is_finite())
                && zone.area.is_finite()
        };
        let fits = match self {
            Terraform {
                center,
                radius,
                amount,
                level,
                slope,
                ..
            } => {
                let finite = center.is_finite()
                    && radius.is_finite()
                    && amount.is_finite()
                    && level.is_finite()
                    && slope.is_none_or(|(from, to)| from.is_finite() && to.is_finite());
                return (!finite).then_some(Ok(Rejection::InvalidTerraform));
            }
            MapMakeConnection {
                from,
                to,
                inter,
                pat,
            }
            | MapReplaceConnection {
                from,
                to,
                inter,
                pat,
                ..
            } => {
                from.pos.is_finite()
                    && to.pos.is_finite()
                    && in_road_domain(from.pos.xy())
                    && in_road_domain(to.pos.xy())
                    && inter.is_none_or(in_road_domain)
                    && finite_pattern(pat)
            }
            MapUpgradeRoad {
                change: RoadUpgrade::Replace(pattern) | RoadUpgrade::TramEdit(pattern),
                ..
            } => {
                if pattern
                    .lanes_forward
                    .len()
                    .saturating_add(pattern.lanes_backward.len())
                    > 32
                {
                    return Some(Ok(Rejection::RoadWorkLimit));
                }
                // Finite domain and pattern validation run in the checked planner.
                finite_pattern(pattern)
            }
            MapMakeMultipleConnections(projects, links) => {
                projects
                    .iter()
                    .all(|project| project.pos.is_finite() && in_road_domain(project.pos.xy()))
                    && links.iter().all(|(_, _, elbow, pattern)| {
                        elbow.is_none_or(in_road_domain) && finite_pattern(pattern)
                    })
            }
            MapMakeWalkingPath { control, .. } => control
                .is_none_or(|[x, y]| in_road_domain(Vec2::new(x as f32 * 0.01, y as f32 * 0.01))),
            MapUpdateIntersectionPolicy { turn, .. } | MapConvertRoundabout { turn, .. } => turn
                .roundabout
                .is_none_or(|policy| policy.radius.is_finite()),
            MapBuildSpecialBuilding {
                zone: Some(zone), ..
            }
            | UpdateZone { zone, .. }
                if !zone.filldir.is_finite() =>
            {
                return Some(Ok(Rejection::InvalidZone));
            }
            MapBuildSpecialBuilding { pos, gen, zone, .. } => {
                let finite_gen = match gen {
                    BuildingGen::House | BuildingGen::Farm => true,
                    BuildingGen::CenteredDoor { vertical_factor } => vertical_factor.is_finite(),
                    BuildingGen::NoWalkway { door_pos } => door_pos.is_finite(),
                };
                finite_gen
                    && pos.corners.iter().all(|point| point.is_finite())
                    && zone.as_ref().is_none_or(finite_zone)
            }
            MapLoadTestField { pos, spacing, .. } => pos.is_finite() && spacing.is_finite(),
            UpdateZone { zone, .. } => finite_zone(zone),
            SetGameTime(time) => time.is_valid_calendar_edit(),
            ZonePaint {
                area,
                kind,
                density,
            } => {
                let result = ZoneGrid::paint_replacement(*kind, *density)
                    .and_then(|_| ZoneGrid::validate_paint_area(area));
                return result.err().map(|error| Ok(error.into()));
            }
            SetTaxRate {
                zone,
                rate_permille,
            } => {
                return Self::validate_tax_rate(*zone, *rate_permille).err().map(Ok);
            }
            AddTrain { dist, .. } => dist.is_finite(),
            SpawnTrain { dist, wagons, .. } => dist.is_finite() && wagons.len() <= MAX_WAGONS,
            TransitAddStop { pos, dir } => pos.is_finite() && dir.is_finite(),
            TransitAddTramStop { pos, dir } => pos.is_finite() && dir.is_finite(),
            TransitAddRailPlatform { platform } => {
                platform.offset.is_finite() && platform.length.is_finite()
            }
            DistrictCreate { .. }
            | DistrictEdit { .. }
            | DistrictPaint { .. }
            | DistrictSetPolicy { .. }
            | DistrictRemove { .. } => return self.validate_district_wire().err().map(Ok),
            TransitSetRailSchedule { .. } => true,
            TransitCreateRailLine { calls, consist, .. } => {
                calls.len() <= MAX_LINE_STOPS && consist.len() <= MAX_PASSENGER_STOCK
            }
            TransitCreateLine { stops } | TransitEditLine { stops, .. } => {
                stops.len() <= MAX_LINE_STOPS
            }
            SendMessage { message } => {
                let color = message.color;
                [color.r, color.g, color.b, color.a]
                    .into_iter()
                    .all(f32::is_finite)
            }
            Init(_)
            | MapRemoveIntersection(_)
            | MapRemoveRoad(_)
            | MapStartDemolition { .. }
            | MapRetrofitFireApron { .. }
            | MapRetrofitServiceAccess { .. }
            | MapBuildHouse(_)
            | SpawnRandomCars { .. }
            | MapLoadParis
            | TransitRemoveStop { .. }
            | TransitRemoveLine { .. }
            | TransitSetVehicles { .. }
            | TransitSetFare { .. }
            | SetWarehousePolicy { .. }
            | SetFreightTerminalPolicy { .. }
            | SetWarehouseRestock { .. }
            | SetLotLayout(_)
            | MapSetJunctionRules { .. }
            | MapUpgradeRoad {
                change: RoadUpgrade::ReverseOneWay,
                ..
            }
            | MapPlaceParkingGarage { .. }
            | MapPlaceParkingLot { .. }
            | MapForceParkingLot { .. }
            | SetBuildingParkingOpen { .. }
            | BuyTile { .. } => true,
            MapRemoveBuilding(_) => true,
            RemoveProp { model, name, .. } => {
                crate::map::RemovedProps::valid_model(model)
                    && crate::map::RemovedProps::valid_name(name)
            }
            RestoreProps { .. } => true,
            MoveBuilding {
                destination: BuildingMove::Site { center, facing, .. },
                ..
            } => {
                in_road_domain(*center)
                    && facing.is_finite()
                    && (0.99..=1.01).contains(&facing.mag2())
            }
            MoveBuilding {
                destination: BuildingMove::Garage { .. },
                ..
            }
            | ConstructionCheckpoint { .. }
            | UndoConstruction
            | RedoConstruction => true,
            EditWater(_) => unreachable!(),
        };
        (!fits).then_some(Ok(Rejection::InvalidCommandEncoding))
    }

    pub(crate) fn reject_wire(&self, sim: &Simulation, error: Result<Rejection, WaterEditError>) {
        match error {
            Ok(reason) => self.reject_unadmitted(sim, reason),
            Err(error) => {
                self.reject(sim, Rejection::water_error(&error));
                let mut outcomes = sim.write::<CommandOutcomes>();
                let index = outcomes.command_ranges.len();
                outcomes.water_edits.insert(index, Err(error));
            }
        }
    }

    pub(crate) fn admitted(&self, tiled: bool, water: &PrepareBudget) -> Result<(), Rejection> {
        if tiled {
            let fits = match self {
                MapMakeConnection { pat, .. } | MapReplaceConnection { pat, .. } => {
                    crate::map::wet_lane_count_fits(pat)
                }
                MapMakeMultipleConnections(projects, links) => {
                    projects.len() <= 512
                        && links.len() <= 256
                        && links
                            .iter()
                            .all(|(_, _, _, pattern)| crate::map::wet_lane_count_fits(pattern))
                }
                MapBuildSpecialBuilding {
                    zone: Some(zone), ..
                }
                | UpdateZone { zone, .. } => zone.poly.len() <= MAX_ZONE_VERTICES,
                SpawnTrain { wagons, .. } => wagons.len() <= MAX_WAGONS,
                TransitCreateLine { stops } | TransitEditLine { stops, .. } => {
                    stops.len() <= MAX_LINE_STOPS
                }
                _ => true,
            };
            return if fits {
                Ok(())
            } else {
                Err(LandDenial::WorkLimit.into())
            };
        }
        if water.guard_terraform {
            const MAX_WET_DESCRIPTORS: usize = 65_536;
            let fits = match self {
                MapMakeConnection { pat, .. } | MapReplaceConnection { pat, .. } => {
                    crate::map::wet_lane_count_fits(pat)
                }
                MapMakeMultipleConnections(projects, links) => {
                    let count = projects.len().saturating_add(links.len());
                    count <= MAX_WET_DESCRIPTORS
                        && links
                            .iter()
                            .try_fold(count, |count, (_, _, _, pattern)| {
                                let total = count
                                    .saturating_add(pattern.lanes_forward.len())
                                    .saturating_add(pattern.lanes_backward.len());
                                (total <= MAX_WET_DESCRIPTORS
                                    && crate::map::wet_lane_count_fits(pattern))
                                .then_some(total)
                            })
                            .is_some()
                }
                _ => true,
            };
            if !fits {
                return Err(Rejection::WaterWorkLimit);
            }
        }

        Ok(())
    }

    pub(crate) fn reject_unadmitted(&self, sim: &Simulation, reason: Rejection) {
        self.reject(sim, reason);
        if matches!(self, BuyTile { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.tile_purchases.insert(index, Err(reason));
        }
        if matches!(self, MapUpgradeRoad { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.road_edits.insert(index, Err(reason));
        }
        if matches!(self, MapSetJunctionRules { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.junction_edits.insert(index, Err(reason));
        }
        if matches!(self, MapStartDemolition { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.demolitions.insert(index, Err(reason));
        }
        if matches!(self, MapPlaceParkingGarage { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.parking_garages.insert(index, Err(reason));
        }
        if matches!(self, MapPlaceParkingLot { .. } | MapForceParkingLot { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.parking_lots.insert(index, Err(reason));
        }
        if matches!(self, MapMakeWalkingPath { .. }) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes.walking_paths.insert(index, Err(reason));
        }
        if matches!(self, EditWater(_)) {
            let mut outcomes = sim.write::<CommandOutcomes>();
            let index = outcomes.command_ranges.len();
            outcomes
                .water_edits
                .insert(index, Err(WaterEditError::Limit));
        }
    }

    pub(crate) fn reject(&self, sim: &Simulation, reason: Rejection) {
        sim.write::<CommandOutcomes>()
            .last
            .push((self.kind(), reason));
    }

    pub fn kind(&self) -> &'static str {
        match self {
            Init(_) => "Init",
            MapRemoveIntersection(_) => "MapRemoveIntersection",
            MapRemoveRoad(_) => "MapRemoveRoad",
            MapRemoveBuilding(_) => "MapRemoveBuilding",
            MapStartDemolition { .. } => "MapStartDemolition",
            MapRetrofitFireApron { .. } => "MapRetrofitFireApron",
            MapRetrofitServiceAccess { .. } => "MapRetrofitServiceAccess",
            MapBuildHouse(_) => "MapBuildHouse",
            Terraform { .. } => "Terraform",
            SendMessage { .. } => "SendMessage",
            SpawnRandomCars { .. } => "SpawnRandomCars",
            AddTrain { .. } => "AddTrain",
            SpawnTrain { .. } => "SpawnTrain",
            MapMakeConnection { .. } | MapReplaceConnection { .. } => "MapMakeConnection",
            MapMakeWalkingPath { .. } => "MapMakeWalkingPath",
            MapPlaceParkingGarage { .. } => "MapPlaceParkingGarage",
            MapPlaceParkingLot { .. } | MapForceParkingLot { .. } => "MapPlaceParkingLot",
            SetBuildingParkingOpen { .. } => "SetBuildingParkingOpen",
            MapMakeMultipleConnections(..) => "MapMakeMultipleConnections",
            MapUpdateIntersectionPolicy { .. } | MapConvertRoundabout { .. } => {
                "MapUpdateIntersectionPolicy"
            }
            MapBuildSpecialBuilding { .. } => "MapBuildSpecialBuilding",
            MapLoadParis => "MapLoadParis",
            MapLoadTestField { .. } => "MapLoadTestField",
            UpdateZone { .. } => "UpdateZone",
            SetGameTime(_) => "SetGameTime",
            ZonePaint { .. } => "ZonePaint",
            SetTaxRate { .. } => "SetTaxRate",
            TransitAddStop { .. } => "TransitAddStop",
            TransitAddRailPlatform { .. } => "TransitAddRailPlatform",
            TransitAddTramStop { .. } => "TransitAddTramStop",
            TransitCreateRailLine { .. } => "TransitCreateRailLine",
            TransitSetRailSchedule { .. } => "TransitSetRailSchedule",
            DistrictCreate { .. } => "DistrictCreate",
            DistrictPaint { .. } => "DistrictPaint",
            DistrictSetPolicy { .. } => "DistrictSetPolicy",
            DistrictEdit { .. } => "DistrictEdit",
            DistrictRemove { .. } => "DistrictRemove",
            TransitRemoveStop { .. } => "TransitRemoveStop",
            TransitCreateLine { .. } => "TransitCreateLine",
            TransitEditLine { .. } => "TransitEditLine",
            TransitRemoveLine { .. } => "TransitRemoveLine",
            TransitSetVehicles { .. } => "TransitSetVehicles",
            TransitSetFare { .. } => "TransitSetFare",
            SetWarehousePolicy { .. } => "SetWarehousePolicy",
            SetFreightTerminalPolicy { .. } => "SetFreightTerminalPolicy",
            SetWarehouseRestock { .. } => "SetWarehouseRestock",
            SetLotLayout(_) => "SetLotLayout",
            EditWater(_) => "EditWater",
            BuyTile { .. } => "BuyTile",
            MapUpgradeRoad { .. } => "MapUpgradeRoad",
            MapSetJunctionRules { .. } => "MapSetJunctionRules",
            ConstructionCheckpoint { .. } => "ConstructionCheckpoint",
            UndoConstruction => "UndoConstruction",
            RedoConstruction => "RedoConstruction",
            MoveBuilding { .. } => "MoveBuilding",
            RemoveProp { .. } => "RemoveProp",
            RestoreProps { .. } => "RestoreProps",
        }
    }

    fn validate_tax_rate(zone: ZoneKind, rate_permille: u16) -> Result<(), Rejection> {
        if !zone.is_taxable() {
            return Err(Rejection::UnsupportedTax(zone));
        }
        if rate_permille > crate::economy::MAX_TAX_RATE_PERMILLE {
            return Err(Rejection::InvalidTaxRate);
        }
        Ok(())
    }

    fn admit_tram(&self, sim: &Simulation, _batch: &mut PrepareBudget) -> Result<(), Rejection> {
        let tram = match self {
            TransitAddTramStop { .. }
            | MapUpgradeRoad {
                change: RoadUpgrade::TramEdit(_),
                ..
            } => true,
            MapMakeConnection { pat, .. } | MapReplaceConnection { pat, .. } => pat.has_tram(),
            MapUpgradeRoad { road, change, .. } => {
                matches!(change, RoadUpgrade::Replace(pattern) if pattern.has_tram())
                    || sim.map().get(*road).is_some_and(|road| {
                        road.lanes_iter().any(|(_, kind)| kind.is_tram())
                    })
            }
            MapMakeMultipleConnections(_, links) => links.iter().any(|(_, _, _, pat)| pat.has_tram()),
            _ => transit::requires_tram_admission(sim, self),
        };
        if !tram {
            return Ok(());
        }
        let enabled = transit::tram_enabled();
        #[cfg(test)]
        let enabled = enabled || TEST_TRAM_COMMANDS.get();
        if !enabled {
            return Err(Rejection::TransitNotImplemented);
        }
        can_build(sim, BuildCapability::BusService).map_err(|lock| Rejection::Locked {
            milestone: lock.milestone,
        })?;
        let options = |pattern: &LanePattern| {
            crate::map::validate_tram_options(pattern).map_err(|_| Rejection::InvalidRoadPattern)
        };
        match self {
            MapMakeConnection { pat, .. } | MapReplaceConnection { pat, .. } => options(pat),
            MapMakeMultipleConnections(_, links) => {
                links.iter().try_for_each(|link| options(&link.3))
            }
            MapUpgradeRoad {
                change: RoadUpgrade::TramEdit(pattern),
                ..
            } => options(pattern),
            MapUpgradeRoad {
                change: RoadUpgrade::Replace(_),
                ..
            } => Err(Rejection::InvalidRoadPattern),
            _ => Ok(()),
        }
    }

    fn validate_progression(&self, sim: &Simulation, batch: &mut PrepareBudget) -> Result<(), Rejection> {
        self.admit_tram(sim, batch)?;
        let capability = match self {
            MapBuildSpecialBuilding { kind: BuildingKind::GoodsCompany(id), .. } => {
                BuildCapability::Prototype(*id)
            }
            // Rail freight connectors are available at the start.
            ZonePaint {
                kind: Some(_),
                density,
                ..
            } if *density != Density::Low => BuildCapability::ZoneDensity(*density),
            TransitSetVehicles { line, .. }
                if sim
                    .read::<crate::map_dynamic::transit::RailTransit>()
                    .lines
                    .contains_key(line) =>
            {
                return Ok(());
            }
            TransitCreateLine { .. } | TransitSetVehicles { n: 1.., .. } => {
                BuildCapability::BusService
            }
            _ => return Ok(()),
        };
        can_build(sim, capability).map_err(|lock| Rejection::Locked {
            milestone: lock.milestone,
        })
    }

    fn warehouse_company(sim: &Simulation, building: BuildingID) -> Result<CompanyID, Rejection> {
        let map = sim.map();
        let site = map.get(building).ok_or(Rejection::MissingReference)?;
        let Some(id) = site.kind.as_goods_company() else {
            return Err(Rejection::InvalidWarehouse);
        };
        let Some(SoulID::GoodsCompany(owner)) = sim.read::<BuildingInfos>().owner(building) else {
            return Err(Rejection::InvalidWarehouse);
        };
        let company = sim.world().companies.get(owner).ok_or(Rejection::MissingReference)?;
        if company.comp.building != building
            || company.comp.proto != id
            || try_prototype(id).is_none_or(|proto| proto.storage.is_none())
        {
            return Err(Rejection::InvalidWarehouse);
        }
        Ok(owner)
    }

    fn validate(&self, map: &Map) -> Result<(), Rejection> {
        let exists = match self {
            MapStartDemolition { site, .. }
            | MapRetrofitFireApron { site, .. }
            | MapRetrofitServiceAccess { site, .. } => map.get(*site).is_some(),
            RemoveProp { building, .. } | RestoreProps { building } => {
                if map.get(*building).is_none() {
                    return Err(Rejection::MissingReference);
                }
                map.authorize_land_effects(PreparedEffects::Building(*building))?;
                true
            },
            MapUpgradeRoad { road, .. } => map.get(*road).is_some(),
            MapSetJunctionRules { junction, .. } => map.get(*junction).is_some(),
            MapRemoveIntersection(id) | MapUpdateIntersectionPolicy { inter: id, .. }
            | MapConvertRoundabout { inter: id, .. } => {
                map.get(*id).is_some()
            }
            MapRemoveRoad(id) => map.get(*id).is_some(),
            MapRemoveBuilding(id) => {
                let site = map.get(*id).ok_or(Rejection::MissingReference)?;
                if !matches!(site.kind, BuildingKind::ParkingGarage(_) | BuildingKind::ParkingLot { .. }) {
                    return Err(Rejection::LegacyBuildingRemoval);
                }
                map.authorize_building_removal(*id)?;
                true
            }
            MapLoadParis | MapLoadTestField { .. } | SpawnRandomCars { .. }
                if map.land_ownership().is_tiled() =>
            {
                return Err(LandDenial::ForbiddenOperation.into());
            }
            MapLoadParis | MapLoadTestField { .. } if map.has_junction_rules() || !map.service_frontages.is_empty() => {
                return Err(Rejection::RoadTopologyUnavailable);
            }
            SetLotLayout(layout)
                if map.land_ownership().is_tiled() && *layout != map.lot_layout() =>
            {
                return Err(LandDenial::ForbiddenOperation.into());
            }
            SetWarehousePolicy { building, .. }
            | SetFreightTerminalPolicy {
                terminal: Endpoint { building, .. },
                ..
            }
            | SetWarehouseRestock {
                depot: Endpoint { building, .. },
                ..
            } => {
                if map.get(*building).is_none() {
                    return Err(Rejection::MissingReference);
                }
                map.authorize_land_effects(PreparedEffects::Building(*building))?;
                true
            }
            MapLoadParis | MapLoadTestField { .. }
                if map.environment().has_water_configuration() =>
            {
                return Err(Rejection::WaterConfigured);
            }
            MapBuildHouse(id) => {
                let lot = map.get(*id).ok_or(Rejection::MissingReference)?;
                if map.service_apron_overlaps(&lot.shape) {
                    return Err(Rejection::BuildingOverlap);
                }
                map.authorize_land_effects(PreparedEffects::Lot(*id))?;
                map.authorize_new_building(&lot.shape, BuildingGen::House, None, Some(lot.parent))?;
                let height = map.environment().height(lot.shape.center()).unwrap_or(0.0);
                map.authorize_building_grade(lot.shape, height)?;
                if !Building::dry_footprint(map.environment(), &lot.shape, None) {
                    return Err(Rejection::WetFootprint);
                }
                map.get(lot.parent).is_some()
            }
            Terraform {
                center,
                radius,
                amount,
                level,
                slope,
                ..
            } => {
                const MAX_RADIUS: f32 = 2_000.0;
                const MAX_AMOUNT: f32 = 2_000.0;
                if !center.is_finite()
                    || !((0.0..=MAX_RADIUS).contains(radius) && *radius > 0.0)
                    || !(-MAX_AMOUNT..=MAX_AMOUNT).contains(amount)
                    || !level.is_finite()
                    || slope.is_some_and(|(start, end)| {
                        let length = start.xy().distance2(end.xy());
                        !start.is_finite()
                            || !end.is_finite()
                            || !length.is_finite()
                            || length == 0.0
                    })
                {
                    return Err(Rejection::InvalidTerraform);
                }
                true
            }
            SpawnRandomCars { n_cars } if *n_cars > 1_000 => {
                return Err(Rejection::TooManyRandomCars)
            }
            SpawnTrain { wagons, lane, dist } => {
                let lane = map.get(*lane).ok_or(Rejection::MissingReference)?;
                if lane.kind != LaneKind::Rail
                    || !dist.is_finite()
                    || !(0.0..=lane.points.length()).contains(dist)
                    || wagons.is_empty()
                    || wagons
                        .iter()
                        .try_fold(0u32, |mass, &id| mass.checked_add(try_prototype(id)?.mass))
                        .is_none_or(|mass| mass == 0)
                {
                    return Err(Rejection::InvalidTrain);
                }
                if map.land_ownership().is_tiled() {
                    map.authorize_player_train(wagons, lane, *dist)?;
                }
                true
            }
            MapBuildSpecialBuilding {
                pos,
                kind,
                gen,
                zone,
                connected_road,
            } => {
                if kind.is_mixed_growable() || !Building::valid_footprint(pos, *gen) {
                    return Err(Rejection::InvalidBuilding);
                }
                let zoneable = match *kind {
                    BuildingKind::SiteRemnant => return Err(Rejection::InvalidBuilding),
                    BuildingKind::GoodsCompany(id) => {
                        let proto = try_prototype(id).ok_or(Rejection::MissingReference)?;
                        if id.is_growable() {
                            return Err(Rejection::InvalidBuilding);
                        }
                        if id.is_service() {
                            let road = connected_road
                                .and_then(|road| map.get(road))
                                .ok_or(Rejection::MissingReference)?;
                            let door = Building::door_position(pos, *gen, map.environment());
                            let snap_distance = proto.size.diag() * 0.5 + road.width * 0.5;
                            let nearest = road.points().project(door);
                            if !door.is_close(nearest, snap_distance) {
                                return Err(Rejection::InvalidBuilding);
                            }
                        }
                        proto.zone.is_some()
                    }
                    BuildingKind::RailFreightStation(id) => {
                        try_prototype(id).ok_or(Rejection::MissingReference)?;
                        false
                    }
                    BuildingKind::TrainStation => {
                        let road = connected_road
                            .and_then(|id| map.get(id))
                            .filter(|road| {
                                road.lanes_iter().any(|(_, kind)| kind == LaneKind::Walking)
                            })
                            .ok_or(Rejection::InvalidBuilding)?;
                        let door = Building::door_position(pos, *gen, map.environment());
                        if road.points().project(door).distance(door) > 40.0 {
                            return Err(Rejection::InvalidBuilding);
                        }
                        false
                    }
                    BuildingKind::House
                    | BuildingKind::ExternalTrading
                    | BuildingKind::ParkingGarage(_)
                    | BuildingKind::ParkingLot { .. } => {
                        return Err(Rejection::InvalidBuilding);
                    }
                };
                if zoneable != zone.is_some()
                    || zone
                        .as_ref()
                        .is_some_and(|zone| zone.validated_area().is_none())
                {
                    return Err(Rejection::InvalidZone);
                }
                true
            }
            UpdateZone { building, zone } => {
                let b = map.get(*building).ok_or(Rejection::MissingReference)?;
                if b.zone.is_none()
                    || b.kind
                        .as_goods_company()
                        .and_then(try_prototype)
                        .is_none_or(|proto| proto.zone.is_none())
                    || zone.validated_area().is_none()
                {
                    return Err(Rejection::InvalidZone);
                }
                map.authorize_zone_change(*building, zone)?;
                if !Building::dry_footprint(map.environment(), &b.obb, Some(zone)) {
                    return Err(Rejection::WetFootprint);
                }
                true
            }
            ZonePaint {
                area,
                kind,
                density,
            } => {
                ZoneGrid::eligible_paint_cells(map, area, *kind, *density)?;
                true
            }
            SetTaxRate {
                zone,
                rate_permille,
            } => {
                Self::validate_tax_rate(*zone, *rate_permille)?;
                true
            }
            Init(_)
            | BuyTile { .. }
            | MapMakeConnection { .. }
            | MapReplaceConnection { .. }
            | MapMakeWalkingPath { .. }
            | MapPlaceParkingGarage { .. }
            | MapPlaceParkingLot { .. }
            | MapForceParkingLot { .. }
            | SetBuildingParkingOpen { .. }
            | MapMakeMultipleConnections(..)
            | EditWater(_)
            | SendMessage { .. }
            | SpawnRandomCars { .. }
            | AddTrain { .. }
            | MapLoadParis
            | MapLoadTestField { .. }
            | SetGameTime(_)
            | SetLotLayout(_)
            | TransitAddStop { .. }
            | TransitAddTramStop { .. }
            | TransitAddRailPlatform { .. }
            | TransitCreateRailLine { .. }
            | TransitSetRailSchedule { .. }
            | TransitRemoveStop { .. }
            | TransitCreateLine { .. }
            | TransitEditLine { .. }
            | TransitRemoveLine { .. }
            | TransitSetVehicles { .. }
            | TransitSetFare { .. }
            | ConstructionCheckpoint { .. }
            | UndoConstruction
            | RedoConstruction
            | MoveBuilding { .. }
            | DistrictCreate { .. }
            | DistrictPaint { .. }
            | DistrictSetPolicy { .. }
            | DistrictEdit { .. }
            | DistrictRemove { .. } => true,
        };
        if exists {
            Ok(())
        } else {
            Err(Rejection::MissingReference)
        }
    }

    /// Run the validation and cost checks used before applying a special building.
    pub fn validate_and_price(&self, sim: &Simulation) -> Result<Money, Rejection> {
        Ok(self.preview(sim)?.cost)
    }

    /// Whether parking entrances and the cars using them allow this edit. Much cheaper than a
    /// full preview, so tools can show the reason as the pointer moves.
    pub fn check_access(&self, sim: &Simulation) -> Result<(), Rejection> {
        if matches!(self, MapReplaceConnection { .. }) {
            return self.preview(sim).map(|_| ());
        }
        let mut budget = PrepareBudget::new(&[self], sim.map().environment());
        self.guard_driveways(sim, &mut budget.remaining)
    }

    pub fn preview(&self, sim: &Simulation) -> Result<ActionPreview, Rejection> {
        self.preview_with_work_limit(sim, MAX_WATER_BATCH_WORK)
    }

    pub fn preview_with_work_limit(
        &self,
        sim: &Simulation,
        work_limit: usize,
    ) -> Result<ActionPreview, Rejection> {
        self.preview_internal(sim, work_limit, None)
    }

    pub fn preview_with_water_siting(
        &self,
        sim: &Simulation,
        siting: crate::map::WaterSitingProof,
    ) -> Result<ActionPreview, Rejection> {
        if !matches!(self, MapBuildSpecialBuilding { .. }) {
            return Err(Rejection::WaterWorkLimit);
        }
        self.preview_internal(sim, MAX_WATER_BATCH_WORK, Some(siting))
    }

    fn preview_internal(
        &self,
        sim: &Simulation,
        work_limit: usize,
        siting: Option<crate::map::WaterSitingProof>,
    ) -> Result<ActionPreview, Rejection> {
        if let Some(error) = self.wire_error() {
            return Err(error.unwrap_or_else(|error| Rejection::water_error(&error)));
        }
        let map = sim.map();
        let mut budget = PrepareBudget::new(&[self], map.environment());
        budget.remaining = budget.remaining.min(work_limit);
        budget.preview_topology = true;
        budget.preview_siting = siting;
        self.guard_driveways(sim, &mut budget.remaining)?;
        self.admitted(map.land_ownership().is_tiled(), &budget)?;
        drop(map);
        match self {
            ConstructionCheckpoint { .. } | UndoConstruction | RedoConstruction => {
                Ok(ActionPreview::priced(Money::ZERO))
            }
            MapStartDemolition { site, quote } => Ok(ActionPreview::priced(
                prepare_demolition(sim, *site, *quote, &mut budget.remaining)?,
            )),
            EditWater(edit) => {
                let water = sim
                    .preview_water_edit(edit)
                    .map_err(|error| Rejection::water_error(&error))?;
                Ok(ActionPreview {
                    water: Some(water),
                    ..ActionPreview::priced(Money::ZERO)
                })
            }
            Terraform {
                kind,
                center,
                radius,
                amount,
                level,
                slope,
            } if sim.map().needs_topology_preparation() => {
                let map = sim.map();
                let prepared = map
                    .environment()
                    .prepare_water_terraform(
                        sim.read::<GameTime>().tick,
                        *kind,
                        *center,
                        *radius,
                        *amount,
                        *level,
                        *slope,
                    )
                    .map_err(Self::terraform_error)?;
                sim.read::<crate::transportation::DrivewayTraffic>()
                    .guard_water(&prepared, &mut budget.remaining)
                    .map_err(Self::terraform_error)?;
                let water = map
                    .preview_prepared_water(&prepared, &sim.read::<ZoneGrid>())
                    .map_err(Self::terraform_error)?;
                Ok(ActionPreview {
                    water: Some(water),
                    ..ActionPreview::priced(Money::ZERO)
                })
            }
            MapMakeMultipleConnections(..) => Err(Rejection::InvalidConnection),
            _ => match self.prepare_single(sim, &mut budget)? {
                PreparedAction::Purchase(purchase, _) => Ok(ActionPreview::priced(purchase.paid)),
                PreparedAction::Paint(paint) => Ok(ActionPreview {
                    paint: Some(paint),
                    ..ActionPreview::priced(Money::ZERO)
                }),
                PreparedAction::DistrictEdit(edit) => Ok(ActionPreview::priced(edit.cost())),
                PreparedAction::Connection {
                    topology,
                    cost,
                    clearance,
                    total,
                    quote,
                    ..
                } => {
                    let mut road = topology.preview;
                    Self::add_road_frontage_preview(
                        sim,
                        &mut road.topology,
                        budget.remaining,
                    );
                    Ok(ActionPreview {
                        road: Some(road),
                        road_cost: Some(cost),
                        clearance,
                        replacement_quote: quote,
                        ..ActionPreview::priced(total)
                    })
                }
                PreparedAction::IntersectionPolicy(
                    _,
                    mut junction_placement,
                    clearance,
                    cost,
                    footprint,
                ) => {
                    if let Some(placement) = &mut junction_placement {
                        Self::add_road_frontage_preview(
                            sim,
                            &mut placement.topology,
                            budget.remaining,
                        );
                    }
                    Ok(ActionPreview {
                        junction_placement,
                        clearance,
                        roundabout_quote: footprint.map(|(_, quote, _)| quote),
                        ..ActionPreview::priced(cost)
                    })
                }
                PreparedAction::WalkingPath {
                    path: prepared,
                    cost,
                    ..
                } => {
                    let mut road = prepared.preview();
                    Self::add_road_frontage_preview(
                        sim,
                        &mut road.topology,
                        budget.remaining,
                    );
                    Ok(ActionPreview {
                        road: Some(road),
                        road_cost: Some(cost),
                        ..ActionPreview::priced(cost.total())
                    })
                }
                PreparedAction::RoadEdit(prepared) => {
                    Ok(ActionPreview::priced(prepared.preview.cost))
                }
                PreparedAction::JunctionEdit(prepared) => {
                    Ok(ActionPreview::priced(prepared.preview.cost))
                }
                PreparedAction::SpecialBuilding(_, fire_apron, cost) => Ok(ActionPreview {
                    fire_apron,
                    ..ActionPreview::priced(cost)
                }),
                PreparedAction::RetrofitFireApron(_, fire_apron, cost) => Ok(ActionPreview {
                    fire_apron: Some(fire_apron),
                    ..ActionPreview::priced(cost)
                }),
                PreparedAction::ParkingFacility {
                    cost, clearance, ..
                } => Ok(ActionPreview {
                    clearance,
                    ..ActionPreview::priced(cost)
                }),
                PreparedAction::RetrofitGarbageAccess(_, _, cost)
                | PreparedAction::Move { cost, .. }
                | PreparedAction::Command(_, cost)
                | PreparedAction::Transit(_, _, cost) => Ok(ActionPreview::priced(cost)),
            },
        }
    }

    fn add_road_frontage_preview(
        sim: &Simulation,
        preview: &mut crate::map::RoadTopologyPreview,
        remaining: usize,
    ) {
        use geom::Shape;

        if preview.limited {
            return;
        }
        let mut work = remaining.saturating_sub(preview.work_used);
        let result = (|| -> Result<(), WaterEditError> {
            let map = sim.map();
            let zone = sim.read::<ZoneGrid>();
            if !zone.cells().is_empty() {
                for &id in &preview.removed_lots {
                    let lot = &map.lots()[id];
                    let size = lot.shape.bbox().size() / crate::map::ZONE_CELL_SIZE;
                    let cells =
                        (size.x.ceil() as usize + 1).saturating_mul(size.y.ceil() as usize + 1);
                    crate::map::spend_water_work(&mut work, cells)?;
                    if zone.lot_zone(&lot.shape).is_some() {
                        preview.zoned_lots.insert(id);
                    }
                }
            }
            preview.parking_entrances = sim
                .read::<crate::transportation::DrivewayTraffic>()
                .properties
                .affected_entrances(&map, &preview.changed_roads, &mut work)?;
            Ok(())
        })();
        preview.limited = result.is_err();
    }

    /// Validate a source before the move tool starts a placement gesture.
    pub fn movable_building(
        sim: &Simulation,
        building: BuildingID,
    ) -> Result<BuildingKind, Rejection> {
        let kind = Self::check_move_source(sim, building)?;
        let mut remaining = MAX_WATER_BATCH_WORK;
        sim.map()
            .prepare_building_removal(building, &mut remaining)?;
        Ok(kind)
    }

    fn check_move_source(
        sim: &Simulation,
        building: BuildingID,
    ) -> Result<BuildingKind, Rejection> {
        let map = sim.map();
        let site = map.get(building).ok_or(Rejection::MissingReference)?;
        let kind = site.kind;
        if !matches!(kind, BuildingKind::ParkingGarage(_))
            && !kind.as_goods_company().is_some_and(|id| {
                !id.is_growable() && try_prototype(prototypes::ServiceID::from(id)).is_some()
            })
        {
            return Err(Rejection::BuildingCannotMove);
        }
        crate::souls::lifecycle::check_site_move(sim, building)?;
        Ok(kind)
    }

    fn prepare_move(
        sim: &Simulation,
        source: BuildingID,
        destination: BuildingMove,
        budget: &mut PrepareBudget,
    ) -> Result<PreparedAction<'static>, Rejection> {
        let kind = Self::check_move_source(sim, source)?;
        let map = sim.map();
        let removal = map.prepare_building_removal(source, &mut budget.remaining)?;
        let site = map.get(source).ok_or(Rejection::MissingReference)?;
        let mut aprons = None;
        let mut parking = None;
        let (target, price, removal_cost) = match (kind, destination) {
            (BuildingKind::ParkingGarage(kind), BuildingMove::Garage { entrance }) => {
                let (target, layout) =
                    map.prepare_parking_garage(kind, entrance, &mut budget.remaining)?;
                Self::check_parking_facility(sim, &layout, &BTreeSet::new(), Some(source), budget)?;
                parking = Some(layout);
                (target, kind.cost(), Money::ZERO)
            }
            (
                BuildingKind::GoodsCompany(id),
                BuildingMove::Site {
                    center,
                    facing,
                    frontage,
                },
            ) => {
                let old_center = site.obb.center();
                let old_facing = site.obb.axis()[1].normalize();
                let rotation =
                    Vec2::new(old_facing.dot(facing), old_facing.cross(facing)).normalize();
                let relocate = |point: Vec2| center + (point - old_center).rotated_by(rotation);
                let footprint = OBB::new_corners(site.obb.corners.map(relocate));
                let road = frontage.and_then(|id| map.get(id)).ok_or(Rejection::MissingReference)?;
                if crate::map::special_placement::placement_overlap(&map, road, footprint).is_some() {
                    return Err(Rejection::BuildingOverlap);
                }
                let zone = site.zone.clone().map(|mut zone| {
                    for point in &mut zone.poly.0 {
                        *point = relocate(*point);
                    }
                    zone.filldir = zone.filldir.rotated_by(rotation);
                    zone
                });
                let proto = try_prototype(id).ok_or(Rejection::InvalidBuilding)?;
                let placement = MapBuildSpecialBuilding {
                    pos: footprint,
                    kind,
                    gen: proto.bgen,
                    zone,
                    connected_road: frontage,
                };
                placement.guard_driveways(sim, &mut budget.remaining)?;
                let PreparedAction::SpecialBuilding(target, fire_apron, price) =
                    placement.prepare_single_replacing(sim, budget, Some(source))?
                else {
                    unreachable!("service placement always prepares a special building");
                };
                if let Some(first) = fire_apron {
                    aprons = Some(crate::services::fire::prepare_relocation(
                        sim, source, *first, footprint, &mut budget.remaining,
                    )?);
                }
                let removal = crate::souls::demolition::demolition_quote(sim, source)?
                    .quote
                    .price;
                (target, price, removal)
            }
            _ => return Err(Rejection::BuildingCannotMove),
        };
        let cost = Self::affordable_cost(
            sim,
            price
                .inner()
                .checked_add(removal_cost.inner())
                .map(Money::new_inner),
        )?;
        Ok(PreparedAction::Move {
            site: source,
            source: removal,
            target,
            aprons,
            parking,
            cost,
        })
    }

    fn is_garbage_site(sim: &Simulation, site: BuildingID) -> bool {
        sim.map().get(site)
            .and_then(|building| building.kind.as_goods_company())
            .and_then(|id| try_prototype(prototypes::ServiceID::from(id)))
            .is_some_and(|service| service.waste.is_some())
    }

    fn live_garbage_access(
        sim: &Simulation,
        site: BuildingID,
        remaining: &mut usize,
    ) -> Result<(crate::map::CurbAnchor, u64, crate::garbage::GarbageAccess, Money), Rejection> {
        use common::saveload::{Bincode, Encoder};
        let allowance = (*remaining).min(APRON_WORK);
        let mut work = AccessBudget(allowance);
        let access = crate::services::garbage::prepare_access(sim, site, &mut work);
        *remaining -= allowance - work.0;
        let access = access.map_err(Rejection::ServiceAccess)?;
        let first = &access.bays[0].1;
        let Some(PathEndpoint::Sidewalk(anchor)) = sim.map().pick_path_attachment(first.road.into(), first.bay.pos)
        else {
            return Err(Rejection::ServiceAccess(AccessError::MissingSidewalk));
        };
        let quote = common::hash_iter(Bincode::encode(&(site, anchor, &access)).expect("serializable access quote"));
        let spaces: usize = if access.replacement {
            0
        } else {
            access.bays.iter().map(|(_, apron)| apron.parking_displacements.len()).sum()
        };
        Ok((anchor, quote, access, Money::new_bucks(20 * spaces as i64)))
    }

    /// Quote the current curb work for an existing service building.
    pub fn quote_service_access(sim: &Simulation, site: BuildingID) -> Result<Self, Rejection> {
        let mut remaining = APRON_WORK;
        let (anchor, quote) = if Self::is_garbage_site(sim, site) {
            let (anchor, quote, _, _) = Self::live_garbage_access(sim, site, &mut remaining)?;
            (anchor, quote)
        } else {
            let (anchor, quote, _) = Self::live_service_access(sim, site, &mut remaining)?;
            (anchor, quote)
        };
        Ok(MapRetrofitServiceAccess {
            site,
            anchor,
            quote,
        })
    }

    fn live_service_access(
        sim: &Simulation,
        site: BuildingID,
        remaining: &mut usize,
    ) -> Result<(crate::map::CurbAnchor, u64, FireApronQuote), Rejection> {
        use common::saveload::{Bincode, Encoder};

        let map = sim.map();
        let building = map
            .get(site)
            .filter(|site| is_fire_station(site.kind))
            .ok_or(Rejection::ServiceAccess(AccessError::MissingStation))?;
        if commissioned_apron(sim, site).is_some() {
            return Err(Rejection::ServiceAccess(AccessError::AlreadyCommissioned));
        }
        let allowance = (*remaining).min(APRON_WORK);
        let mut work = AccessBudget(allowance);
        let apron = check_apron(
            sim,
            building.connected_road,
            building.door_pos,
            None,
            &mut work,
        );
        *remaining -= allowance - work.0;
        let apron = apron.map_err(Rejection::ServiceAccess)?;
        let Some(PathEndpoint::Sidewalk(anchor)) =
            map.pick_path_attachment(apron.road.into(), apron.bay.pos)
        else {
            return Err(Rejection::ServiceAccess(AccessError::MissingSidewalk));
        };
        let signature = common::hash_iter(Bincode::encode(&apron).expect("serializable apron"));
        let curb_spaces = apron.parking_displacements.len() as u16;
        let quote = FireApronQuote {
            signature,
            curb_spaces,
            price: Money::new_bucks(20 * i64::from(curb_spaces)),
        };
        let digest = common::hash_iter(
            Bincode::encode(&(site, anchor, signature)).expect("serializable access quote"),
        );
        Ok((anchor, digest, quote))
    }

    /// New roads and footpaths may split a road that has parking entrances, as long as the
    /// entrances are clear of the new junction and nothing is driving into them. A road that
    /// may replace buildings may also take private driveways: this returns the ones it runs
    /// over, and the staged rebase closes those that no longer fit beside the junction.
    fn guard_connection(
        &self,
        map: &Map,
        traffic: &crate::transportation::DrivewayTraffic,
        protected: &BTreeSet<RoadID>,
        cleared: &BTreeSet<BuildingID>,
        remaining: &mut usize,
    ) -> Result<BTreeSet<BuildingID>, Rejection> {
        use crate::map::{ConnectionError, Intersection};
        use geom::{vec2, AABB};

        struct End {
            kind: ProjectKind,
            pos: Vec2,
        }
        /// A straight or curved run to sweep for driveway sites. `via` are the points between
        /// the two ends, `headings` the way the run leaves each end where the curve is known.
        struct Link {
            from: End,
            to: End,
            via: Vec<Vec2>,
            headings: Option<[Vec2; 2]>,
            width: f32,
        }
        let project = |project: &MapProject| End {
            kind: project.kind,
            pos: project.pos.xy(),
        };
        let replaces = matches!(self, MapReplaceConnection { .. });
        let protected_access = if replaces || matches!(self, MapMakeWalkingPath { .. }) {
            Rejection::ParkingEntranceTooClose
        } else {
            Rejection::BusyConflict
        };
        let mut cleared = cleared.clone();
        let mut driveways = BTreeSet::new();
        let mut links: Vec<Link> = Vec::new();
        match self {
            MapMakeConnection {
                from,
                to,
                inter,
                pat,
            }
            | MapReplaceConnection {
                from,
                to,
                inter,
                pat,
                ..
            } => links.push(Link {
                from: project(from),
                to: project(to),
                via: inter.into_iter().copied().collect(),
                headings: None,
                width: pat.width(),
            }),
            MapMakeMultipleConnections(projects, batch) => {
                for (from, to, control, pattern) in batch {
                    if let Some((from, to)) = projects.get(*from).zip(projects.get(*to)) {
                        links.push(Link {
                            from: project(from),
                            to: project(to),
                            via: control.into_iter().copied().collect(),
                            headings: None,
                            width: pattern.width(),
                        });
                    }
                }
            }
            MapMakeWalkingPath { from, to, control } => {
                let end = |endpoint: &PathEndpoint| {
                    let pos = map.path_endpoint_position(*endpoint)?.xy();
                    let kind = match *endpoint {
                        PathEndpoint::Ground { .. } => ProjectKind::Ground,
                        PathEndpoint::PathEnd { joint, .. }
                        | PathEndpoint::Junction { joint, .. } => ProjectKind::Intersection(joint),
                        other => ProjectKind::Road(other.road()?),
                    };
                    Some(End { kind, pos })
                };
                // Stale endpoints are rejected by the preparation that follows.
                if let Some((from_end, to_end)) = end(from).zip(end(to)) {
                    let width = crate::map::SmallRoadPreset::WalkingPath
                        .lane_pattern()
                        .width();
                    // A footpath over carriageways joins each of them halfway, like separate
                    // footpaths would, and runs along the deck it will be built on. Its bounds
                    // and length are checked, and its work paid for, before anything is sampled.
                    let crossings = match map.path_crossings(*from, *to, *control, remaining) {
                        Err(
                            error @ (ConnectionError::OutOfBounds | ConnectionError::WorkLimit),
                        ) => return Err(Rejection::water_connection_error(error)),
                        Ok(Some(crossings)) => Some(crossings),
                        _ => None,
                    };
                    if let Some(crossings) = crossings {
                        let mut start = from_end;
                        let stops = crossings
                            .roads
                            .iter()
                            .map(|&(road, pos)| End {
                                kind: ProjectKind::Road(road),
                                pos,
                            })
                            .chain(std::iter::once(to_end));
                        for (deck, stop) in crossings.legs.iter().zip(stops) {
                            let headings = deck
                                .first_dir()
                                .zip(deck.last_dir())
                                .map(|(first, last)| [first.xy(), -last.xy()]);
                            // The deck, sampled every few metres, between its two ends.
                            let length = deck.length();
                            let inner = ((length / 8.0).ceil() as usize).saturating_sub(1);
                            let via = deck
                                .points_dirs_along((1..=inner).map(|i| i as f32 * 8.0))
                                .map(|(point, _)| point.xy())
                                .collect();
                            let next = End {
                                kind: stop.kind,
                                pos: stop.pos,
                            };
                            links.push(Link {
                                from: std::mem::replace(&mut start, End { kind: stop.kind, pos: stop.pos }),
                                to: next,
                                via,
                                headings,
                                width,
                            });
                        }
                    } else {
                        let control =
                            control.map(|[x, y]| vec2(x as f32 * 0.01, y as f32 * 0.01));
                        links.push(Link {
                            from: from_end,
                            to: to_end,
                            via: control.into_iter().collect(),
                            headings: None,
                            width,
                        });
                    }
                }
            }
            _ => return Ok(driveways),
        }
        // Entrances sit this far from the road end; the lane approach is 5.5 m before and the
        // release 8.5 m after, so a junction needs that much clear road beside it.
        let margin = |width: f32| width.max(9.0) + 1.0;
        let cm = |meters: f32| (meters * 100.0).ceil() as u32;
        let bounds = map.environment().bounds();
        for Link {
            from,
            to,
            via,
            headings,
            width,
        } in &links
        {
            let polyline: Vec<Vec2> = std::iter::once(from.pos)
                .chain(via.iter().copied())
                .chain(std::iter::once(to.pos))
                .collect();
            // The edit planner refuses these as well, but only after this walk of the link.
            if polyline.iter().any(|point| !bounds.contains(*point)) {
                return Err(Rejection::water_connection_error(
                    ConnectionError::OutOfBounds,
                ));
            }
            let length: f32 = polyline.windows(2).map(|w| w[0].distance(w[1])).sum();
            if length.is_nan() || length > 65_536.0 {
                return Err(Rejection::water_connection_error(ConnectionError::WorkLimit));
            }
            for window in polyline.windows(2) {
                let (a, b) = (window[0], window[1]);
                let pieces = ((a.distance(b) / 8.0).ceil() as usize).max(1);
                // Each piece asks the driveway sites what they hold within its reach.
                crate::map::spend_water_work(
                    remaining,
                    pieces.saturating_mul(traffic.site_count().max(1)),
                )
                .map_err(|error| Rejection::water_error(&error))?;
                for piece in 0..pieces {
                    let t = |i: usize| a + (b - a) * (i as f32 / pieces as f32);
                    let (p, q) = (t(piece), t(piece + 1));
                    let bounds = AABB {
                        ll: p.min(q),
                        ur: p.max(q),
                    }
                    .expand(width * 0.5 + 0.5);
                    if replaces {
                        for id in traffic.properties.private_sites_at(&bounds) {
                            if cleared.insert(id) {
                                driveways.insert(id);
                            }
                        }
                    }
                    if traffic.overlaps_proof_pad(&bounds)
                        || traffic
                            .properties
                            .overlapping_road_except(&bounds, true, &cleared)
                            .is_some()
                    {
                        return Err(Rejection::ParkingEntranceTooClose);
                    }
                }
            }
            for (end, other, known) in [
                (from, via.first().copied().unwrap_or(to.pos), headings.map(|h| h[0])),
                (to, via.last().copied().unwrap_or(from.pos), headings.map(|h| h[1])),
            ] {
                let Some(heading) = known
                    .and_then(Vec2::try_normalize)
                    .or_else(|| (other - end.pos).try_normalize())
                else {
                    continue;
                };
                match end.kind {
                    ProjectKind::Road(id) => {
                        let Some(road) = map.get(id) else { continue };
                        if protected.contains(&id) {
                            return Err(protected_access);
                        }
                        let Some(station) = Map::road_station_cm(road, end.pos) else {
                            continue;
                        };
                        let points = road.points();
                        let (_, after) = points.project_segment_2d(end.pos);
                        let Some(tangent) = after
                            .checked_sub(1)
                            .and_then(|segment| points.segment_vec(segment))
                            .and_then(|vector| vector.xy().try_normalize())
                        else {
                            continue;
                        };
                        let reach =
                            Intersection::split_interface(road.width, tangent, *width, heading)
                                + margin(road.width);
                        traffic.properties.surface_clear(id, station, cm(reach))?;
                        if traffic.properties.entrance_within_except(
                            id,
                            station,
                            cm(reach),
                            &cleared,
                            replaces,
                        ) {
                            return Err(Rejection::ParkingEntranceTooClose);
                        }
                    }
                    ProjectKind::Intersection(joint) => {
                        let Some(junction) = map.get(joint) else {
                            continue;
                        };
                        let new_interface = junction.interface_at(map.roads(), *width, heading);
                        for &arm in &junction.roads {
                            let Some(road) = map.get(arm) else { continue };
                            if protected.contains(&arm) {
                                return Err(protected_access);
                            }
                            let reach =
                                road.interface_from(joint).max(new_interface) + margin(road.width);
                            let station = if road.src == joint {
                                0
                            } else {
                                cm(road.length())
                            };
                            traffic.properties.surface_clear(arm, station, cm(reach))?;
                            if traffic.properties.entrance_within_except(
                                arm,
                                station,
                                cm(reach),
                                &cleared,
                                replaces,
                            ) {
                                return Err(Rejection::ParkingEntranceTooClose);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        Ok(driveways)
    }

    pub(crate) fn guard_driveways(
        &self,
        sim: &Simulation,
        remaining: &mut usize,
    ) -> Result<(), Rejection> {
        // Replacement uses the same checks once the planner knows which
        // private driveways belong to the quoted sites.
        if matches!(self, MapReplaceConnection { .. }) {
            return Ok(());
        }
        self.guard_remaining_driveways(sim, &BTreeSet::new(), remaining)
            .map(|_| ())
    }

    fn guard_remaining_driveways(
        &self,
        sim: &Simulation,
        cleared: &BTreeSet<BuildingID>,
        remaining: &mut usize,
    ) -> Result<BTreeSet<BuildingID>, Rejection> {
        use crate::transportation::DrivewayTraffic;
        use geom::AABB;

        let traffic = sim.read::<DrivewayTraffic>();
        let none = BTreeSet::new();
        if traffic.is_empty() {
            return Ok(none);
        }
        if let MapUpdateIntersectionPolicy { inter, turn, .. } = self {
            if turn.roundabout.is_some()
                && sim
                    .map()
                    .get(*inter)
                    .is_some_and(|joint| joint.turn_policy.roundabout != turn.roundabout)
            {
                // A ring placement uses the staged footprint and access checks.
                return Ok(none);
            }
        }
        match self {
            MapRemoveBuilding(id) => {
                return if traffic.properties.busy(*id) {
                    Err(Rejection::BusyConflict)
                } else {
                    Ok(none)
                }
            }
            MapLoadParis | MapLoadTestField { .. } => return Err(Rejection::BusyConflict),
            MapRemoveRoad(_)
            | MapUpgradeRoad { .. }
            | MapRemoveIntersection(_)
            | MapSetJunctionRules { .. }
            | MapUpdateIntersectionPolicy { .. }
            | MapMakeConnection { .. }
            | MapReplaceConnection { .. }
            | MapMakeMultipleConnections(..)
            | MapMakeWalkingPath { .. }
            | Terraform { .. }
            | MapBuildSpecialBuilding { .. }
            | MapBuildHouse(_) => {}
            _ => return Ok(none),
        }
        let map = sim.map();
        let demolition = match self {
            MapRemoveRoad(road) if map.get(*road).is_some() => Some(ProjectKind::Road(*road)),
            MapRemoveIntersection(joint) if map.get(*joint).is_some() => {
                Some(ProjectKind::Intersection(*joint))
            }
            _ => None,
        };
        if let Some(edit) = demolition {
            let proof = traffic
                .proof_protected_roads(&map, remaining)
                .map_err(|error| Rejection::water_error(&error))?;
            let proof_access = match edit {
                ProjectKind::Road(road) => proof.contains(&road),
                ProjectKind::Intersection(id) => map.intersections()[id]
                    .roads
                    .iter()
                    .any(|road| proof.contains(road)),
                _ => false,
            };
            if proof_access {
                return Err(Rejection::ParkingLotAccess);
            }
            return traffic
                .properties
                .guard_surface_demolition(&map, edit, remaining)
                .map(|()| none);
        }
        let protected = if matches!(self, MapMakeWalkingPath { .. } | MapReplaceConnection { .. })
        {
            // RoadEditTraffic can unwind a property's interrupted departure. Its physical
            // approach still has to fit, as checked by guard_connection and the staged rebase.
            traffic.proof_protected_roads(&map, remaining)
        } else {
            traffic.protected_motion_roads(&map, remaining)
        }
        .map_err(|error| Rejection::water_error(&error))?;
        let check_surface_neighbors = !matches!(
            self,
            MapUpgradeRoad { .. } | MapRemoveRoad(_) | MapRemoveIntersection(_)
        );
        let protects = |road| {
            protected.contains(&road)
                || traffic
                    .properties
                    .protects_non_surface_road(road, false)
                || (check_surface_neighbors && traffic.properties.protects_surface_road(road))
        };
        let touches_junction = |id| {
            map.get(id).is_some_and(|joint: &crate::map::Intersection| {
                joint.roads.iter().any(|&road| protects(road))
            })
        };
        let touches_road = |id| {
            protects(id)
                || map.get(id).is_some_and(|road: &crate::map::Road| {
                    touches_junction(road.src) || touches_junction(road.dst)
                })
        };
        if matches!(
            self,
            MapMakeConnection { .. }
                | MapReplaceConnection { .. }
                | MapMakeMultipleConnections(..)
                | MapMakeWalkingPath { .. }
                | Terraform { .. }
                | MapBuildSpecialBuilding { .. }
                | MapBuildHouse(_)
        ) {
            let checks = match self {
                MapMakeMultipleConnections(_, links) => links.len(),
                _ => 1,
            };
            crate::map::spend_water_work(remaining, traffic.site_count().saturating_mul(checks))
                .map_err(|error| Rejection::water_error(&error))?;
        }
        if matches!(
            self,
            MapMakeConnection { .. }
                | MapReplaceConnection { .. }
                | MapMakeMultipleConnections(..)
                | MapMakeWalkingPath { .. }
        ) {
            return self.guard_connection(&map, &traffic, &protected, cleared, remaining);
        }
        let blocked = match self {
            MapRemoveRoad(road) => touches_road(*road),
            MapUpgradeRoad { road, change, .. } => {
                let changes_geometry = match change {
                    RoadUpgrade::Replace(pattern) => map.get(*road).is_some_and(|current| {
                        let current = current.pattern(map.lanes());
                        let kinds = |lanes: &[(LaneKind, f32)]| -> Vec<LaneKind> {
                            lanes.iter().map(|(kind, _)| *kind).collect()
                        };
                        kinds(&current.lanes_forward) != kinds(&pattern.lanes_forward)
                            || kinds(&current.lanes_backward) != kinds(&pattern.lanes_backward)
                    }),
                    RoadUpgrade::ReverseOneWay | RoadUpgrade::TramEdit(_) => true,
                };
                protects(*road) || (changes_geometry && touches_road(*road))
            }

            MapRemoveIntersection(joint) => map
                .get(*joint)
                .is_some_and(|intersection| intersection.roads.iter().copied().any(touches_road)),
            MapSetJunctionRules {
                junction: joint, ..
            }
            | MapUpdateIntersectionPolicy { inter: joint, .. } => touches_junction(*joint),
            Terraform { center, radius, .. } => traffic.overlaps(&AABB {
                ll: *center - Vec2::splat(*radius),
                ur: *center + Vec2::splat(*radius),
            }),
            MapBuildSpecialBuilding { pos, .. } => {
                use geom::Shape;
                traffic.overlaps_non_surface(&pos.bbox()) || map.surface_access_obstructed_by(*pos)
            }
            MapBuildHouse(lot) => {
                use geom::Shape;
                map.get(*lot).is_some_and(|lot| {
                    traffic.overlaps_non_surface(&lot.shape.bbox())
                        || map.surface_access_obstructed_by(lot.shape)
                })
            }
            _ => false,
        };
        if blocked {
            return Err(Rejection::BusyConflict);
        }
        Ok(none)
    }

    /// A new road may not cross the exit of a platform with riders aboard, nor end on it.
    fn check_rail_egress(
        sim: &Simulation,
        rail: &crate::map_dynamic::transit::RailTransit,
        map: &Map,
        ends: [crate::map::ProjectKind; 2],
        topology: &crate::map::PreparedTopologyEdit,
        pat: &LanePattern,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        let transit = sim.read::<crate::map_dynamic::Transit>();
        rail.check_occupied_egress(&transit, sim.world(), map, &ends, budget)?;
        rail.check_egress_crossing(&transit, &topology.preview.deck, pat.width(), budget)
    }

    fn check_parking_facility(
        sim: &Simulation,
        layout: &ParkingLayout,
        clearing: &BTreeSet<BuildingID>,
        replacing: Option<BuildingID>,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
        budget.spend_road_work(traffic.proof_site_count())?;
        let parking = sim.read::<ParkingManagement>();
        if traffic.overlaps_proof_pad(&layout.bounds())
            || !match replacing {
                // A moved garage frees its own bays and mouths, but not bays held for drivers.
                Some(_) => traffic.properties.fits(&parking, layout, replacing),
                None => traffic
                    .properties
                    .fits_placement(&parking, layout, clearing),
            }
        {
            return Err(Rejection::BusyConflict);
        }
        Ok(())
    }

    /// Only a site grown on a lot is eligible. A manually built house
    /// has a demolition origin too, but Map::lot_origin excludes it.
    fn replacement_terms(
        sim: &Simulation,
        sites: &BTreeSet<BuildingID>,
        budget: &mut PrepareBudget,
    ) -> Result<(Money, Vec<DemolitionQuote>), Rejection> {
        let map = sim.map();
        let mut total = 0i64;
        let mut quotes = Vec::new();
        for &id in sites {
            let building = map.get(id).ok_or(Rejection::MissingReference)?;
            let demolition = crate::souls::demolition::demolition_status(sim, id);
            if demolition.is_some_and(|view| view.phase.is_some()) {
                return Err(Rejection::DemolitionInProgress);
            }
            if map.lot_origin(id).is_none()
                || !matches!(
                    building.kind,
                    BuildingKind::House | BuildingKind::GoodsCompany(_)
                )
            {
                return Err(Rejection::ProtectedPlacementBuilding);
            }
            if demolition.is_some()
                || crate::souls::service_dispatch::clearance_blocked(sim, id)
                || crate::souls::events::fire_incident(sim, id).is_some()
            {
                return Err(Rejection::BusyConflict);
            }
            map.authorize_building_removal_budgeted(id, &mut budget.remaining)?;
            let quote = crate::souls::demolition::demolition_quote(sim, id)?.quote;
            total = total
                .checked_add(quote.price.inner())
                .ok_or(Rejection::CostOverflow)?;
            quotes.push(quote);
        }
        Ok((Money::new_inner(total), quotes))
    }

    fn placement_clearance_cost(
        sim: &Simulation,
        clearing: &BTreeSet<BuildingID>,
        allow_homes: bool,
        budget: &mut PrepareBudget,
    ) -> Result<Money, Rejection> {
        let map = sim.map();
        let infos = sim.read::<BuildingInfos>();
        clearing.iter().try_fold(Money::ZERO, |total, &id| {
            let building = map.get(id).ok_or(Rejection::MissingReference)?;
            let is_parking = matches!(
                building.kind,
                BuildingKind::ParkingGarage(_) | BuildingKind::ParkingLot { .. }
            );
            let vacant = matches!(
                building.kind,
                BuildingKind::House | BuildingKind::GoodsCompany(_) | BuildingKind::SiteRemnant
            ) && infos.get(id).is_none_or(|info| {
                info.residents.is_empty() && info.inside.is_empty() && info.owner.is_none()
            });
            let residential = building.kind == BuildingKind::House && allow_homes;
            if !is_parking && building.development().is_none() && !vacant && !residential {
                return Err(Rejection::ProtectedPlacementBuilding);
            }
            if crate::souls::service_dispatch::clearance_blocked(sim, id) {
                return Err(Rejection::BusyConflict);
            }
            map.authorize_building_removal_budgeted(id, &mut budget.remaining)?;
            let removal = if is_parking {
                Money::ZERO
            } else {
                if crate::souls::demolition::demolition_status(sim, id)
                    .is_some_and(|view| view.phase.is_some())
                {
                    return Err(Rejection::BusyConflict);
                }
                crate::souls::demolition::demolition_quote(sim, id)?
                    .quote
                    .price
            };
            total
                .inner()
                .checked_add(removal.inner())
                .map(Money::new_inner)
                .ok_or(Rejection::CostOverflow)
        })
    }

    /// The cars on the sites leave first. They keep off the bays that `rebase` is about to
    /// give to the entrances of other sites.
    fn clear_placement_sites(
        sim: &mut Simulation,
        sites: &BTreeSet<BuildingID>,
        rebase: Option<&ParkingRebase>,
    ) {
        for spot in rebase.into_iter().flat_map(ParkingRebase::masks) {
            sim.write::<ParkingManagement>().restore_mask(spot);
        }
        for &id in sites {
            crate::transportation::evacuate_site_parking(sim, id);
        }
        for spot in rebase.into_iter().flat_map(ParkingRebase::masks) {
            sim.write::<ParkingManagement>().unmask(spot);
        }
        crate::souls::lifecycle::remove_prepared_sites(sim, sites);
    }

    fn prepare_surface_placement(
        sim: &Simulation,
        draft: SurfaceLotDraft,
        force: bool,
        budget: &mut PrepareBudget,
    ) -> Result<
        (
            crate::map::PreparedSpecialBuilding,
            ParkingLayout,
            SurfaceLotPlacementPreview,
            BTreeMap<crate::VehicleID, geom::Transform>,
        ),
        Rejection,
    > {
        let map = sim.map();
        let (building, layout, mut quote, clearing) =
            map.prepare_surface_lot_placement(draft, force, &mut budget.remaining)?;
        Self::check_parking_facility(sim, &layout, &clearing, None, budget)?;
        let mut clearance = PlacementClearance {
            cost: Self::placement_clearance_cost(sim, &clearing, false, budget)?,
            buildings: clearing,
            ..PlacementClearance::default()
        };
        clearance.vacant_lots.extend(building.vacant_lots());
        clearance.parked_cars.extend(
            sim.read::<crate::transportation::DrivewayTraffic>()
                .properties
                .stored_cars_at(&clearance.buildings),
        );
        if force {
            if let Some(pad) = building.surface_pad() {
                for block in pad.blocks() {
                    clearance
                        .trees
                        .extend(map.construction_trees(block, &mut budget.remaining)?);
                }
            }
            clearance
                .trees
                .sort_unstable_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
            clearance.trees.dedup();
            let trees = common::hash_iter(clearance.trees.iter()
                .map(|point| (point.x.to_bits(), point.y.to_bits())));
            quote = common::hash_u64((quote, &clearance.buildings,
                &clearance.vacant_lots, trees, clearance.cost.inner()));

        }
        let mut moves = BTreeMap::new();
        if let Some(pad) = building.surface_pad() {
            use geom::{Circle, Intersect, Shape};
            let grid = sim.read::<crate::transportation::TransportGrid>();
            let bounds = pad.shape.bbox().expand(5.0_f32.max(grid.max_radius()));
            if grid.query_aabb(bounds.ll, bounds.ur).next().is_some() {
                let blocks: Vec<_> = pad.blocks().collect();
                let mut destinations = Vec::new();
                budget.spend_road_work(sim.world().vehicles.len())?;
                for (id, car) in sim.world().vehicles.iter() {
                    let pos = car.trans.pos;
                    if car.collider.is_none()
                        || car.vehicle.state.is_parked()
                        || !bounds.intersects(&pos.xy())
                        || (pos.z - pad.front.z).abs() > 2.0
                    {
                        continue;
                    }
                    let body = Circle {
                        center: pos.xy(),
                        radius: car.vehicle.kind.width() * 0.5,
                    };
                    budget.spend_road_work(blocks.len())?;
                    let is_tram =
                        matches!(car.vehicle.kind, crate::transportation::VehicleKind::Tram);
                    let tram_body = is_tram
                        .then(|| {
                            let handle = car.collider.unwrap().0;
                            grid.get(handle)
                                .and_then(|(_, state)| grid.body(handle, state).sections(pos.xy()))
                        })
                        .flatten();
                    let intersects = blocks.iter().any(|block| {
                        if let Some(sections) = tram_body {
                            sections.iter().any(|section| block.intersects(section))
                        } else {
                            block.intersects(&body)
                        }
                    });
                    if intersects {
                        if !force || car.it.driveway_phase().is_some() || is_tram {
                            return Err(Rejection::BusyConflict);
                        }
                        let destination = crate::transportation::edit_lane_pose(
                            &map,
                            &grid,
                            car.trans,
                            LaneKind::Driving,
                            body.radius,
                            car.collider,
                            &destinations,
                            &mut budget.remaining,
                            |pose, remaining| {
                                crate::map::spend_water_work(remaining, blocks.len()).ok()?;
                                let body = Circle {
                                    center: pose.pos.xy(),
                                    ..body
                                };
                                Some(blocks.iter().all(|block| !block.intersects(&body))
                                    && crate::transportation::tram_grant::vehicle_placement_clear(
                                        &sim.resources, pose, car.vehicle.kind,
                                    ))
                            },
                        )
                        .ok_or(if budget.remaining == 0 {
                            Rejection::RoadWorkLimit
                        } else {
                            Rejection::BusyConflict
                        })?;
                        destinations.push((destination.pos, body.radius));
                        moves.insert(id, destination);
                        clearance.moving_cars.insert(id);
                    }
                }
            }
        }
        let parking = sim.read::<ParkingManagement>();
        let masks = layout.masked_bays();
        if masks.iter().any(|&spot| !parking.is_unreserved(spot)) {
            budget.spend_road_work(sim.world().vehicles.len())?;
            clearance
                .parked_cars
                .extend(sim.world().vehicles.iter().filter_map(|(id, actor)| {
                    match &actor.vehicle.state {
                        crate::transportation::VehicleState::Parked(spot)
                            if masks.contains(&spot.id()) =>
                        {
                            Some(id)
                        }
                        _ => None,
                    }
                }));
        }
        let cost = Self::affordable_cost(
            sim,
            draft
                .cost()
                .inner()
                .checked_add(clearance.cost.inner())
                .map(Money::new_inner),
        )?;
        Ok((
            building,
            layout,
            SurfaceLotPlacementPreview {
                quote,
                cost,
                clearance,
            },
            moves,
        ))
    }

    fn prepare_roundabout<'a>(
        sim: &Simulation,
        id: IntersectionID,
        mut turn: TurnPolicy,
        light: LightPolicy,
        force: bool,
        submitted: Option<u64>,
        legacy: bool,
        budget: &mut PrepareBudget,
    ) -> Result<PreparedAction<'a>, Rejection> {
        use crate::map::RoundaboutPolicy;
        use common::saveload::{Bincode, Encoder};

        let map = sim.map();
        let junction = map.get(id).ok_or(Rejection::MissingReference)?;
        let arms = junction.roads.len();
        if arms < 2 {
            return Err(Rejection::InvalidConnection);
        }
        let minimum = RoundaboutPolicy::min_radius(arms).ok_or(Rejection::WaterConnection(
            ConnectionError::RoundaboutTooSmall(0),
        ))?;
        let requested = turn.roundabout.ok_or(Rejection::InvalidConnection)?.radius;
        if !(minimum..=RoundaboutPolicy::MAX_RADIUS).contains(&requested) {
            return Err(Rejection::WaterConnection(
                ConnectionError::RoundaboutTooSmall(minimum as u16),
            ));
        }
        let mut radius = requested;
        let (next, preview) = loop {
            turn.roundabout = Some(RoundaboutPolicy { radius });
            // Both preview and commit need the staged ring outline for clearance.
            match map.stage_intersection_policy(id, turn, light, true, &mut budget.remaining) {
                Ok((next, Some(preview))) => break (next, preview),
                Ok((_, None)) => return Err(Rejection::StaleRoadEdit),
                Err(ConnectionError::RoundaboutGeometry)
                    if !legacy && requested == minimum && radius < RoundaboutPolicy::MAX_RADIUS =>
                {
                    radius += 1.0;
                }
                Err(reason) => return Err(Rejection::water_connection_error(reason)),
            }
        };
        let (polygon, mut clearance) =
            map.stage_roundabout_clearance(id, &preview, &mut budget.remaining)?;
        let traffic = sim.read::<crate::transportation::DrivewayTraffic>();
        budget.spend_road_work(traffic.site_count())?;
        if traffic.overlaps_proof_pad(&geom::Shape::bbox(&polygon)) {
            return Err(Rejection::ParkingLotAccess);
        }
        clearance.buildings.extend(
            traffic
                .properties
                .roundabout_access_blockers(&preview.topology.changed_roads, &polygon),
        );
        // An unquoted policy edit must never authorize removal. The editor
        // uses the ordinary quoted conversion, never the explicit force mode.
        if !force
            && (legacy
                || clearance
                    .buildings
                    .iter()
                    .any(|&id| map.lot_origin(id).is_none()))
            && !clearance.buildings.is_empty()
        {
            // A closing building still occupies the ring until its job finishes.
            if clearance.buildings.iter().any(|&id| {
                crate::souls::demolition::demolition_status(sim, id)
                    .is_some_and(|view| view.phase.is_some())
            }) {
                return Err(Rejection::DemolitionInProgress);
            }
            return Err(Rejection::BuildingOverlap);
        }
        clearance
            .parked_cars
            .extend(traffic.properties.stored_cars_at(&clearance.buildings));
        if force {
            use geom::{Circle, Intersect};
            let parking = sim.read::<crate::map_dynamic::ParkingManagement>();
            for &road in &preview.topology.changed_roads {
                for (lane, _) in map.roads()[road]
                    .lanes_iter()
                    .filter(|&(_, kind)| kind == LaneKind::Parking)
                {
                    for spot in map.apron_spots(lane) {
                        budget.spend_road_work(1)?;
                        let Some(id) = parking.vehicle_claimant(spot) else {
                            continue;
                        };
                        let Some(actor) = sim.get(id) else { continue };
                        if !matches!(
                            &actor.vehicle.state,
                            crate::transportation::VehicleState::Parked(claim) if claim.id() == spot
                        ) {
                            continue;
                        }
                        let bay = &map.parking.get(spot).expect("live curb bay").trans;
                        budget.spend_road_work(polygon.len())?;
                        if polygon.intersects(&Circle {
                            center: bay.pos.xy(),
                            radius: actor.vehicle.kind.width() * 0.5,
                        }) {
                            clearance.parked_cars.insert(id);
                        }
                    }
                }
            }
        }
        drop(traffic);
        let (price, terms) = if force {
            (
                Self::placement_clearance_cost(sim, &clearance.buildings, true, budget)?,
                Vec::new(),
            )
        } else {
            Self::replacement_terms(sim, &clearance.buildings, budget)?
        };
        clearance.cost = price;
        let cost = Self::affordable_cost(sim, Some(clearance.cost))?;
        let material = Bincode::encode(&(
            id,
            turn,
            light,
            force,
            &polygon,
            &clearance.buildings,
            &clearance.vacant_lots,
            &clearance.trees,
            terms,
            cost,
        ))
        .map_err(|_| Rejection::InvalidConnection)?;
        let quote = common::hash_u64(material);
        if submitted.is_some_and(|submitted| submitted != quote)
            || (!legacy && !budget.preview_topology && submitted.is_none())
        {
            return Err(Rejection::StaleRoadQuote);
        }
        Ok(PreparedAction::IntersectionPolicy(
            Box::new(next),
            Some(preview),
            clearance,
            cost,
            Some((polygon, quote, force)),
        ))
    }

    pub(crate) fn prepare_single<'a>(
        &'a self,
        sim: &Simulation,
        budget: &mut PrepareBudget,
    ) -> Result<PreparedAction<'a>, Rejection> {
        if self.is_district_command() {
            let edit = Government::prepare_district_edit(self, sim, &mut budget.district)?;
            Self::affordable_cost(sim, Some(edit.cost()))?;
            return Ok(PreparedAction::DistrictEdit(edit));
        }
        self.prepare_single_replacing(sim, budget, None)
    }

    fn prepare_single_replacing<'a>(
        &'a self,
        sim: &Simulation,
        budget: &mut PrepareBudget,
        replacing: Option<BuildingID>,
    ) -> Result<PreparedAction<'a>, Rejection> {
        if let ZonePaint {
            kind: Some(ZoneKind::MixedUse),
            density,
            ..
        } = self
        {
            if prototypes::prototypes().mixed_use_pair(*density).is_none() {
                return Err(Rejection::MixedUseUnavailable);
            }
        }
        self.validate_progression(sim, budget)?;
        let affected = match self {
            MapRemoveRoad(road) | MapUpgradeRoad { road, .. } => [ProjectKind::Road(*road), ProjectKind::Ground],
            MapRemoveIntersection(inter)
            | MapUpdateIntersectionPolicy { inter, .. }
            | MapConvertRoundabout { inter, .. }
            | MapSetJunctionRules {
                junction: inter, ..
            } => [ProjectKind::Intersection(*inter), ProjectKind::Ground],
            _ => [ProjectKind::Ground; 2],
        };
        if matches!(self, MapUpdateIntersectionPolicy { .. } | MapConvertRoundabout { .. } | MapSetJunctionRules { .. }) {
            let map = sim.map();
            let unchanged = match self {
                MapUpdateIntersectionPolicy { inter, turn, light } => map
                    .equivalent_junction_signal(*inter, *turn, *light),
                MapSetJunctionRules { junction, rules, .. } => map.junction_rules(*junction) == Some(rules),
                _ => false,
            };
            if !unchanged {
                let mut effects = crate::map::TramEditEffects::default();
                if let ProjectKind::Intersection(id) = affected[0] {
                    if map.junction_has_tram(id) {
                        effects.junctions.insert(id);
                    }
                }
                transit::guard_prepared_tram_edit(sim, &effects, false, budget).map_err(|error| {
                    if !matches!(error, Rejection::TramClearance) {
                        return error;
                    }
                    match self {
                        MapConvertRoundabout { .. }
                        | MapUpdateIntersectionPolicy { turn: crate::map::TurnPolicy { roundabout: Some(_), .. }, .. } => {
                            Rejection::RoundaboutTrackConflict
                        }
                        MapUpdateIntersectionPolicy { .. } | MapSetJunctionRules { .. } => Rejection::TramJunctionPolicy,
                        _ => error,
                    }
                })?;
            }
        }
        if affected.iter().any(|kind| !kind.is_ground()) {
            let trams = sim.read::<crate::map_dynamic::transit::TramTransit>();
            if !trams.grants.is_empty() {
                let map = sim.map();
                if affected.iter().any(|kind| match kind {
                    ProjectKind::Intersection(id) => trams.grants.occupies_junction(*id),
                    ProjectKind::Road(id) => map.get(*id).is_some_and(|road| {
                        trams.grants.occupies_junction(road.src)
                            || trams.grants.occupies_junction(road.dst)
                    }),
                    _ => false,
                }) {
                    return Err(Rejection::TramOccupied);
                }
            }
            sim.read::<crate::map_dynamic::transit::RailTransit>()
                .check_occupied_egress(
                    &sim.read::<crate::map_dynamic::Transit>(),
                    sim.world(),
                    &sim.map(),
                    &affected,
                    budget,
                )?;
        }
        match self {
            MoveBuilding {
                building,
                destination,
            } => {
                return Self::prepare_move(sim, *building, *destination, budget);
            }
            Init(_) => return Err(Rejection::UnexpectedInit),
            MapUpgradeRoad {
                road,
                expected,
                change,
                quote,
            } => {
                let prepared = prepare_upgrade(sim, *road, *expected, change, budget)?;
                if prepared.preview.quote != *quote {
                    return Err(Rejection::StaleRoadQuote);
                }
                return Ok(PreparedAction::RoadEdit(prepared));
            }
            MapSetJunctionRules {
                junction,
                expected,
                rules,
                quote,
            } => {
                let prepared = prepare_junction_edit(sim, *junction, *expected, rules, budget)?;
                if prepared.preview.quote != *quote {
                    return Err(Rejection::StaleRoadQuote);
                }
                return Ok(PreparedAction::JunctionEdit(prepared));
            }
            BuyTile { tile } => {
                let purchase = crate::map::prepare_purchase(sim, *tile)?;
                let frontage = sim
                    .map()
                    .prepare_purchase_frontage(*tile, &mut budget.remaining)?;
                return Ok(PreparedAction::Purchase(purchase, frontage));
            }
            ZonePaint {
                area,
                kind,
                density,
            } => {
                let cells = ZoneGrid::eligible_paint_cells(&sim.map(), area, *kind, *density)?;
                return Ok(PreparedAction::Paint(cells));
            }
            MapPlaceParkingGarage { kind, entrance } => {
                let map = sim.map();
                let (building, layout) =
                    map.prepare_parking_garage(*kind, *entrance, &mut budget.remaining)?;
                Self::check_parking_facility(sim, &layout, &BTreeSet::new(), None, budget)?;
                let cost = Self::affordable_cost(sim, Some(kind.cost()))?;
                return Ok(PreparedAction::ParkingFacility {
                    building,
                    layout,
                    cost,
                    surface: false,
                    force: false,
                    clearance: PlacementClearance::default(),
                    moves: BTreeMap::new(),
                });
            }
            MapPlaceParkingLot { draft, quote } | MapForceParkingLot { draft, quote } => {
                let force = matches!(self, MapForceParkingLot { .. });
                let (building, layout, preview, moves) =
                    Self::prepare_surface_placement(sim, *draft, force, budget)?;
                if preview.quote != *quote {
                    return Err(Rejection::StaleRoadQuote);
                }
                return Ok(PreparedAction::ParkingFacility {
                    building,
                    layout,
                    cost: preview.cost,
                    surface: true,
                    force,
                    clearance: preview.clearance,
                    moves,
                });
            }
            SetBuildingParkingOpen { building, .. } => {
                let map = sim.map();
                map.authorize_land_effects(PreparedEffects::Building(*building))?;
                if sim.building_parking(*building).is_none() {
                    return Err(Rejection::MissingReference);
                }
            }
            MapMakeWalkingPath { from, to, control } => {
                let map = sim.map();
                let mut work = WaterTopologyWork::new();
                work.remaining = budget.remaining;
                work.road_preview = budget.preview_topology;
                let before_geometry = work.remaining;
                let prepared = map.prepare_walking_path(*from, *to, *control, &mut work);
                budget.remaining = work.remaining;
                let prepared = prepared.map_err(|error| match error {
                    ConnectionError::OccupiedServiceAccess => Rejection::WaterConnection(error),
                    _ => Rejection::water_connection_error(error),
                })?;
                transit::guard_prepared_tram_edit(sim, prepared.tram_effects(), false, budget)?;
                // The road edit handoff moves cars and walkers. A train needs its entire track
                // through a split, including on an imported road that also carries rail lanes.
                // INT-B: tram lanes join the same scan, and moving vehicles and pedestrians
                // outside join the train in the actor set (tram-tre coverage), but the scan
                // stays on master's affected_projects basis (tram's split_roads() was dropped
                // by the auto-merge, silent merge S2).
                let tracked_lanes: BTreeSet<_> = prepared
                    .affected_projects()
                    .filter_map(|kind| match kind {
                        ProjectKind::Road(id) => map.get(id),
                        _ => None,
                    })
                    .flat_map(|road| road.lanes_iter())
                    .filter_map(|(id, kind)| (kind.is_rail() || kind.is_tram()).then_some(id))
                    .collect();
                if !tracked_lanes.is_empty() {
                    use crate::map::TraverseKind;
                    let world = sim.world();
                    let itineraries = world
                        .vehicles
                        .values()
                        .filter(|actor| !actor.vehicle.state.is_parked() && actor.collider.is_some())
                        .map(|actor| &actor.it)
                        .chain(
                            world
                                .humans
                                .values()
                                .filter(|actor| {
                                    actor.location == crate::transportation::Location::Outside
                                })
                                .map(|actor| &actor.it),
                        )
                        .chain(world.trains.values().map(|actor| &actor.it));
                    for itinerary in itineraries {
                        budget.spend_road_work(1)?;
                        let occupies_track = itinerary.get_travers().is_some_and(|step| {
                            match step.kind {
                                TraverseKind::Lane(lane) => tracked_lanes.contains(&lane),
                                TraverseKind::Turn(turn) => {
                                    tracked_lanes.contains(&turn.src) || tracked_lanes.contains(&turn.dst)
                                }
                            }
                        });
                        if occupies_track {
                            return Err(Rejection::OccupiedTrack);
                        }
                    }
                }
                let pattern = crate::map::SmallRoadPreset::WalkingPath.lane_pattern();
                let cost =
                    Government::connection_cost_breakdown(prepared.priced_length(), &pattern)
                        .ok_or(Rejection::CostOverflow)?;
                Self::affordable_cost(sim, Some(cost.total()))?;
                return Ok(PreparedAction::WalkingPath {
                    path: prepared,
                    replay_work: before_geometry - work.remaining,
                    cost,
                });
            }
            MapMakeConnection {
                from,
                to,
                inter,
                pat,
            }
            | MapReplaceConnection {
                from,
                to,
                inter,
                pat,
                ..
            } => {
                if !pat.has_valid_player_walking_layout() {
                    return Err(Rejection::InvalidConnection);
                }
                let map = sim.map();
                let rail = sim.read::<crate::map_dynamic::transit::RailTransit>();
                let before_geometry = budget.remaining;
                let mut work = WaterTopologyWork::new();
                work.remaining = budget.remaining;
                work.road_preview =
                    budget.preview_topology || matches!(self, MapReplaceConnection { .. });
                work.check_road_clearance = !budget.authored_connections;
                let prepared = map.prepare_connection(*from, *to, *inter, pat, Some(&mut work));
                budget.remaining = work.remaining;
                if matches!(prepared, Err(ConnectionError::RoadOverlap)) && rail.has_occupied_runs()
                {
                    // A road across an occupied platform's exit is refused for that
                    // reason before it is refused for overlapping a road.
                    work.check_road_clearance = false;
                    work.remaining = budget.remaining;
                    let unchecked =
                        map.prepare_connection(*from, *to, *inter, pat, Some(&mut work));
                    budget.remaining = work.remaining;
                    if let Ok((from, to, Some(topology))) = unchecked {
                        Self::check_rail_egress(sim, &rail, &map, [from.kind, to.kind], &topology, pat, budget)?;
                    }
                }
                let (from, to, topology) = prepared.map_err(Rejection::water_connection_error)?;
                let topology = topology.expect("player road placement stages topology");
                let effects = &topology.tram_effects;
                transit::guard_prepared_tram_edit(sim, effects, pat.has_tram() && !effects.removes_track, budget)?;
                topology
                    .validate_profile()
                    .map_err(Rejection::water_connection_error)?;
                if rail.has_occupied_runs() {
                    Self::check_rail_egress(sim, &rail, &map, [from.kind, to.kind], &topology, pat, budget)?;
                }
                let cost = Government::connection_cost_breakdown(from.pos.distance(to.pos), pat)
                    .ok_or(Rejection::CostOverflow)?;
                let mut clearance = PlacementClearance::default();
                let mut total = cost.total();
                let mut quote = None;
                if let MapReplaceConnection {
                    quote: submitted, ..
                } = self
                {
                    use common::saveload::{Bincode, Encoder};
                    let preview = &topology.preview;
                    let effects = &preview.topology;
                    if effects.limited {
                        return Err(Rejection::RoadWorkLimit);
                    }
                    // Footprint collection normally borrows unused preview work.
                    // It is authoritative here and must count against the batch.
                    budget.spend_road_work(effects.work_used)?;
                    clearance
                        .buildings
                        .extend(effects.building_frontages.union(&effects.building_zones));
                    clearance.vacant_lots.clone_from(&effects.removed_lots);
                    let (price, terms) =
                        Self::replacement_terms(sim, &clearance.buildings, budget)?;
                    clearance.driveways = self.guard_remaining_driveways(
                        sim,
                        &clearance.buildings,
                        &mut budget.remaining,
                    )?;
                    clearance.parked_cars.extend(
                        sim.read::<crate::transportation::DrivewayTraffic>()
                            .properties
                            .stored_cars_at(&clearance.buildings),
                    );
                    clearance.cost = price;
                    total = Money::new_inner(
                        total
                            .inner()
                            .checked_add(price.inner())
                            .ok_or(Rejection::CostOverflow)?,
                    );
                    let bytes = Bincode::encode(&(
                        from.project_kind(),
                        to.project_kind(),
                        inter,
                        pat,
                        &preview.deck,
                        &preview.junctions,
                        &clearance.buildings,
                        &clearance.driveways,
                        &clearance.vacant_lots,
                        terms,
                        total,
                    ))
                    .map_err(|_| Rejection::InvalidConnection)?;
                    quote = Some(common::hash_u64(bytes));
                    if (!budget.preview_topology || submitted.is_some()) && *submitted != quote {
                        return Err(Rejection::StaleRoadQuote);
                    }
                }
                Self::affordable_cost(sim, Some(total))?;
                return Ok(PreparedAction::Connection {
                    clearance,
                    quote,
                    total,
                    from,
                    to,
                    elbow: *inter,
                    pattern: pat,
                    topology: Box::new(topology),
                    replay_work: before_geometry - budget.remaining,
                    cost,
                });
            }
            _ => {}
        }
        let map = sim.map();
        self.validate(&map)?;
        match self {
            SpawnTrain { wagons, lane, dist } => {
                if *dist < crate::transportation::train::train_length(wagons) {
                    return Err(Rejection::InvalidTrain);
                }
                let reservations = sim.read::<crate::transportation::train::TrainReservations>();
                if !crate::transportation::train::can_start_train(
                    &map,
                    sim.world(),
                    &reservations,
                    wagons,
                    *lane,
                    *dist,
                ) {
                    return Err(Rejection::OccupiedTrack);
                }
            }
            SetFreightTerminalPolicy {
                terminal,
                expected_policy_revision,
                policy,
            } => {
                crate::economy::cargo::terminal::validate_policy(
                    sim,
                    *terminal,
                    *expected_policy_revision,
                    *policy,
                )?;
            }
            SetWarehouseRestock {
                depot,
                expected_revision,
                limits,
            } => {
                crate::economy::cargo::terminal::validate_restock(
                    sim,
                    *depot,
                    *expected_revision,
                    *limits,
                )?;
            }
            _ => {}
        }
        if let MapRemoveBuilding(id) = self {
            let rail = sim.read::<crate::map_dynamic::transit::RailTransit>();
            if !rail.runs.is_empty()
                && rail.protects_station(&sim.read::<crate::map_dynamic::Transit>(), *id)
            {
                return Err(Rejection::OccupiedTrack);
            }
        }
        if let MapBuildSpecialBuilding {
            pos,
            kind,
            gen,
            zone,
            connected_road,
        } = self
        {
            let building = map.prepare_special_building_with_siting(
                *pos,
                *kind,
                *gen,
                zone.clone(),
                *connected_road,
                budget.preview_siting,
            )?;
            let (apron, extra) = if is_fire_station(*kind) {
                let (road, door, footprint) = building.fire_frontage();
                let (apron, price) = prepare_new_apron(
                    sim,
                    road,
                    door,
                    footprint,
                    replacing,
                    &mut budget.remaining,
                )?;
                (Some(Box::new(apron)), price)
            } else {
                (None, Money::ZERO)
            };
            let cost = Self::affordable_cost(sim, Government::checked_action_cost(self, sim)
                .and_then(|base| base.inner().checked_add(extra.inner()).map(Money::new_inner)))?;
            return Ok(PreparedAction::SpecialBuilding(building, apron, cost));
        }
        if let MapRetrofitServiceAccess {
            site,
            anchor,
            quote,
        } = *self
        {
            if Self::is_garbage_site(sim, site) {
                let (live_anchor, live_quote, aprons, price) =
                    Self::live_garbage_access(sim, site, &mut budget.remaining)?;
                if anchor != live_anchor || quote != live_quote {
                    return Err(Rejection::StaleFireApronQuote);
                }
                let cost = Self::affordable_cost(sim, Some(price))?;
                return Ok(PreparedAction::RetrofitGarbageAccess(site, aprons, cost));
            }
            let (live_anchor, live_quote, fire_quote) =
                Self::live_service_access(sim, site, &mut budget.remaining)?;
            if anchor != live_anchor || quote != live_quote {
                return Err(Rejection::StaleFireApronQuote);
            }
            let apron = prepare_retrofit(sim, site, fire_quote, &mut budget.remaining)?;
            let cost = Self::affordable_cost(sim, Some(fire_quote.price))?;
            return Ok(PreparedAction::RetrofitFireApron(
                site,
                Box::new(apron),
                cost,
            ));
        }
        if let MapRetrofitFireApron { site, quote } = *self {
            let apron = prepare_retrofit(sim, site, quote, &mut budget.remaining)?;
            let cost = Self::affordable_cost(sim, Some(quote.price))?;
            return Ok(PreparedAction::RetrofitFireApron(site, Box::new(apron), cost));
        }
        match self {
            MapRemoveRoad(_) | MapRemoveIntersection(_) if map.has_tram_tracks() => {
                let mut work = WaterTopologyWork::new();
                work.remaining = budget.remaining;
                let effects = match *self {
                    MapRemoveRoad(id) => map.stage_remove_road(id, &mut work),
                    MapRemoveIntersection(id) => map.stage_remove_intersection(id, &mut work),
                    _ => unreachable!(),
                };
                budget.remaining = work.remaining;
                let effects = effects.map_err(Rejection::water_connection_error)?;
                transit::guard_prepared_tram_edit(sim, &effects, false, budget)?;
            }
            MapRemoveRoad(id) => map
                .prepare_remove_road(*id)
                .map_err(Rejection::water_connection_error)?,
            MapRemoveIntersection(id) => map
                .prepare_remove_intersection(*id)
                .map_err(Rejection::water_connection_error)?,
            MapConvertRoundabout {
                inter,
                turn,
                light,
                force,
                quote,
            } => {
                return Self::prepare_roundabout(
                    sim, *inter, *turn, *light, *force, *quote, false, budget,
                );
            }
            MapUpdateIntersectionPolicy { inter, turn, light } => {
                let changing_ring = map
                    .get(*inter)
                    .is_some_and(|joint| joint.turn_policy.roundabout != turn.roundabout);
                if changing_ring && turn.roundabout.is_some() {
                    return Self::prepare_roundabout(
                        sim, *inter, *turn, *light, false, None, true, budget,
                    );
                }
                // Each policy is checked with its own work, so a batch of them is not
                // limited by their number.
                let mut own_work = MAX_WATER_BATCH_WORK;
                let (next, preview) = map
                    .stage_intersection_policy(
                        *inter,
                        *turn,
                        *light,
                        budget.preview_topology || changing_ring,
                        if budget.shared_topology {
                            &mut budget.remaining
                        } else {
                            &mut own_work
                        },
                    )
                    .map_err(Rejection::water_connection_error)?;
                return Ok(PreparedAction::IntersectionPolicy(
                    Box::new(next),
                    preview,
                    PlacementClearance::default(),
                    Money::ZERO,
                    None,
                ));
            }
            _ if transit::is_command(self) => {
                let prepared = transit::prepare_with_work(sim, self, budget.road_work_remaining())?;
                let cost = Self::affordable_cost(sim, Government::checked_action_cost(self, sim))?;
                return Ok(PreparedAction::Transit(self, prepared, cost));
            }
            _ => {}
        }
        let cost = Self::affordable_cost(sim, Government::checked_action_cost(self, sim))?;
        Ok(PreparedAction::Command(self, cost))
    }

    pub(crate) fn affordable_cost(
        sim: &Simulation,
        cost: Option<Money>,
    ) -> Result<Money, Rejection> {
        let cost = cost.ok_or(Rejection::CostOverflow)?;
        let money = sim.read::<Government>().money;
        if cost > Money::ZERO && money < cost {
            return Err(Rejection::InsufficientFunds);
        }
        money
            .inner()
            .checked_sub(cost.inner())
            .map(|_| cost)
            .ok_or(Rejection::CostOverflow)
    }

    pub(crate) fn charge_construction(sim: &Simulation, cost: Money, category: BudgetCategory) {
        if let Some(delta) = cost.inner().checked_neg() {
            Budget::apply(&sim.resources, category, Money::new_inner(delta));
        } else {
            // A refund of -i64::MIN fits when the balance is negative, but needs two Money deltas.
            Budget::apply(&sim.resources, category, Money::MAX);
            Budget::apply(&sim.resources, category, Money::new_inner(1));
        }
    }

    #[cfg(test)]
    pub(crate) fn apply_zone_paint(
        sim: &Simulation,
        area: &OBB,
        kind: Option<ZoneKind>,
        density: Density,
        owns: impl FnMut(crate::map::ZoneCellCoord) -> bool,
    ) -> Result<(), Rejection> {
        sim.zone_grid_mut()
            .paint_on_map_with_land(&sim.map(), area, kind, density, owns)
            .map_err(Rejection::from)
    }

    fn apply_connections(
        &self,
        sim: &mut Simulation,
        projects: &[MapProject],
        links: &[(usize, usize, Option<Vec2>, LanePattern)],
        construction: BudgetCategory,
        batch: &mut PrepareBudget,
    ) -> Result<bool, Rejection> {
        self.admit_tram(sim, batch)?;
        let tiled = sim.map().land_ownership().is_tiled();
        if tiled && (projects.len() > 512 || links.len() > 256) {
            return Err(LandDenial::WorkLimit.into());
        }
        if links
            .iter()
            .any(|&(from, to, _, _)| from >= projects.len() || to >= projects.len())
        {
            return Err(Rejection::InvalidBatchIndex);
        }

        if links
            .iter()
            .any(|(_, _, _, pattern)| !pattern.has_valid_player_walking_layout())
        {
            return Err(Rejection::InvalidConnection);
        }
        let traffic = crate::map_dynamic::RoadEditTraffic::capture(
            sim,
            &sim.map(),
            projects.iter().map(|project| project.kind),
        );
        let mut map = sim.map_mut();
        let occupied_rail = sim
            .read::<crate::map_dynamic::transit::RailTransit>()
            .has_occupied_runs();
        let parking_present = !sim
            .read::<crate::transportation::DrivewayTraffic>()
            .properties
            .is_empty();
        // The recorded starter layout is also replayed during bootstrap.
        let player_placement =
            !batch.authored_connections && construction != BudgetCategory::StarterInfrastructure;
        let checks_rail_overlap =
            |pattern: &LanePattern| player_placement && pattern.lanes().all(|(kind, _, _)| kind.is_rail());
        let shared_topology = tiled
            || map.has_tram_tracks()
            || links.iter().any(|(_, _, _, pattern)| pattern.has_tram())
            || parking_present
            || batch.shared_topology
            || occupied_rail
            || links
                .iter()
                .any(|(_, _, _, pattern)| map.checks_rail_sweeps(pattern) || checks_rail_overlap(pattern));
        let mut water_work =
            (shared_topology || map.needs_topology_preparation()).then(WaterTopologyWork::new);
        if shared_topology {
            if let Some(work) = &mut water_work {
                work.remaining = batch.remaining;
            }
        }
        let mut endpoints: Vec<_> = projects
            .iter()
            .map(|&project| project.kind.check_valid(&map).then_some(project))
            .collect();
        let mut junctions = BTreeSet::new();
        let mut splits = BTreeMap::new();
        let mut connected_any = false;
        let mut stage = ParkingStage::default();
        let mut details = vec![Err(Rejection::WaterWorkLimit); links.len()];
        let mut record_link = |index: usize, result: Result<RoadID, Rejection>| {
            details[index] = result;
            sim.write::<CommandOutcomes>().record_link(
                index,
                result.map(|_| ()).map_err(|reason| (self.kind(), reason)),
            );
        };
        for (index, &(from, to, interpoint, ref pat)) in links.iter().enumerate() {
            let before_geometry = water_work.as_ref().map_or(0, |work| work.remaining);
            let mut resolve = |index: usize| {
                let Some(project) = endpoints[index] else { return Ok(None) };
                if let ProjectKind::Road(id) = project.kind {
                    if splits.contains_key(&id) {
                        return map.reproject_split_endpoint(
                            id,
                            project.pos,
                            &splits,
                            water_work.as_mut().map(|work| &mut work.remaining),
                        );
                    }
                }
                if let Some(work) = &mut water_work {
                    map.resolve_water_connection_endpoint(project, &mut work.remaining)
                } else {
                    Ok(map.resolve_connection_endpoint(project))
                }
            };
            let (fromproj, toproj) =
                match resolve(from).and_then(|start| Ok(start.zip(resolve(to)?))) {
                    Ok(Some(pair)) => pair,
                    Ok(None) => {
                        record_link(index, Err(Rejection::MissingReference));
                        continue;
                    }
                    Err(error) => {
                        record_link(index, Err(Rejection::water_connection_error(error.into())));
                        break;
                    }
                };
            if !Map::can_connect(fromproj, toproj, interpoint, pat) {
                record_link(index, Err(Rejection::InvalidConnection));
                continue;
            }
            let (profile_samples, prepared) = if let Some(work) = &mut water_work {
                let prepared = map
                    .prepare_resolved_connection(fromproj, toproj, interpoint, pat, work)
                    .and_then(|(samples, topology)| {
                        if checks_rail_overlap(pat) {
                            let edit = topology
                                .as_ref()
                                .expect("batch rail placement stages topology");
                            map.check_rail_overlap(
                                &edit.profile,
                                interpoint.is_none(),
                                pat.width(),
                                [fromproj.kind, toproj.kind],
                                &mut work.remaining,
                            )?;
                        }
                        Ok((samples, topology))
                    });
                match prepared {
                    Ok(prepared) => prepared,
                    Err(error) => {
                        let reason = Rejection::water_connection_error(error);
                        record_link(index, Err(reason));
                        if matches!(reason, Rejection::WaterWorkLimit | Rejection::TransitWorkLimit)
                            && work.remaining == 0
                        {
                            break;
                        }
                        continue;
                    }
                }
            } else {
                (0, None)
            };
            if let Some((topology, work)) = prepared.as_ref().zip(water_work.as_mut())
                .filter(|_| map.has_tram_tracks())
            {
                batch.remaining = work.remaining;
                let effects = &topology.tram_effects;
                let guarded = transit::guard_prepared_tram_edit(
                    sim, effects, pat.has_tram() && !effects.removes_track, batch,
                );
                work.remaining = batch.remaining;
                if let Err(reason) = guarded {
                    record_link(index, Err(reason));
                    if work.remaining == 0 {
                        break;
                    }
                    continue;
                }
            }
            if occupied_rail {
                let rail = sim.read::<crate::map_dynamic::transit::RailTransit>();
                let transit = sim.read::<crate::map_dynamic::Transit>();
                let work = water_work.as_mut().unwrap();
                batch.remaining = work.remaining;
                let result = rail
                    .check_occupied_egress(
                        &transit,
                        sim.world(),
                        &map,
                        &[fromproj.kind, toproj.kind],
                        batch,
                    )
                    .and_then(|()| {
                        let topology = prepared.as_ref().ok_or(Rejection::OccupiedTrack)?;
                        rail.check_egress_crossing(
                            &transit,
                            &topology.preview.deck,
                            pat.width(),
                            batch,
                        )
                    });
                work.remaining = batch.remaining;
                if let Err(reason) = result {
                    record_link(index, Err(reason));
                    continue;
                }
            }
            let cost = match Self::affordable_cost(
                sim,
                Government::connection_cost(fromproj.pos, toproj.pos, pat),
            ) {
                Ok(cost) => cost,
                Err(reason) => {
                    record_link(index, Err(reason));
                    continue;
                }
            };
            if let Some(work) = &mut water_work {
                work.spend_profile_samples(profile_samples);
            }
            // Earlier links of the batch have not rebased the entrances yet: the copy of the
            // map carries them, and is rebased on the roads of every link so far.
            let (reach, rebase) = if parking_present {
                let work = water_work
                    .as_mut()
                    .expect("parking edits share topology work");
                let replay_work = before_geometry - work.remaining;
                let reach = match map.retrim_reach([fromproj, toproj], &mut work.remaining) {
                    Ok(reach) => reach,
                    Err(_) => {
                        record_link(index, Err(Rejection::RoadWorkLimit));
                        break;
                    }
                };
                let staged = stage.stage(sim, &map, &reach, &mut work.remaining, |twin, remaining| {
                    spend_parking_work(remaining, replay_work)?;
                    let prepared = prepared.as_ref().map(|edit| edit.staged_on(twin));
                    twin.commit_prepared_connection(fromproj, toproj, interpoint, pat, prepared)
                        .map(|_| ())
                        .map_err(Rejection::water_connection_error)
                });
                match staged {
                    Ok(staged) => (reach, staged.map(|((), rebase)| rebase)),
                    Err(reason) => {
                        record_link(index, Err(reason));
                        if work.remaining == 0 {
                            break;
                        }
                        continue;
                    }
                }
            } else {
                (BTreeSet::new(), None)
            };
            let connected =
                match map.commit_prepared_connection(fromproj, toproj, interpoint, pat, prepared) {
                    Ok(connected) => connected,
                    Err(error) => {
                        stage.diverged();
                        record_link(index, Err(Rejection::water_connection_error(error)));
                        continue;
                    }
                };
            stage.accept(reach, rebase);
            for split in connected.splits.into_iter().flatten() {
                splits.insert(split.original, split);
            }
            for (index, id, pos) in [
                (from, connected.src, fromproj.pos),
                (to, connected.dst, toproj.pos),
            ] {
                endpoints[index] = Some(MapProject {
                    pos,
                    kind: ProjectKind::Intersection(id),
                });
                junctions.insert(id);
            }
            Self::charge_construction(sim, cost, construction);
            connected_any = true;
            record_link(index, Ok(connected.road));
        }
        // Keep junctions alive until every link naming them has been processed.
        // A merge replaces the roads of its entrances too: it is staged like a link, and the
        // junction is kept when an entrance would be left behind.
        let mut merged = BTreeMap::new();
        let mut guard_merge = |effects: &crate::map::TramEditEffects, remaining: &mut usize| {
            let mut budget = PrepareBudget::for_preview(*remaining);
            let result = transit::guard_prepared_tram_edit(sim, effects, false, &mut budget);
            *remaining = budget.remaining;
            result.is_ok()
        };
        for &junction in &junctions {
            let mut reach = BTreeSet::new();
            let mut rebase = None;
            let mut replay = None;
            if parking_present {
                let work = water_work
                    .as_mut()
                    .expect("parking edits share topology work");
                match map.merge_reach(junction, &mut work.remaining) {
                    Ok(Some(roads)) => reach = roads,
                    Ok(None) => continue,
                    Err(_) => break,
                }
                let mut staged_work = work.clone();
                let staged =
                    stage.stage(sim, &map, &reach, &mut work.remaining, |twin, remaining| {
                        staged_work.remaining = *remaining;
                        let mut before = staged_work.clone();
                        let merged = twin.merge_shallow_junction(junction, Some(&mut staged_work), Some(&mut guard_merge));
                        *remaining = staged_work.remaining;
                        let merged = merged.map_err(Rejection::water_connection_error)?;
                        if merged.is_some() {
                            // The live merge repeats the same geometry work. Reserve it
                            // before accepting the staged result and touching the live map.
                            let units = before.remaining - staged_work.remaining;
                            spend_parking_work(remaining, units)?;
                            before.remaining = units;
                            replay = Some(before);
                        }
                        Ok(merged)
                    });
                // Keep the remaining profile and deck allowances from the staged merge.
                staged_work.remaining = work.remaining;
                *work = staged_work;
                match staged {
                    Ok(Some((Some(_), prepared))) => rebase = Some(prepared),
                    Ok(Some((None, _))) => continue,
                    Ok(None) => {}
                    Err(_) if work.remaining == 0 => break,
                    Err(_) => continue,
                }
            }
            let result = map.merge_shallow_junction(
                junction, replay.as_mut().or(water_work.as_mut()), Some(&mut guard_merge),
            );
            match result {
                Ok(Some((old, new))) => {
                    merged.extend(old.into_iter().map(|id| (id, new)));
                    stage.accept(reach, rebase);
                }
                _ if replay.is_some() => stage.diverged(),
                Err(_) if water_work.as_ref().is_some_and(|work| work.remaining == 0) => break,
                _ => {}
            }
        }
        let mut survivors = BTreeMap::new();
        let mut follow_merge = |mut road| {
            let mut path = Vec::new();
            while let Some(&next) = merged.get(&road) {
                if let Some(&known) = survivors.get(&road) {
                    road = known;
                    break;
                }
                path.push(road);
                road = next;
            }
            for id in path {
                survivors.insert(id, road);
            }
            road
        };
        let links = details
            .into_iter()
            .map(|result| {
                result.map(|id| {
                    let mut pending = vec![id];
                    let mut roads = BTreeSet::new();
                    while let Some(id) = pending.pop() {
                        if let Some(split) = splits.get(&id) {
                            pending.extend(split.roads);
                        } else {
                            let id = follow_merge(id);
                            if map.roads().contains_key(id) {
                                roads.insert(id);
                            }
                        }
                    }
                    roads.into_iter().collect()
                })
            })
            .collect();
        let projects = endpoints
            .into_iter()
            .map(|project| {
                let ProjectKind::Intersection(id) = project?.kind else {
                    return None;
                };
                map.intersections().contains_key(id).then_some(id)
            })
            .collect();
        let mut outcomes = sim.write::<CommandOutcomes>();
        let index = outcomes.command_ranges.len();
        outcomes
            .connections
            .insert(index, ConnectionBatchOutcome { links, projects });
        let parking_rebase = stage.rebase;
        map.check_invariants();
        if shared_topology {
            if let Some(work) = water_work {
                batch.remaining = work.remaining;
            }
        }
        drop(outcomes);
        drop(map);
        reanchor_parking(sim, parking_rebase);
        if connected_any {
            traffic.reconcile(sim, &junctions, false);
        }
        sim.map().check_invariants();
        Ok(connected_any)
    }

    fn apply_one(
        &self,
        sim: &mut Simulation,
        construction: BudgetCategory,
        cost: Money,
        prepared: Option<transit::PreparedTransit>,
        budget: &mut PrepareBudget,
    ) -> Result<(), Rejection> {
        match *self {
            MapRemoveRoad(_) | MapRemoveIntersection(_) => {
                let target = match *self {
                    MapRemoveRoad(id) => ProjectKind::Road(id),
                    MapRemoveIntersection(id) => ProjectKind::Intersection(id),
                    _ => unreachable!(),
                };
                let (joints, removed) = {
                    let map = sim.map();
                    match target {
                        ProjectKind::Road(id) => {
                            let road = map.get(id).ok_or(Rejection::MissingReference)?;
                            (BTreeSet::from([road.src, road.dst]), BTreeSet::from([id]))
                        }
                        ProjectKind::Intersection(id) => {
                            let joint = map.get(id).ok_or(Rejection::MissingReference)?;
                            let roads: BTreeSet<_> = joint.roads.iter().copied().collect();
                            let joints = roads
                                .iter()
                                .filter_map(|road| map.roads()[*road].other_end(id))
                                .chain(std::iter::once(id))
                                .collect();
                            (joints, roads)
                        }
                        _ => unreachable!(),
                    }
                };
                let retired = sim
                    .read::<crate::transportation::DrivewayTraffic>()
                    .properties
                    .private_sites_on(&removed);
                let remove = |map: &mut Map| {
                    match target {
                        ProjectKind::Road(id) => map.try_remove_road(id).map(|_| ()),
                        ProjectKind::Intersection(id) => map.try_remove_intersection(id),
                        _ => unreachable!(),
                    }
                    .map_err(Rejection::water_connection_error)
                };
                let rebase = stage_single(
                    sim,
                    &mut budget.remaining,
                    retired.clone(),
                    None,
                    |map, remaining| map.reach_around(joints.clone(), removed, remaining),
                    |twin, _| remove(twin),
                )?;
                let traffic =
                    crate::map_dynamic::RoadEditTraffic::capture(sim, &sim.map(), [target]);
                remove(&mut sim.map_mut())?;
                for site in retired {
                    crate::transportation::evacuate_site_parking(sim, site);
                    sim.write::<crate::transportation::DrivewayTraffic>()
                        .properties
                        .remove_empty(site, &mut sim.write::<ParkingManagement>());
                }
                reanchor_parking(sim, rebase);
                traffic.reconcile(sim, &joints, true);
            }
            MapRemoveBuilding(id) => {
                if !crate::souls::lifecycle::remove_site(sim, id) {
                    return Err(Rejection::MutationFailed);
                }
            }
            MapStartDemolition { .. } => unreachable!("handled by apply_in_batch"),
            ConstructionCheckpoint { .. }
            | UndoConstruction
            | RedoConstruction
            | MoveBuilding { .. } => {
                unreachable!("handled by the construction command layer")
            }
            RemoveProp {
                building,
                ref model,
                ref name,
            } => {
                // The model and the name are checked against the manifest by the renderer, the
                // only one that knows them: a removal that matches no prop is inert.
                sim.write::<crate::map::RemovedProps>()
                    .remove(building, model, name);
            }
            RestoreProps { building } => {
                sim.write::<crate::map::RemovedProps>().restore(building);
            }
            MapRetrofitFireApron { .. } => unreachable!("prepared fire apron"),
            MapRetrofitServiceAccess { .. } => unreachable!("service retrofit requires preparation"),
            MapBuildHouse(id) => {
                let building = sim
                    .map_mut()
                    .build_house(id)
                    .ok_or(Rejection::MutationFailed)?;
                sim.write::<BuildingInfos>().insert(building);
                residence::on_house_built(sim, building);
            }
            MapMakeConnection { .. }
            | MapReplaceConnection { .. }
            | MapMakeWalkingPath { .. }
            | MapMakeMultipleConnections(..)
            | MapUpgradeRoad { .. }
            | MapSetJunctionRules { .. }
            | EditWater(_)
            | BuyTile { .. }
            | ZonePaint { .. } => {
                unreachable!()
            }
            MapUpdateIntersectionPolicy { .. } | MapConvertRoundabout { .. } => {
                unreachable!("prepared intersection policy")
            }
            MapBuildSpecialBuilding { .. }
            | MapPlaceParkingGarage { .. }
            | MapPlaceParkingLot { .. }
            | MapForceParkingLot { .. } => unreachable!(),
            SetBuildingParkingOpen { building, open } => {
                if !sim
                    .write::<crate::transportation::DrivewayTraffic>()
                    .properties
                    .set_open(building, open)
                {
                    return Err(Rejection::MissingReference);
                }
            }
            SetGameTime(gt) => {
                let mut time = sim.write::<GameTime>();
                sim.write::<Budget>().shift_clock(time.tick, gt.tick);
                *time = GameTime::new(gt.tick);
            }
            SetTaxRate {
                zone,
                rate_permille,
            } => sim.write::<Budget>().set_tax_rate(zone, rate_permille),
            TransitAddTramStop { .. }
            | TransitAddStop { .. }
            | TransitAddRailPlatform { .. }
            | TransitCreateRailLine { .. }
            | TransitSetRailSchedule { .. }
            | TransitRemoveStop { .. }
            | TransitCreateLine { .. }
            | TransitEditLine { .. }
            | TransitRemoveLine { .. }
            | TransitSetVehicles { .. }
            | TransitSetFare { .. } => {
                transit::apply(sim, self, prepared.ok_or(Rejection::MissingReference)?)?
            }
            AddTrain {
                dist: _,
                n_wagons: _,
                lane: _,
            } => {}
            SpawnTrain {
                ref wagons,
                lane,
                dist,
            } => {
                spawn_train(sim, wagons, RailWagonKind::Freight, lane, dist)
                    .ok_or(Rejection::MutationFailed)?;
            }

            MapLoadParis => {
                load_parismap(&mut sim.map_mut()).map_err(|_| Rejection::WaterConfigured)?;
            }
            MapLoadTestField { pos, size, spacing } => {
                load_testfield(&mut sim.map_mut(), pos, size, spacing)
                    .map_err(|_| Rejection::WaterConfigured)?;
            }
            SetFreightTerminalPolicy {
                terminal,
                expected_policy_revision,
                policy,
            } => {
                crate::economy::cargo::terminal::set_policy(
                    sim,
                    terminal,
                    expected_policy_revision,
                    policy,
                )?;
            }
            SetWarehouseRestock {
                depot,
                expected_revision,
                limits,
            } => {
                crate::economy::cargo::terminal::set_restock(
                    sim,
                    depot,
                    expected_revision,
                    limits,
                )?;
            }
            SetWarehousePolicy { building, policy } => {
                let company = Self::warehouse_company(sim, building)?;
                let has_access = {
                    let map = sim.map();
                    map.get(building)
                        .and_then(|site| site.connected_road)
                        .and_then(|road| map.get(road))
                        .is_some_and(|road| {
                            road.lanes_iter()
                                .any(|(_, kind)| kind == crate::map::LaneKind::Driving)
                        })
                };
                if !has_access {
                    return Err(Rejection::InvalidWarehouse);
                }
                CargoBook::set_warehouse_policy(sim, company, policy);
            }
            SetLotLayout(layout) => sim.map_mut().set_lot_layout(layout),
            Init(_) => return Err(Rejection::UnexpectedInit),
            DistrictCreate { .. }
            | DistrictPaint { .. }
            | DistrictSetPolicy { .. }
            | DistrictEdit { .. }
            | DistrictRemove { .. } => unreachable!("district edits commit from prepared actions"),
            UpdateZone { building, ref zone } => {
                sim.map_mut()
                    .update_zone(building, zone.clone())
                    .ok_or(Rejection::MutationFailed)?;
            }
            SpawnRandomCars { n_cars } => {
                for _ in 0..n_cars {
                    let mut pm = sim.write::<ParkingManagement>();
                    let map = sim.map();
                    let mut rng = sim.write::<RandProvider>();

                    let Some(spot) = pm.reserve_random_free_spot(&map.parking, rng.next_u64())
                    else {
                        continue;
                    };

                    drop((map, pm, rng));

                    let Some(v_id) = spawn_parked_vehicle_with_spot(sim, VehicleKind::Car, spot)
                    else {
                        continue;
                    };
                    unpark(sim, v_id);

                    sim.write::<RandomVehicles>().vehicles.insert(v_id);
                }
            }
            SendMessage { ref message } => {
                sim.write::<MultiplayerState>()
                    .chat
                    .add_message(message.clone());
            }
            Terraform {
                kind,
                amount,
                center,
                radius,
                level,
                slope,
            } => {
                let tick = sim.read::<GameTime>().tick;
                sim.map_mut()
                    .terraform(tick, kind, center, radius, amount, level, slope);
            }
        }
        Self::charge_construction(sim, cost, construction);
        Ok(())
    }

    pub(crate) fn bootstrap(
        sim: &mut Simulation,
        options: SimulationOptions,
        origin: MapOrigin,
    ) -> Result<(), Rejection> {
        let tick = sim.read::<GameTime>().tick;
        if tick.0 != crate::INITIAL_TICK || sim.resources.try_read::<SimulationOptions>().is_ok() {
            return Err(Rejection::UnexpectedInit);
        }
        if origin.validate_options(options).is_err() {
            return Err(Rejection::InvalidInitOptions);
        }
        info!("Initializing world with {options:?}");
        if options.terrain_size > 0 {
            generate_terrain(sim, options)?;
            if let crate::map::LandRecipe::NativeFlatV1 { .. } = options.land_recipe {
                crate::map::procgen::commission_native_land(sim, options)
                    .map_err(Rejection::LandSetup)?;
                sim.map()
                    .validate_commissioned_reserves(options.land_recipe)
                    .map_err(Rejection::LandSetup)?;
            } else if origin.constructor == MapConstructor::NewGame {
                let starter_built = build_starting_external_trading(sim);
                if options.preset == MapPreset::Waters && !starter_built {
                    return Err(Rejection::MutationFailed);
                }
            }
        }
        sim.insert(RandProvider::for_world(options.seed));
        sim.write::<ProgressionState>().mode = options.progression;
        sim.insert(Government {
            money: Money::new_bucks(i64::from(options.starting_money_bucks)),
        });
        {
            let mut replay = sim.write::<Replay>();
            replay.enabled = options.save_replay;
            if replay.enabled {
                replay.push(tick, Init(Box::new(options)));
            }
        }
        if origin.constructor.is_authored() {
            sim.map_mut()
                .set_lot_layout(origin.initial_lot_layout.expect("validated authored layout"));
        }
        sim.resources.insert(options);
        sim.resources.insert(origin);
        Ok(())
    }
}

fn generate_terrain(sim: &mut Simulation, options: SimulationOptions) -> Result<(), Rejection> {
    info!("generating terrain..");
    let t = Instant::now();

    let size = options.terrain_size;
    let environment = match options.preset {
        MapPreset::Waters => crate::map::procgen::generate_waters(size, size, options.seed)
            .map_err(|_| Rejection::WaterEditFailed)?,
        _ => Environment::from_options(options),
    };
    if !sim.map_mut().install_environment(environment) {
        return Err(Rejection::UnexpectedInit);
    }
    info!("took {}s", t.elapsed().as_secs_f32());
    Ok(())
}

fn build_starting_external_trading(sim: &mut Simulation) -> bool {
    let c = vec3(3000.0 + 72.2 / 2.0, 200.0 / 2.0 + 1.0, 0.0);
    let obb = OBB::new(c.xy(), -Vec2::X, 72.2, 200.0);

    let [offy, _] = obb.axis().map(|x| x.normalize().z(0.0));

    let pat = LanePatternBuilder::new().rail(true).build();

    let road = {
        let mut map = sim.map_mut();
        let ground = |pos: Vec3| {
            MapProject::ground(
                pos.xy()
                    .z(map.environment().height(pos.xy()).unwrap_or(pos.z)),
            )
        };
        let from = ground(c - offy * 100.0);
        let to = ground(c + offy * 120.0);
        map.make_connection(from, to, None, &pat)
    };

    let external_trading = sim.map_mut().build_special_building(
        &obb,
        BuildingKind::ExternalTrading,
        BuildingGen::NoWalkway {
            door_pos: Vec2::ZERO,
        },
        None,
        None,
    );

    if let Some(id) = external_trading {
        sim.write::<BuildingInfos>().insert(id);
        road.is_some_and(|(_, road)| sim.map().get(road).is_some())
    } else {
        log::error!("failed to build external trading");
        false
    }
}

impl FromIterator<WorldCommands> for WorldCommands {
    fn from_iter<T: IntoIterator<Item = WorldCommands>>(iter: T) -> Self {
        Self {
            commands: iter
                .into_iter()
                .flat_map(|x: WorldCommands| x.commands)
                .collect(),
        }
    }
}

impl From<Vec<WorldCommand>> for WorldCommands {
    fn from(commands: Vec<WorldCommand>) -> Self {
        Self { commands }
    }
}

impl From<&WorldCommands> for Vec<WorldCommand> {
    fn from(x: &WorldCommands) -> Self {
        x.commands.clone()
    }
}

#[cfg(test)]
#[test]
fn road_preview_dry_single_connections_debit_the_same_batch_allowance() {
    crate::tests::init_test_simulation();
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let pat = LanePatternBuilder::new().build();
    let connection = |y| MapMakeConnection {
        from: MapProject::ground(vec3(100., y, 0.)),
        to: MapProject::ground(vec3(260., y, 0.)),
        inter: None,
        pat: pat.clone(),
    };
    let (first, second) = (connection(200.), connection(400.));
    let mut batch = PrepareBudget::new(&[&first, &second], sim.map().environment());
    assert!(!batch.shared_topology);
    let before = batch.remaining;
    assert_eq!(
        first.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut batch),
        None
    );
    assert!(batch.remaining < before);
    batch.remaining = 1;
    assert_eq!(
        second.apply_in_batch(&mut sim, BudgetCategory::Construction, &mut batch),
        Some(Rejection::WaterWorkLimit),
    );
    assert_eq!(sim.map().roads().len(), 1);
}

#[cfg(test)]
#[test]
fn p7_mixed_dry_connections_share_remaining_work_at_each_index() {
    use crate::map::road_edit::road_edit_stamp;
    use common::saveload::{Bincode, Encoder};
    drop(crate::tests::TestCtx::new());
    let mut sim = Simulation::new_authored_flat(2, 6042).unwrap();
    let project = |x, y| MapProject::ground(vec3(x, y, 0.0));
    let pattern = LanePatternBuilder::new().build();
    let single = MapMakeConnection {
        from: project(100.0, 200.0),
        to: project(600.0, 200.0),
        inter: None,
        pat: pattern.clone(),
    };
    sim.apply_commands([&single]);
    let road = sim.map().roads().keys().next().unwrap();
    let edit = MapUpgradeRoad {
        road,
        expected: road_edit_stamp(&sim, road, &mut PrepareBudget::for_preview(1_000)).unwrap(),
        change: RoadUpgrade::Replace(pattern.clone()),
        quote: Bincode::decode(&Bincode::encode(&0u64).unwrap()).unwrap(),
    };
    let single = MapMakeConnection {
        from: project(100.0, 400.0),
        to: project(600.0, 400.0),
        inter: None,
        pat: pattern.clone(),
    };
    let projects = [project(100.0, 500.0), project(600.0, 500.0)];
    let links = [(0, 1, None, pattern.clone()), (0, 1, None, pattern)];
    let multiple = MapMakeMultipleConnections(projects.to_vec(), links.to_vec());
    let mut budget = PrepareBudget::new(&[&edit, &single, &multiple], sim.map().environment());
    assert!(!sim.map().needs_topology_preparation());
    budget.remaining = 1;
    let before = sim.hashes();
    let single_result = single.prepare_single(&sim, &mut budget).err();
    sim.write::<CommandOutcomes>().clear();
    multiple
        .apply_connections(
            &mut sim,
            &projects,
            &links,
            BudgetCategory::Construction,
            &mut budget,
        )
        .unwrap();
    assert_eq!(single_result, Some(Rejection::WaterWorkLimit));
    assert_eq!(
        sim.read::<CommandOutcomes>()
            .connection_batch(0)
            .unwrap()
            .links,
        [
            Err(Rejection::WaterWorkLimit),
            Err(Rejection::WaterWorkLimit)
        ]
    );
    assert_eq!(sim.hashes(), before);
}

/// A loop of streets with a public garage whose entrance is on the lower street at x = 150.
#[cfg(test)]
fn street_with_a_public_garage() -> (crate::tests::TestCtx, BuildingID) {
    use crate::map::building_parking::parking_entrance_near;

    let ctx = crate::tests::TestCtx::new();
    ctx.build_roads(&[
        vec3(75.0, 100.0, 0.0),
        vec3(450.0, 100.0, 0.0),
        vec3(450.0, 280.0, 0.0),
        vec3(75.0, 280.0, 0.0),
        vec3(75.0, 100.0, 0.0),
    ]);
    let entrance = parking_entrance_near(&ctx.g.map(), vec3(150.0, 119.0, 0.0)).unwrap();
    let mut ctx = ctx;
    ctx.g.apply_commands([&MapPlaceParkingGarage {
        kind: GarageKind::MultiStorey,
        entrance,
    }]);
    let garage = ctx
        .g
        .read::<CommandOutcomes>()
        .parking_garage(0)
        .unwrap()
        .unwrap();
    (ctx, garage)
}

#[cfg(test)]
#[test]
fn parking_preflight_uses_the_work_left_after_connection_geometry() {
    use crate::map::{map_clones, ProjectFilter, SmallRoadPreset};

    for edit in ["road", "path", "batch"] {
        let (mut ctx, _) = street_with_a_public_garage();
        let map = ctx.g.map();
        let at = vec3(300.0, 103.0, 0.0);
        let hit = map.project(at, 4.0, ProjectFilter::ROAD);
        let to = MapProject::ground(vec3(300.0, 160.0, 0.0));
        let pattern = SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern();
        let command = match edit {
            "road" => MapMakeConnection {
                from: hit,
                to,
                inter: None,
                pat: pattern,
            },
            "path" => MapMakeWalkingPath {
                from: map.pick_path_attachment(hit.kind, at).unwrap(),
                to: map.pick_path_ground(30_000, 16_000).unwrap(),
                control: None,
            },
            "batch" => MapMakeMultipleConnections(vec![hit, to], vec![(0, 1, None, pattern)]),
            _ => unreachable!(),
        };
        let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        budget.shared_topology = true;
        command
            .guard_driveways(&ctx.g, &mut budget.remaining)
            .unwrap();
        if let MapMakeMultipleConnections(projects, links) = &command {
            let mut work = WaterTopologyWork::new();
            work.remaining = budget.remaining;
            let from = map
                .resolve_water_connection_endpoint(projects[0], &mut work.remaining)
                .unwrap()
                .unwrap();
            let to = map
                .resolve_water_connection_endpoint(projects[1], &mut work.remaining)
                .unwrap()
                .unwrap();
            map.prepare_resolved_connection(from, to, None, &links[0].3, &mut work)
                .unwrap();
            budget.remaining = work.remaining;
        } else {
            command.prepare_single(&ctx.g, &mut budget).unwrap();
        }
        let preparation = MAX_WATER_BATCH_WORK - budget.remaining;
        let copy = map.stage_cost();
        assert!(preparation > 1 && copy > 1);
        budget.remaining = preparation + copy - 1;
        drop(map);

        let before = ctx.g.hashes();
        let copies = map_clones();
        ctx.g.write::<CommandOutcomes>().clear();
        let rejection =
            command.apply_in_batch(&mut ctx.g, BudgetCategory::Construction, &mut budget);
        let rejection = if edit == "batch" {
            ctx.g
                .read::<CommandOutcomes>()
                .connection_batch(0)
                .unwrap()
                .links[0]
                .as_ref()
                .err()
                .copied()
        } else {
            rejection
        };
        assert_eq!(rejection, Some(Rejection::RoadWorkLimit), "{edit}");
        assert_eq!(
            budget.remaining, 0,
            "{edit} did not debit the shared budget"
        );
        assert_eq!(map_clones(), copies, "{edit} copied the map past the limit");
        assert_eq!(ctx.g.hashes(), before, "{edit} changed the live world");
    }
}

/// A street split where the garage's entrance is cannot be followed by it. The edit guards
/// refuse such a split before it is prepared; the staged rebase is what stands behind them,
/// so the edit is committed here as the guards would let it through.
#[cfg(test)]
#[test]
fn a_split_that_strands_a_public_garage_is_refused_with_the_map_as_it_was() {
    let (mut ctx, garage) = street_with_a_public_garage();
    let project = |x| {
        ctx.g
            .map()
            .project(vec3(x, 100.0, 0.0), 2.0, crate::map::ProjectFilter::ROAD)
    };
    let link = |x| MapMakeConnection {
        from: project(x),
        to: MapProject::ground(vec3(x, 160.0, 0.0)),
        inter: None,
        pat: crate::map::SmallRoadPreset::LocalOneWay {
            curb_parking: false,
        }
        .lane_pattern(),
    };
    let (near, far) = (link(150.0), link(300.0));
    let sim = &mut ctx.g;

    let before = sim.hashes();
    let roads = sim.map().roads().len();
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let refused = near
        .prepare_single(sim, &mut budget)
        .and_then(|prepared| prepared.commit(sim, BudgetCategory::Construction, &mut budget));
    assert_eq!(refused, Err(Rejection::ParkingEntranceTooClose));
    assert_eq!(sim.map().roads().len(), roads, "a refused split left roads");
    assert_eq!(sim.hashes(), before, "a refused split changed the world");
    assert!(sim.building_parking(garage).is_some());

    // The same edit well away from the entrance is made, and the garage follows it.
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    far.prepare_single(sim, &mut budget)
        .and_then(|prepared| prepared.commit(sim, BudgetCategory::Construction, &mut budget))
        .unwrap();
    assert!(sim.map().roads().len() > roads);
    let entrance = sim.building_parking(garage).unwrap().entrance;
    assert_eq!(
        sim.map()
            .pick_curb(entrance.road, entrance.side, entrance.station_cm),
        Some(entrance)
    );
}

#[cfg(test)]
#[test]
fn a_footpath_that_strands_a_public_garage_is_refused_with_the_map_as_it_was() {
    use crate::map::ProjectFilter;

    let (mut ctx, garage) = street_with_a_public_garage();
    let path = |x: f32| {
        let map = ctx.g.map();
        let at = vec3(x, 103.0, 0.0);
        let hit = map.project(at, 2.0, ProjectFilter::ROAD | ProjectFilter::INTER);
        MapMakeWalkingPath {
            from: map.pick_path_attachment(hit.kind, at).unwrap(),
            to: map.pick_path_ground((x * 100.0) as i32, 16_000).unwrap(),
            control: None,
        }
    };
    let (near, far) = (path(150.0), path(300.0));
    let sim = &mut ctx.g;
    let before = sim.hashes();
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    let refused = near
        .prepare_single(sim, &mut budget)
        .and_then(|prepared| prepared.commit(sim, BudgetCategory::Construction, &mut budget));
    assert_eq!(refused, Err(Rejection::ParkingEntranceTooClose));
    assert_eq!(sim.hashes(), before, "a refused footpath changed the world");
    let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
    far.prepare_single(sim, &mut budget)
        .and_then(|prepared| prepared.commit(sim, BudgetCategory::Construction, &mut budget))
        .unwrap();
    assert!(sim.building_parking(garage).is_some());
}

// A link of a batch is refused on its own: the others are made.
#[cfg(test)]
#[test]
fn a_batch_link_that_strands_a_public_garage_is_refused_and_the_others_are_made() {
    let (mut ctx, garage) = street_with_a_public_garage();
    let sim = &mut ctx.g;
    let on_street = |x| {
        sim.map()
            .project(vec3(x, 100.0, 0.0), 2.0, crate::map::ProjectFilter::ROAD)
    };
    let projects = vec![
        on_street(150.0),
        MapProject::ground(vec3(150.0, 160.0, 0.0)),
        on_street(300.0),
        MapProject::ground(vec3(300.0, 160.0, 0.0)),
    ];
    let pattern = crate::map::SmallRoadPreset::LocalOneWay {
        curb_parking: false,
    }
    .lane_pattern();
    let links = vec![(0, 1, None, pattern.clone()), (2, 3, None, pattern)];
    let roads = sim.map().roads().len();
    sim.write::<CommandOutcomes>().clear();
    MapMakeMultipleConnections(projects.clone(), links.clone())
        .apply_connections(
            sim,
            &projects,
            &links,
            BudgetCategory::Construction,
            &mut PrepareBudget::for_preview(MAX_WATER_BATCH_WORK),
        )
        .unwrap();
    let outcome = sim
        .read::<CommandOutcomes>()
        .connection_batch(0)
        .unwrap()
        .links
        .clone();
    assert_eq!(outcome[0], Err(Rejection::ParkingEntranceTooClose));
    assert!(outcome[1].is_ok(), "{outcome:?}");
    assert!(sim.map().roads().len() > roads);
    let entrance = sim.building_parking(garage).unwrap().entrance;
    assert_eq!(
        sim.map()
            .pick_curb(entrance.road, entrance.side, entrance.station_cm),
        Some(entrance)
    );
}

impl Simulation {
    pub fn quote_surface_lot(&self, draft: SurfaceLotDraft) -> Result<(u64, Money), Rejection> {
        self.preview_surface_lot(draft, false)
            .map(|preview| (preview.quote, preview.cost))
    }

    pub fn preview_surface_lot(
        &self,
        draft: SurfaceLotDraft,
        force: bool,
    ) -> Result<SurfaceLotPlacementPreview, Rejection> {
        let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        WorldCommand::prepare_surface_placement(self, draft, force, &mut budget)
            .map(|(_, _, preview, _)| preview)
    }
}

/// What a stage stands behind, with the edits made on the copy by hand.
#[cfg(test)]
mod parking_stage {
    use super::{ParkingStage, Rejection, MAX_WATER_BATCH_WORK};
    use std::collections::BTreeSet;

    #[test]
    fn int015h_roundabout_rebase_refuses_before_mutation() {
        use super::{BudgetCategory, PrepareBudget, WorldCommand};
        use crate::map::building_parking::{
            parking_entrance_near, LotFrame, LotMouth, MouthUse, SurfaceLotDraft,
        };
        use crate::map::RoundaboutPolicy;
        use crate::tests::TestCtx;
        use common::saveload::{Bincode, Encoder};
        use geom::vec3;

        let mut ctx = TestCtx::new();
        let center = vec3(250.0, 300.0, 0.0);
        for end in [
            vec3(440.0, 300.0, 0.0),
            vec3(250.0, 470.0, 0.0),
            vec3(60.0, 300.0, 0.0),
            vec3(250.0, 150.0, 0.0),
        ] {
            ctx.build_roads(&[center, end]);
        }
        let sim = &mut ctx.g;
        let mut buildings = Vec::new();
        for x in [125.0, 375.0] {
            let at = parking_entrance_near(&sim.map(), vec3(x, 315.0, 0.0)).unwrap();
            let draft = SurfaceLotDraft {
                frame: LotFrame::Curb(at),
                width_blocks: 2,
                mouths: [
                    Some(LotMouth {
                        at,
                        mode: MouthUse::Both,
                    }),
                    None,
                ],
                foot_gate: None,
            };
            let (quote, _) = sim.quote_surface_lot(draft).unwrap();
            sim.apply_commands([&WorldCommand::MapPlaceParkingLot { draft, quote }]);
            let lot = sim
                .read::<super::CommandOutcomes>()
                .parking_lot(0)
                .unwrap()
                .unwrap();
            buildings.push(sim.map().parking_lot_building(lot).unwrap());
        }
        let (inter, mut turn, light) = {
            let map = sim.map();
            let joint = map
                .intersections()
                .values()
                .find(|j| j.roads.len() == 4)
                .unwrap();
            (joint.id, joint.turn_policy, joint.light_policy)
        };
        turn.roundabout = Some(RoundaboutPolicy {
            radius: RoundaboutPolicy::min_radius(4).unwrap(),
        });
        let convert = |quote| WorldCommand::MapConvertRoundabout {
            inter,
            turn,
            light,
            force: false,
            quote,
        };
        let command = convert(convert(None).preview(sim).unwrap().roundabout_quote);
        let snapshot = Bincode::encode(sim).unwrap();
        let mut successful: crate::Simulation = Bincode::decode(&snapshot).unwrap();
        let mut full_budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let prepared = command
            .prepare_single(&successful, &mut full_budget)
            .unwrap();
        let after_geometry = full_budget.remaining;
        prepared
            .commit(
                &mut successful,
                BudgetCategory::Construction,
                &mut full_budget,
            )
            .unwrap();
        for building in buildings {
            let old = sim.building_parking(building).unwrap().entrance;
            let new = successful.building_parking(building).unwrap().entrance;
            assert_ne!(old, new);
            assert_eq!(
                successful
                    .map()
                    .pick_curb(new.road, new.side, new.station_cm),
                Some(new)
            );
        }

        // Exhaust the work on the second rebase, after the first lot has been staged.
        let mut budget = PrepareBudget::for_preview(MAX_WATER_BATCH_WORK);
        let prepared = command.prepare_single(sim, &mut budget).unwrap();
        budget.remaining = (after_geometry - full_budget.remaining).saturating_sub(1);
        let before = sim.hashes();
        let revision = sim.map().road_preview_revision();
        assert_eq!(
            prepared.commit(sim, BudgetCategory::Construction, &mut budget),
            Err(Rejection::RoadWorkLimit)
        );
        assert_eq!(sim.map().road_preview_revision(), revision);
        assert_eq!(sim.hashes(), before);
        let restored: crate::Simulation = Bincode::decode(&Bincode::encode(sim).unwrap()).unwrap();
        assert_eq!(restored.hashes(), before);
    }

    #[test]
    fn a_stage_copies_once_and_charges_again_after_a_refusal() {
        let (ctx, garage) = super::street_with_a_public_garage();
        let sim = &ctx.g;
        let street = sim.building_parking(garage).unwrap().entrance.road;
        let map = sim.map();
        let reach = BTreeSet::from([street]);
        let mut stage = ParkingStage::default();
        let mut remaining = MAX_WATER_BATCH_WORK;

        let before = crate::map::map_clones();
        let staged = stage.stage(sim, &map, &reach, &mut remaining, |_, _| Ok(()));
        assert!(matches!(staged, Ok(Some(_))));
        stage.accept(reach.clone(), staged.unwrap().map(|((), rebase)| rebase));
        // The copy takes the next edit, whether or not it reaches an entrance.
        let elsewhere = BTreeSet::new();
        assert!(matches!(
            stage.stage(sim, &map, &elsewhere, &mut remaining, |_, _| Ok(())),
            Ok(Some(_))
        ));
        assert_eq!(crate::map::map_clones() - before, 1);

        let before_refusal = remaining;
        let refused = stage.stage(sim, &map, &reach, &mut remaining, |twin, _| {
            twin.try_remove_road(street)
                .map(|_| ())
                .map_err(Rejection::water_connection_error)
        });
        assert!(matches!(refused, Err(Rejection::ParkingEntranceTooClose)));
        assert!(
            remaining < before_refusal,
            "the refused edit did not spend work"
        );
        assert!(stage.twin.is_none(), "the copy kept a refused edit");
        assert!(map.get(street).is_some(), "the live map was edited");
        let before_retry = remaining;
        assert!(matches!(
            stage.stage(sim, &map, &reach, &mut remaining, |_, _| Ok(())),
            Ok(Some(_))
        ));
        assert_eq!(crate::map::map_clones() - before, 2);
        assert!(before_retry - remaining >= map.stage_cost());
    }

    #[test]
    fn a_merge_that_strands_a_public_garage_leaves_the_junction_as_it_was() {
        let (ctx, garage) = super::street_with_a_public_garage();
        let sim = &ctx.g;
        let street = sim.building_parking(garage).unwrap().entrance.road;
        let map = sim.map();
        let reach = BTreeSet::from([street]);
        let mut stage = ParkingStage::default();
        let mut remaining = MAX_WATER_BATCH_WORK;
        let strands = stage.stage(sim, &map, &reach, &mut remaining, |twin, _| {
            twin.try_remove_road(street)
                .map(|_| true)
                .map_err(Rejection::water_connection_error)
        });
        assert!(matches!(strands, Err(Rejection::ParkingEntranceTooClose)));
        assert!(stage.twin.is_none());
        assert!(matches!(
            stage.stage(sim, &map, &reach, &mut remaining, |_, _| Ok(false)),
            Ok(Some((false, _)))
        ));
        // Nothing hangs on the roads a merge far from the garage reaches, and no copy exists.
        let mut stage = ParkingStage::default();
        assert!(matches!(
            stage.stage(sim, &map, &BTreeSet::new(), &mut remaining, |_, _| Ok(true)),
            Ok(None)
        ));
        assert!(stage.twin.is_none());
    }

    /// What a copy of the map costs on grids of growing size, and what the stage charges for it.
    #[test]
    #[ignore = "measurement: prints the cost of the copy the stage makes"]
    fn parking_stage_copy_cost_report() {
        use crate::{Simulation, SimulationOptions};
        use std::time::Instant;

        crate::tests::init_test_simulation();
        for (size, spacing) in [(20u32, 40.0f32), (40, 40.0), (80, 40.0)] {
            let sim = Simulation::new_with_options(SimulationOptions {
                terrain_size: 8,
                save_replay: false,
                ..SimulationOptions::LEGACY
            });
            crate::map::procgen::load_testfield(
                &mut sim.map_mut(),
                geom::vec2(100.0, 100.0),
                size,
                spacing,
            )
            .unwrap();
            let map = sim.map();
            let started = Instant::now();
            let mut copy = map.clone();
            let cloned = started.elapsed();
            let start = map.roads().keys().next().unwrap();
            let started = Instant::now();
            let _ = copy.try_remove_road(start);
            let written = started.elapsed();
            eprintln!(
                "COPYCOST grid {size}x{size}: {} roads, {} lanes, {} intersections, {} buildings, {} lots; charged {} units; clone {:?}, first write {:?}",
                map.roads().len(),
                map.lanes().len(),
                map.intersections().len(),
                map.buildings().len(),
                map.lots().len(),
                map.stage_cost(),
                cloned,
                written,
            );
        }
    }

    #[test]
    fn a_stage_is_charged_for_the_copies_it_makes_and_stops_at_its_budget() {
        let (ctx, garage) = super::street_with_a_public_garage();
        let sim = &ctx.g;
        let street = sim.building_parking(garage).unwrap().entrance.road;
        let map = sim.map();
        let reach = BTreeSet::from([street]);
        let mut stage = ParkingStage::default();
        let before = crate::map::map_clones();
        let mut remaining = map.stage_cost();
        assert!(matches!(
            stage.stage(sim, &map, &reach, &mut remaining, |_, _| Ok(())),
            Err(Rejection::RoadWorkLimit)
        ));
        assert_eq!(remaining, 0);
        assert_eq!(crate::map::map_clones(), before);

        // A later edit with empty reach still has to pay for scanning earlier reach.
        let other = map.roads().keys().find(|&road| road != street).unwrap();
        stage.accept(BTreeSet::from([other]), None);
        assert!(matches!(
            stage.stage(sim, &map, &BTreeSet::new(), &mut remaining, |_, _| Ok(())),
            Err(Rejection::RoadWorkLimit)
        ));
        assert_eq!(crate::map::map_clones(), before);
    }
}
