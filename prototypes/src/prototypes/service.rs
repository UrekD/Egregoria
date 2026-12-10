use std::ops::Deref;

use mlua::{FromLua, Lua, Table, Value};
use serde::{Deserialize, Serialize};

use crate::{
    get_lua, get_lua_opt, try_prototype, GoodsCompanyID, GoodsCompanyPrototype, Money, Prototype,
    ServiceID,
};

pub const DEFAULT_WATER_SERVICE_DISTANCE_M: f32 = 48.0;
pub const MAX_WATER_SERVICE_DISTANCE_M: f32 = 128.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ServiceKind {
    Health,
    Fire,
    Police,
    School,
    Garbage,
    Park,
    WaterPump,
    SewageOutlet,
}

impl<'lua> FromLua<'lua> for ServiceKind {
    fn from_lua(value: Value<'lua>, lua: &'lua Lua) -> mlua::Result<Self> {
        let kind = String::from_lua(value, lua)?;
        match kind.as_str() {
            "health" => Ok(Self::Health),
            "fire" => Ok(Self::Fire),
            "police" => Ok(Self::Police),
            "school" => Ok(Self::School),
            "garbage" => Ok(Self::Garbage),
            "park" => Ok(Self::Park),
            "water_pump" => Ok(Self::WaterPump),
            "sewage_outlet" => Ok(Self::SewageOutlet),
            _ => Err(mlua::Error::external(format!(
                "Unknown service kind: {kind}"
            ))),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct FireServiceSpec {
    pub ignition_hourly_denominator: u32,
    /// Fire trucks the station keeps, each on its own apron bay.
    pub bays: u8,
    pub crew_per_trip: u8,
    pub shift_count: u8,
    // The keys below are outside the registry fingerprint: stations adapt to a
    // changed value without a migration, and v0.14 registries keep their identity.
    /// Crews of `crew_per_trip` on duty in every shift. Extra crews keep the
    /// station manned while another crew is out.
    #[serde(skip)]
    pub crews_per_shift: u8,
    pub max_response_m: u16,
    /// Idle crews on shift drive a short loop through the coverage area.
    #[serde(skip)]
    pub patrol: bool,
}

/// Seats that cover the staggered turnover between two shifts.
const FIRE_RELIEF_SEATS: usize = 2;

impl FireServiceSpec {
    /// Roster seats: every crew of every shift, then the relief seats.
    pub fn roster_seats(&self) -> usize {
        self.shift_seats() + FIRE_RELIEF_SEATS
    }

    pub fn shift_seats(&self) -> usize {
        usize::from(self.shift_count)
            * usize::from(self.crews_per_shift)
            * usize::from(self.crew_per_trip)
    }

    fn from_lua(table: Option<Table>, workers: u32) -> mlua::Result<Self> {
        let mut spec = Self {
            ignition_hourly_denominator: 20_000,
            bays: 1,
            crew_per_trip: 2,
            shift_count: 3,
            crews_per_shift: 1,
            max_response_m: 1500,
            patrol: false,
        };
        if let Some(table) = table {
            spec.ignition_hourly_denominator = table
                .get::<_, Option<u32>>("ignition_hourly_denominator")?
                .unwrap_or(spec.ignition_hourly_denominator);
            spec.bays = table.get::<_, Option<u8>>("bays")?.unwrap_or(spec.bays);
            spec.crew_per_trip = table
                .get::<_, Option<u8>>("crew_per_trip")?
                .unwrap_or(spec.crew_per_trip);
            spec.shift_count = table
                .get::<_, Option<u8>>("shift_count")?
                .unwrap_or(spec.shift_count);
            spec.crews_per_shift = table
                .get::<_, Option<u8>>("crews_per_shift")?
                .unwrap_or(spec.crews_per_shift);
            spec.max_response_m = table
                .get::<_, Option<u16>>("max_response_m")?
                .unwrap_or(spec.max_response_m);
            spec.patrol = table
                .get::<_, Option<bool>>("patrol")?
                .unwrap_or(spec.patrol);
        }
        if !(1..=MAX_FIRE_BAYS).contains(&spec.bays)
            || !(1..=MAX_FIRE_CREWS_PER_SHIFT).contains(&spec.crews_per_shift)
            || spec.crew_per_trip != 2
            || spec.shift_count != 3
            || !(1..=1500).contains(&spec.max_response_m)
            || !(3..=1_000_000).contains(&spec.ignition_hourly_denominator)
        {
            return Err(mlua::Error::external(
                "invalid fire station fleet or ignition settings",
            ));
        }
        if spec.shift_seats() as u64 > u64::from(workers) {
            return Err(mlua::Error::external(
                "n_workers must cover shift_count × crews_per_shift × crew_per_trip",
            ));
        }
        Ok(spec)
    }
}

pub const MAX_FIRE_BAYS: u8 = 4;
pub const MAX_FIRE_CREWS_PER_SHIFT: u8 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct WasteServiceSpec {
    pub vehicles: u32,
    pub payload_units: u32,
    pub stops_max: u32,
    pub storage_units: u32,
    pub process_per_hour: u32,
    pub max_stop_dwell_s: u32,
    pub crew_per_trip: u32,
    pub shift_count: u32,
}

impl WasteServiceSpec {
    fn from_lua(table: &Table, workers: u32) -> mlua::Result<Self> {
        let spec = Self {
            vehicles: service_integer(table, "vehicles", None)?,
            payload_units: service_integer(table, "payload_units", None)?,
            stops_max: service_integer(table, "stops_max", None)?,
            storage_units: service_integer(table, "storage_units", None)?,
            process_per_hour: service_integer(table, "process_per_hour", None)?,
            max_stop_dwell_s: service_integer(table, "max_stop_dwell_s", None)?,
            crew_per_trip: service_integer(table, "crew_per_trip", Some(2))?,
            shift_count: service_integer(table, "shift_count", Some(3))?,
        };
        validate_staffing(spec.vehicles, spec.crew_per_trip, spec.shift_count, workers)?;
        if spec.payload_units.checked_mul(spec.vehicles).is_none_or(|load| load > spec.storage_units) {
            return Err(mlua::Error::external("waste storage_units must hold a full load for every vehicle"));
        }
        if spec.vehicles > 256 || spec.crew_per_trip > 255 || spec.shift_count > 24 {
            return Err(mlua::Error::external("waste bays, crew or shifts exceed the service record range"));
        }
        if spec.max_stop_dwell_s > 90 {
            return Err(mlua::Error::external("waste max_stop_dwell_s must be at most 90"));
        }
        Ok(spec)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct CareServiceSpec {
    pub beds: u32,
    pub treat_minutes: u32,
    pub ambulance_bays: u32,
    pub crew_per_trip: u32,
    pub shift_count: u32,
}

impl CareServiceSpec {
    fn from_lua(table: &Table, workers: u32) -> mlua::Result<Self> {
        let spec = Self {
            beds: service_integer(table, "beds", None)?,
            treat_minutes: service_integer(table, "treat_minutes", None)?,
            ambulance_bays: service_integer(table, "ambulance_bays", None)?,
            crew_per_trip: service_integer(table, "crew_per_trip", Some(2))?,
            shift_count: service_integer(table, "shift_count", Some(3))?,
        };
        if spec.beds > u32::from(u16::MAX) + 1 {
            return Err(mlua::Error::external(
                "clinic beds exceed the addressable slot range",
            ));
        }
        if spec.ambulance_bays > 256 || spec.crew_per_trip > 255 {
            return Err(mlua::Error::external(
                "clinic ambulance bays or crew exceed the service record range",
            ));
        }
        validate_staffing(spec.ambulance_bays, spec.crew_per_trip, spec.shift_count, workers)?;
        Ok(spec)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct PatrolServiceSpec {
    pub cars: u32,
    pub crew_per_trip: u32,
    pub shift_count: u32,
}

impl PatrolServiceSpec {
    fn from_lua(table: &Table, workers: u32) -> mlua::Result<Self> {
        let spec = Self {
            cars: service_integer(table, "cars", None)?,
            crew_per_trip: service_integer(table, "crew_per_trip", Some(2))?,
            shift_count: service_integer(table, "shift_count", Some(3))?,
        };
        validate_staffing(spec.cars, spec.crew_per_trip, spec.shift_count, workers)?;
        Ok(spec)
    }
}

fn service_integer(table: &Table, field: &'static str, default: Option<u32>) -> mlua::Result<u32> {
    let value = get_lua_opt::<f64>(table, field)?.or(default.map(f64::from));
    match value {
        Some(n) if (1.0..=f64::from(u32::MAX)).contains(&n) && n.fract() == 0.0 => Ok(n as u32),
        _ => Err(mlua::Error::external(format!("field {field}: expected a positive u32 integer"))),
    }
}

fn validate_staffing(vehicles: u32, crew: u32, shifts: u32, workers: u32) -> mlua::Result<()> {
    let staffed_seats = vehicles.checked_mul(crew).and_then(|seats| seats.checked_mul(shifts));
    if staffed_seats.is_none_or(|seats| seats > workers) {
        return Err(mlua::Error::external("n_workers must cover vehicles × crew_per_trip × shift_count"));
    }
    Ok(())
}

fn fleet_spec<T>(
    table: &Table,
    field: &'static str,
    actual_kind: ServiceKind,
    expected_kind: ServiceKind,
    workers: u32,
    parse: impl FnOnce(&Table, u32) -> mlua::Result<T>,
) -> mlua::Result<Option<T>> {
    let Some(block) = get_lua_opt::<Table>(table, field)? else {
        return Ok(None);
    };
    if actual_kind != expected_kind {
        return Err(mlua::Error::external(format!("field {field}: requires a {expected_kind:?} service")));
    }
    parse(&block, workers).map(Some)
}

#[derive(Clone, Debug, serde::Serialize)]
pub struct ServicePrototype {
    pub base: GoodsCompanyPrototype,
    pub id: ServiceID,
    pub service_kind: ServiceKind,
    pub radius_m: f32,
    pub capacity: u32,
    pub upkeep_per_day: Money,
    pub max_water_distance_m: Option<f32>,
    // The registry hashes this separately to preserve the pre-P9 stock projection.
    #[serde(skip)]
    pub fire: Option<FireServiceSpec>,
    #[serde(skip)]
    pub waste: Option<WasteServiceSpec>,
    #[serde(skip)]
    pub care: Option<CareServiceSpec>,
    #[serde(skip)]
    pub patrol: Option<PatrolServiceSpec>,
}

impl GoodsCompanyID {
    pub fn is_service(self) -> bool {
        try_prototype(ServiceID::from(self)).is_some()
    }
}

impl Prototype for ServicePrototype {
    type Parent = GoodsCompanyPrototype;
    type ID = ServiceID;
    const NAME: &'static str = "service";

    fn from_lua(table: &Table) -> mlua::Result<Self> {
        let base = GoodsCompanyPrototype::from_lua(table)?;
        let capacity = get_lua::<f64>(table, "capacity")?;
        if capacity.fract() != 0.0 {
            return Err(mlua::Error::external("field capacity: must be an integer"));
        }
        let service_kind = get_lua(table, "service_kind")?;
        let max_water_distance_m = get_lua_opt::<f64>(table, "max_water_distance_m")?
            .map(|distance| {
                if !matches!(service_kind, ServiceKind::WaterPump | ServiceKind::SewageOutlet) {
                    return Err(mlua::Error::external(
                        "field max_water_distance_m: only water pumps and sewage outlets can set this field",
                    ));
                }
                let reach = distance as f32;
                if reach <= 0.0 || !distance.is_finite()
                    || distance > f64::from(MAX_WATER_SERVICE_DISTANCE_M)
                {
                    return Err(mlua::Error::external(
                        "field max_water_distance_m: must be finite and in (0, 128]",
                    ));
                }
                Ok(reach)
            })
            .transpose()?;
        let fire_options = get_lua_opt::<Table>(table, "fleet")?;
        let fire = match service_kind {
            ServiceKind::Fire => Some(FireServiceSpec::from_lua(fire_options, base.n_workers)?),
            _ if fire_options.is_some() => {
                return Err(mlua::Error::external(
                    "field fleet: only fire stations can set this field",
                ));
            }
            _ => None,
        };
        let radius_m: f32 = get_lua(table, "radius_m")?;
        if service_kind == ServiceKind::Garbage && (!radius_m.is_finite() || radius_m <= 0.0) {
            return Err(mlua::Error::external("garbage radius_m must be positive and finite"));
        }
        Ok(Self {
            id: Self::ID::new(&base.name),
            waste: fleet_spec(table, "waste", service_kind, ServiceKind::Garbage, base.n_workers, WasteServiceSpec::from_lua)?,
            care: fleet_spec(table, "care", service_kind, ServiceKind::Health, base.n_workers, CareServiceSpec::from_lua)?,
            patrol: fleet_spec(table, "patrol", service_kind, ServiceKind::Police, base.n_workers, PatrolServiceSpec::from_lua)?,
            base,
            service_kind,
            radius_m,
            capacity: capacity as u32,
            upkeep_per_day: get_lua(table, "upkeep_per_day")?,
            max_water_distance_m,
            fire,
        })
    }

    fn id(&self) -> Self::ID {
        self.id
    }

    fn parent(&self) -> &Self::Parent {
        &self.base
    }
}

impl Deref for ServicePrototype {
    type Target = GoodsCompanyPrototype;

    fn deref(&self) -> &Self::Target {
        &self.base
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn p9b_2b_fix_clinic_ambulances_fit_wire_seats_and_bays() {
        let lua = Lua::new();
        let care = lua.create_table().unwrap();
        care.set("beds", 2).unwrap();
        care.set("treat_minutes", 30).unwrap();
        care.set("crew_per_trip", 255).unwrap();
        care.set("ambulance_bays", 256).unwrap();
        assert!(CareServiceSpec::from_lua(&care, 200_000).is_ok());
        care.set("crew_per_trip", 256).unwrap();
        let crew_rejected = CareServiceSpec::from_lua(&care, 200_000).is_err();
        care.set("crew_per_trip", 2).unwrap();
        care.set("ambulance_bays", 257).unwrap();
        assert_eq!(
            (
                crew_rejected,
                CareServiceSpec::from_lua(&care, 200_000).is_err()
            ),
            (true, true)
        );
    }

    #[test]
    fn p9b_2a_clinic_beds_fit_wire_slots() {
        let lua = Lua::new();
        let care = lua.create_table().unwrap();
        let max_beds = u32::from(u16::MAX) + 1;
        care.set("beds", max_beds).unwrap();
        care.set("treat_minutes", 30).unwrap();
        care.set("ambulance_bays", 1).unwrap();
        assert_eq!(CareServiceSpec::from_lua(&care, 8).unwrap().beds, max_beds);
        care.set("beds", max_beds + 1).unwrap();
        assert!(CareServiceSpec::from_lua(&care, 8).is_err());
    }

    #[test]
    fn p9b_1a_rejects_understaffed_or_undersized_waste_fleets() {
        let lua = Lua::new();
        let table: Table = lua.load(r#"return {
            name = "test-depot", label = "Test Depot", kind = "store", n_workers = 6,
            service_kind = "garbage", radius_m = 1000, capacity = 1,
            upkeep_per_day = 1, bgen = "house", size = 20,
            asset = "assets/sprites/garbage_depot.png", price = 1,
            waste = {vehicles = 2, payload_units = 50, stops_max = 8,
                storage_units = 100, process_per_hour = 50, max_stop_dwell_s = 90},
        }"#).eval().unwrap();
        let waste: Table = table.get("waste").unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
        table.set("n_workers", 12).unwrap();
        assert!(ServicePrototype::from_lua(&table).is_ok());
        waste.set("storage_units", 99).unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
        waste.set("storage_units", 100).unwrap();
        waste.set("max_stop_dwell_s", 91).unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
    }

    #[test]
    fn w3_water_reach_rejects_invalid_lua_overrides() {
        let lua = Lua::new();
        let table: Table = lua
            .load(
                r#"return {
                    name = "test-pump", label = "Test Pump", kind = "store",
                    service_kind = "water_pump", radius_m = 1000, capacity = 1,
                    upkeep_per_day = 1, bgen = "house", size = 20,
                    asset = "assets/sprites/water_pump.png", price = 1,
                }"#,
            )
            .eval()
            .unwrap();

        assert_eq!(
            ServicePrototype::from_lua(&table)
                .unwrap()
                .max_water_distance_m,
            None
        );
        for distance in [0.0, -1.0, 128.000001, f64::INFINITY, f64::NAN] {
            table.set("max_water_distance_m", distance).unwrap();
            let error = ServicePrototype::from_lua(&table).unwrap_err();
            assert!(
                error.to_string().contains("max_water_distance_m"),
                "{error}"
            );
        }
        table.set("max_water_distance_m", 128.0).unwrap();
        assert_eq!(
            ServicePrototype::from_lua(&table)
                .unwrap()
                .max_water_distance_m,
            Some(128.0)
        );
        table.set("service_kind", "park").unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
    }

    fn fire_station_table(lua: &Lua, workers: u32) -> Table<'_> {
        let table: Table = lua
            .load(
                r#"return {
                    name = "test-fire", label = "Test Fire", kind = "store",
                    service_kind = "fire", radius_m = 1000, capacity = 1,
                    upkeep_per_day = 1, bgen = "house", size = 20,
                    asset = "assets/sprites/fire_station.png", price = 1,
                    fleet = {},
                }"#,
            )
            .eval()
            .unwrap();
        table.set("n_workers", workers).unwrap();
        table
    }

    #[test]
    fn p9b_staff_fire_staffing_keys_default_to_one_crew_and_one_vehicle() {
        let lua = Lua::new();
        let table = fire_station_table(&lua, 8);
        let spec = ServicePrototype::from_lua(&table).unwrap().fire.unwrap();
        assert_eq!((spec.crews_per_shift, spec.bays, spec.crew_per_trip), (1, 1, 2));
        assert!(!spec.patrol);
        assert_eq!(spec.roster_seats(), 8);
    }

    #[test]
    fn p9b_staff_fire_staffing_keys_scale_the_roster_and_must_fit_the_workforce() {
        let lua = Lua::new();
        let table = fire_station_table(&lua, 12);
        let fleet: Table = table.get("fleet").unwrap();
        fleet.set("crews_per_shift", 2).unwrap();
        fleet.set("bays", 2).unwrap();
        fleet.set("patrol", true).unwrap();
        let spec = ServicePrototype::from_lua(&table).unwrap().fire.unwrap();
        assert_eq!((spec.crews_per_shift, spec.bays, spec.patrol), (2, 2, true));
        assert_eq!(spec.roster_seats(), 14);
        // Three shifts of two crews of two need twelve workers.
        table.set("n_workers", 11).unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
        table.set("n_workers", 12).unwrap();
        fleet.set("crews_per_shift", 0).unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
        fleet.set("crews_per_shift", 2).unwrap();
        fleet.set("bays", 0).unwrap();
        assert!(ServicePrototype::from_lua(&table).is_err());
    }
}
