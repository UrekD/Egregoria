use std::collections::{BTreeMap, BTreeSet};

use common::saveload::{WireDecode, WireError, WireReader};
use geom::{Vec2, OBB};
use prototypes::Money;
use serde::{Deserialize, Serialize};

use crate::economy::MAX_TAX_RATE_PERMILLE;
use crate::map::{Building, Map, ZoneGrid, ZoneKind, LAND_TILE_SIZE};
use crate::world_command::Rejection;

pub const DISTRICT_CELL_M: f32 = 32.0;
pub const MAX_DISTRICT_NAME_BYTES: usize = 64;
const MAX_DISTRICT_NAME_CHARS: usize = 32;
pub const PALETTE_LEN: u8 = 16;
pub const MAX_TAX_DELTA: i16 = MAX_TAX_RATE_PERMILLE as i16;
pub const REMOVE_CELLS_PER_TICK: usize = 512;
pub const MAX_DISTRICT_PAINT_CELLS: usize = 2500;

pub type DCell = (i32, i32);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct DistrictID(pub u32);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DistrictState {
    Active = 0,
    Removing = 1,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct District {
    pub name: String,
    pub color: u8,
    pub policy: Policy,
    pub state: DistrictState,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParkingRule {
    #[default]
    Allow,
    Forbid,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Policy {
    pub street_parking: ParkingRule,
    pub tax_delta_permille: [i16; 4],
}

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Districts {
    pub(crate) next_id: u32,
    pub defs: BTreeMap<DistrictID, District>,
    pub cells: BTreeMap<DCell, DistrictID>,
    #[serde(skip)]
    pub cells_by_district: BTreeMap<DistrictID, BTreeSet<DCell>>,
    #[serde(skip)]
    pub revision: u64,
}

pub struct PreparedPaint {
    pub cells: Vec<DCell>,
    pub replaced: u32,
    pub freed: u32,
    pub cost: Money,
    pub work: u64,
}

pub type CommandSeq = u64;

#[derive(Default)]
pub struct DistrictMeter {
    pub spent: u64,
    pub prepared: Option<(CommandSeq, u64, Result<PreparedPaint, Rejection>)>,
}

const MAX_PAINT_AXIS_CELLS: usize = (ZoneGrid::MAX_PAINT_SIDE / DISTRICT_CELL_M) as usize + 2;
const OWN_AXIS_UNITS: usize = (DISTRICT_CELL_M as usize).div_ceil(LAND_TILE_SIZE as usize) + 2;
pub(crate) const PAINT_WIRE_DESCRIPTORS: usize = MAX_PAINT_AXIS_CELLS * MAX_PAINT_AXIS_CELLS
    + MAX_DISTRICT_PAINT_CELLS * OWN_AXIS_UNITS * OWN_AXIS_UNITS;

pub(crate) fn validate_district_name(name: &str) -> Result<(), Rejection> {
    if name.len() > MAX_DISTRICT_NAME_BYTES
        || name.chars().count() > MAX_DISTRICT_NAME_CHARS
        || name.chars().any(char::is_control)
    {
        return Err(Rejection::BadDistrictName);
    }
    Ok(())
}

pub(crate) fn validate_district_color(color: u8) -> Result<(), Rejection> {
    if color >= PALETTE_LEN {
        return Err(Rejection::BadDistrictColor);
    }
    Ok(())
}

pub(crate) fn validate_district_policy(policy: Policy) -> Result<(), Rejection> {
    if policy
        .tax_delta_permille
        .iter()
        .any(|&delta| !(-MAX_TAX_DELTA..=MAX_TAX_DELTA).contains(&delta))
    {
        return Err(Rejection::DistrictPolicyOutOfRange);
    }
    if policy.street_parking == ParkingRule::Forbid {
        return Err(Rejection::PolicyNotActive);
    }
    Ok(())
}

pub(crate) fn validate_district_paint_area(area: &OBB) -> Result<(), Rejection> {
    ZoneGrid::validate_paint_area(area)?;
    if area
        .axis()
        .iter()
        .any(|axis| axis.x != 0.0 && axis.y != 0.0)
    {
        return Err(Rejection::InvalidZone);
    }
    Ok(())
}

impl Districts {
    /// Cells of districts being removed read as undistricted.
    pub fn at(&self, p: Vec2) -> Option<DistrictID> {
        if !p.is_finite() {
            return None;
        }
        let cell = (
            (p.x / DISTRICT_CELL_M).floor() as i32,
            (p.y / DISTRICT_CELL_M).floor() as i32,
        );
        let id = *self.cells.get(&cell)?;
        (self.defs.get(&id)?.state == DistrictState::Active).then_some(id)
    }

    pub fn at_building(&self, b: &Building) -> Option<DistrictID> {
        self.at(b.obb.center())
    }

    pub fn policy_at(&self, p: Vec2) -> Policy {
        self.at(p)
            .map_or_else(Policy::default, |id| self.defs[&id].policy)
    }

    pub fn effective_rate(&self, base: u16, zone: ZoneKind, p: Vec2) -> u16 {
        let policy = self.policy_at(p);
        let delta = ZoneKind::TAXABLE
            .iter()
            .position(|&kind| kind == zone)
            .map_or(0, |index| policy.tax_delta_permille[index]);
        (i32::from(base) + i32::from(delta)).clamp(0, i32::from(MAX_TAX_RATE_PERMILLE)) as u16
    }

    pub fn prepare_paint(
        &self,
        _map: &Map,
        area: &OBB,
        _target: Option<DistrictID>,
        _meter: &mut DistrictMeter,
    ) -> Result<PreparedPaint, Rejection> {
        validate_district_paint_area(area)?;
        Err(Rejection::MutationFailed)
    }

    pub(crate) fn validate(&self, map: &Map) -> Result<(), String> {
        for (&id, district) in &self.defs {
            if id.0 >= self.next_id {
                return Err(format!("invalid district ID counter for {id:?}"));
            }
            validate_district_name(&district.name)
                .and_then(|_| validate_district_color(district.color))
                .and_then(|_| validate_district_policy(district.policy))
                .map_err(|reason| format!("invalid district {id:?}: {reason:?}"))?;
        }

        let bounds = map.environment().bounds();
        for (&(x, y), id) in &self.cells {
            if !self.defs.contains_key(id) {
                return Err(format!("cell {:?} names a missing district", (x, y)));
            }
            let low = Vec2::new(x as f32, y as f32) * DISTRICT_CELL_M;
            let high = low + Vec2::splat(DISTRICT_CELL_M);
            let corners = [
                low,
                Vec2::new(high.x, low.y),
                high,
                Vec2::new(low.x, high.y),
            ];
            if !bounds.contains(low) || !bounds.contains(high) {
                return Err(format!("district cell {:?} is off the map", (x, y)));
            }
            // Ownership authority used by P10-5's Map::authorize_land_ownership.
            // No construction restriction applies to policy paint.
            map.land_ownership()
                .check_polygon(&corners, None)
                .map_err(|reason| {
                    format!(
                        "district cell {:?} has no land authority: {reason:?}",
                        (x, y)
                    )
                })?;
        }
        Ok(())
    }
}

pub fn districts_removal_update(_sim: &mut crate::Simulation) {}

impl WireDecode for Policy {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            street_parking: [ParkingRule::Allow, ParkingRule::Forbid][r.enum_tag(2)? as usize],
            tax_delta_permille: [r.i16()?, r.i16()?, r.i16()?, r.i16()?],
        })
    }
}

pub(crate) const MIN_DISTRICT_ENTRY_BYTES: usize = 9;
pub(crate) const MIN_DISTRICT_CELL_ENTRY_BYTES: usize = 3;

impl WireDecode for Districts {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            next_id: r.u32()?,
            defs: r.map_entries(MIN_DISTRICT_ENTRY_BYTES, |r| {
                let id = DistrictID(r.u32()?);
                let name = r.string(MAX_DISTRICT_NAME_BYTES)?;
                validate_district_name(&name).map_err(|_| {
                    WireError::new(std::io::ErrorKind::InvalidData, "invalid district name")
                })?;
                Ok((
                    id,
                    District {
                        name,
                        color: r.u8()?,
                        policy: Policy::decode(r)?,
                        state: [DistrictState::Active, DistrictState::Removing]
                            [r.enum_tag(2)? as usize],
                    },
                ))
            })?,
            cells: r.map_entries(MIN_DISTRICT_CELL_ENTRY_BYTES, |r| {
                Ok(((r.i32()?, r.i32()?), DistrictID(r.u32()?)))
            })?,
            ..Self::default()
        })
    }
}
