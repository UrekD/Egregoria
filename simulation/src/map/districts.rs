use std::collections::{BTreeMap, BTreeSet};

use common::saveload::{WireDecode, WireError, WireReader};
use geom::{Shape, Vec2, AABB, OBB};
use prototypes::Money;
use serde::{Deserialize, Serialize};

use crate::economy::MAX_TAX_RATE_PERMILLE;
use crate::map::{Building, Map, ZoneGrid, ZoneKind, LAND_TILE_SIZE};
use crate::world_command::Rejection;
use crate::Simulation;

use super::land_site::rect_corners;

pub const DISTRICT_CELL_M: f32 = 32.0;
pub const MAX_DISTRICT_NAME_BYTES: usize = 64;
const MAX_DISTRICT_NAME_CHARS: usize = 32;
pub const PALETTE_LEN: u8 = 16;
pub const MAX_TAX_DELTA: i16 = MAX_TAX_RATE_PERMILLE as i16;
pub const REMOVE_CELLS_PER_TICK: usize = 512;
pub const MAX_DISTRICT_PAINT_CELLS: usize = 2500;
const PAINT_PRICE: Money = Money::new_bucks(1);
const CREATE_FLAT: Money = Money::new_bucks(100);
const EDIT_FLAT: Money = Money::new_bucks(10);
const POLICY_FLAT: Money = Money::new_bucks(25);
const REMOVE_FLAT: Money = Money::new_bucks(50);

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

impl Policy {
    pub(crate) fn rate_at_index(self, base: u16, index: usize) -> u16 {
        Self::adjust_rate(base, self.tax_delta_permille[index])
    }

    fn adjust_rate(base: u16, delta: i16) -> u16 {
        (i32::from(base) + i32::from(delta)).clamp(0, i32::from(MAX_TAX_RATE_PERMILLE)) as u16
    }
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct Districts {
    pub(crate) next_id: u32,
    pub defs: BTreeMap<DistrictID, District>,
    pub cells: BTreeMap<DCell, DistrictID>,
    #[serde(skip)]
    pub cells_by_district: BTreeMap<DistrictID, BTreeSet<DCell>>,
    #[serde(skip)]
    pub(crate) removing: BTreeSet<DistrictID>,
    #[serde(skip)]
    pub revision: u64,
    #[serde(skip)]
    pub removed_last_tick: usize,
}

impl PartialEq for Districts {
    fn eq(&self, other: &Self) -> bool {
        self.next_id == other.next_id && self.defs == other.defs && self.cells == other.cells
    }
}

impl Eq for Districts {}

pub struct PreparedPaint {
    pub cells: Vec<DCell>,
    pub replaced: u32,
    pub freed: u32,
    pub cost: Money,
    pub work: u64,
}

#[derive(Default)]
pub struct DistrictMeter {
    pub spent: u64,
}

const MAX_PAINT_AXIS_CELLS: usize = (ZoneGrid::MAX_PAINT_SIDE / DISTRICT_CELL_M) as usize + 2;
const OWN_AXIS_UNITS: usize = (DISTRICT_CELL_M as usize).div_ceil(LAND_TILE_SIZE as usize) + 2;
pub(crate) const PAINT_WIRE_DESCRIPTORS: usize = MAX_PAINT_AXIS_CELLS * MAX_PAINT_AXIS_CELLS
    + MAX_DISTRICT_PAINT_CELLS * OWN_AXIS_UNITS * OWN_AXIS_UNITS;
pub const DISTRICT_FRAME_LIMIT: u64 = 4 * PAINT_WIRE_DESCRIPTORS as u64;

impl DistrictMeter {
    fn charge(&mut self, work: u64) -> Result<(), Rejection> {
        self.spent = self
            .spent
            .checked_add(work)
            .filter(|&spent| spent <= DISTRICT_FRAME_LIMIT)
            .ok_or(Rejection::DistrictWorkLimit)?;
        Ok(())
    }
}

/// Consumed in the same command that prepares it, after checking affordability.
pub(crate) enum PreparedDistrictEdit {
    Create(DistrictID, District),
    Paint(Option<DistrictID>, PreparedPaint),
    SetPolicy(DistrictID, Policy),
    Edit(DistrictID, String, u8),
    Remove(DistrictID),
}

impl PreparedDistrictEdit {
    pub(crate) fn cost(&self) -> Money {
        match self {
            Self::Create(..) => CREATE_FLAT,
            Self::Paint(_, paint) => paint.cost,
            Self::SetPolicy(..) => POLICY_FLAT,
            Self::Edit(..) => EDIT_FLAT,
            Self::Remove(_) => REMOVE_FLAT,
        }
    }

    pub(crate) fn commit(self, districts: &mut Districts) {
        match self {
            Self::Create(id, district) => {
                districts.next_id = id.0 + 1;
                districts.defs.insert(id, district);
            }
            Self::Paint(target, paint) => {
                for cell in paint.cells {
                    if districts.cells.get(&cell).copied() == target {
                        continue;
                    }
                    districts.clear_cell(cell);
                    if let Some(id) = target {
                        districts.cells.insert(cell, id);
                        districts.cells_by_district.entry(id).or_default().insert(cell);
                    }
                }
            }
            Self::SetPolicy(id, policy) => districts.defs.get_mut(&id).unwrap().policy = policy,
            Self::Edit(id, name, color) => {
                let district = districts.defs.get_mut(&id).unwrap();
                district.name = name;
                district.color = color;
            }
            Self::Remove(id) => {
                districts.defs.get_mut(&id).unwrap().state = DistrictState::Removing;
                districts.removing.insert(id);
            }
        }
        districts.bump_revision();
    }
}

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
    let size = area.bbox().size();
    if size.x > ZoneGrid::MAX_PAINT_SIDE || size.y > ZoneGrid::MAX_PAINT_SIDE || area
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
        let id = *self.cells.get(&district_cell(p))?;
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
        Policy::adjust_rate(base, delta)
    }

    pub(crate) fn quote_create(&self, name: &str, color: u8) -> Result<PreparedDistrictEdit, Rejection> {
        validate_district_name(name)?;
        validate_district_color(color)?;
        self.next_id.checked_add(1).ok_or(Rejection::DistrictIdExhausted)?;
        Ok(PreparedDistrictEdit::Create(DistrictID(self.next_id), District {
            name: name.into(),
            color,
            policy: Policy::default(),
            state: DistrictState::Active,
        }))
    }

    pub(crate) fn quote_edit(&self, id: DistrictID, name: &str, color: u8) -> Result<PreparedDistrictEdit, Rejection> {
        validate_district_name(name)?;
        validate_district_color(color)?;
        self.active(id)?;
        Ok(PreparedDistrictEdit::Edit(id, name.into(), color))
    }

    pub(crate) fn quote_policy(&self, id: DistrictID, policy: Policy) -> Result<PreparedDistrictEdit, Rejection> {
        validate_district_policy(policy)?;
        self.active(id)?;
        Ok(PreparedDistrictEdit::SetPolicy(id, policy))
    }

    pub(crate) fn quote_remove(&self, id: DistrictID) -> Result<PreparedDistrictEdit, Rejection> {
        self.active(id)?;
        Ok(PreparedDistrictEdit::Remove(id))
    }

    fn active(&self, id: DistrictID) -> Result<&District, Rejection> {
        let district = self.defs.get(&id).ok_or(Rejection::UnknownDistrict)?;
        if district.state == DistrictState::Removing {
            return Err(Rejection::DistrictRemoving);
        }
        Ok(district)
    }

    pub fn prepare_paint(
        &self,
        map: &Map,
        area: &OBB,
        target: Option<DistrictID>,
        meter: &mut DistrictMeter,
    ) -> Result<PreparedPaint, Rejection> {
        validate_district_paint_area(area)?;
        let before = meter.spent;
        let bbox = area.bbox();
        let size = bbox.size();
        let x_units = (size.x / DISTRICT_CELL_M) as u64 + 2;
        let y_units = (size.y / DISTRICT_CELL_M) as u64 + 2;
        meter.charge(x_units * y_units)?;
        if let Some(id) = target {
            self.active(id)?;
        }

        let (min_x, min_y) = district_cell(bbox.ll);
        let (max_x, max_y) = district_cell(bbox.ur);
        let cells: Vec<_> = (min_x..=max_x)
            .flat_map(|x| (min_y..=max_y).map(move |y| (x, y)))
            .filter(|&(x, y)| {
                let center = (Vec2::new(x as f32, y as f32) + Vec2::splat(0.5)) * DISTRICT_CELL_M;
                area.contains(center)
            })
            .take(MAX_DISTRICT_PAINT_CELLS + 1)
            .collect();
        if cells.len() > MAX_DISTRICT_PAINT_CELLS {
            return Err(Rejection::DistrictWorkLimit);
        }
        meter.charge((cells.len() * OWN_AXIS_UNITS * OWN_AXIS_UNITS) as u64)?;
        let bounds = map.environment().bounds();
        for &cell in &cells {
            authorize_district_cell(map, bounds, cell)?;
        }

        let mut selected_new = 0;
        let mut replaced = 0;
        let mut freed = 0;
        for cell in &cells {
            let current = self.cells.get(cell).copied();
            if current == target {
                continue;
            }
            match current {
                Some(id) if self.defs[&id].state == DistrictState::Removing => freed += 1,
                Some(_) => replaced += 1,
                None => selected_new += 1,
            }
        }
        Ok(PreparedPaint {
            cells,
            replaced,
            freed,
            cost: Money::new_inner(PAINT_PRICE.inner() * i64::from(selected_new + replaced)),
            work: meter.spent - before,
        })
    }

    fn bump_revision(&mut self) {
        self.revision = self.revision.wrapping_add(1);
    }

    fn clear_cell(&mut self, cell: DCell) {
        if let Some(id) = self.cells.remove(&cell) {
            let indexed = self.cells_by_district.get_mut(&id).unwrap();
            indexed.remove(&cell);
            if indexed.is_empty() {
                self.cells_by_district.remove(&id);
            }
        }
    }

    fn rebuild_indexes(&mut self) {
        self.cells_by_district.clear();
        for (&cell, &id) in &self.cells {
            self.cells_by_district.entry(id).or_default().insert(cell);
        }
        self.removing = self.defs.iter().filter_map(|(&id, district)| {
            (district.state == DistrictState::Removing).then_some(id)
        }).collect();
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
        for (&cell, id) in &self.cells {
            if !self.defs.contains_key(id) {
                return Err(format!("cell {cell:?} names a missing district"));
            }
            authorize_district_cell(map, bounds, cell).map_err(|reason| match reason {
                Rejection::DistrictOutOfMap(_) => format!("district cell {cell:?} is off the map"),
                _ => format!("district cell {cell:?} has no land authority: {reason:?}"),
            })?;
        }
        Ok(())
    }
}

fn district_cell(p: Vec2) -> DCell {
    (
        (p.x / DISTRICT_CELL_M).floor() as i32,
        (p.y / DISTRICT_CELL_M).floor() as i32,
    )
}

fn authorize_district_cell(map: &Map, bounds: AABB, cell: DCell) -> Result<(), Rejection> {
    let low = Vec2::new(cell.0 as f32, cell.1 as f32) * DISTRICT_CELL_M;
    let high = low + Vec2::splat(DISTRICT_CELL_M);
    if !bounds.contains(low) || !bounds.contains(high) {
        return Err(Rejection::DistrictOutOfMap(cell));
    }
    map.authorize_land_ownership(&rect_corners(AABB { ll: low, ur: high }))
        .map_err(|_| Rejection::DistrictCellUnowned(cell))
}

pub fn districts_removal_update(sim: &mut Simulation) {
    if {
        let districts = sim.read::<Districts>();
        districts.removing.is_empty() && districts.removed_last_tick == 0
    } {
        return;
    }
    let mut districts = sim.write::<Districts>();
    let mut removed = 0;
    // An empty definition also consumes one unit, bounding frames with only empty districts.
    for _ in 0..REMOVE_CELLS_PER_TICK {
        let Some(&id) = districts.removing.first() else {
            break;
        };
        if let Some(cells) = districts.cells_by_district.get_mut(&id) {
            let cell = cells.pop_first().expect("nonempty district cell index");
            districts.cells.remove(&cell);
            removed += 1;
        }
        if districts.cells_by_district.get(&id).is_none_or(BTreeSet::is_empty) {
            districts.cells_by_district.remove(&id);
            districts.removing.remove(&id);
            districts.defs.remove(&id);
        }
        districts.bump_revision();
    }
    districts.removed_last_tick = removed;
}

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
        let mut districts = Self {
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
        };
        districts.rebuild_indexes();
        Ok(districts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{LandMode, OwnedTileRect};
    use crate::tests::TestCtx;
    use crate::{MapPreset, NewGameOptions};
    use geom::vec2;

    fn district() -> District {
        District {
            name: "Riverside".into(),
            color: 2,
            policy: Policy::default(),
            state: DistrictState::Active,
        }
    }

    fn tiled_sim() -> Simulation {
        crate::tests::init_test_simulation();
        Simulation::new_game(&NewGameOptions {
            preset: MapPreset::Flat,
            terrain_chunks: NewGameOptions::MIN_TERRAIN_CHUNKS,
            land_mode: LandMode::Tiled,
            ..NewGameOptions::default()
        })
        .unwrap()
    }

    fn paint_at(cell: DCell) -> OBB {
        let center = (Vec2::new(cell.0 as f32, cell.1 as f32) + Vec2::splat(0.5)) * DISTRICT_CELL_M;
        OBB::new(center, Vec2::X, DISTRICT_CELL_M, DISTRICT_CELL_M)
    }

    #[test]
    fn untiled_map_authorizes_all() {
        let sim = TestCtx::new().g;
        let id = DistrictID(0);
        let mut districts = Districts::default();
        districts.defs.insert(id, district());
        districts.next_id = 1;
        let area = OBB::new(vec2(48.0, 48.0), Vec2::X, 32.0, 32.0);
        let mut meter = DistrictMeter::default();
        let paint = districts
            .prepare_paint(&sim.map(), &area, Some(id), &mut meter)
            .expect("one owned cell should be paintable");
        assert_eq!(paint.cells, vec![(1, 1)]);
        assert!(paint.cost > Money::ZERO);
        assert!(meter.spent > 0);
    }

    #[test]
    fn rotated_and_nonfinite_geometry_rejected_before_charging() {
        let sim = TestCtx::new().g;
        let districts = Districts::default();
        let mut meter = DistrictMeter::default();
        let mut nonfinite = paint_at((1, 1));
        nonfinite.corners[0].x = f32::NAN;
        let rotated = OBB::new(Vec2::splat(48.0), Vec2::XY.normalize(), 32.0, 32.0);

        for area in [rotated, nonfinite] {
            assert_eq!(
                districts.prepare_paint(&sim.map(), &area, None, &mut meter).err(),
                Some(Rejection::InvalidZone)
            );
            assert_eq!(meter.spent, 0);
        }
    }

    #[test]
    fn empty_and_rejected_paint_are_charged_to_the_frame_meter() {
        let sim = TestCtx::new().g;
        let districts = Districts::default();
        let mut meter = DistrictMeter::default();
        let area = OBB::new(vec2(32.0, 32.0), Vec2::X, 2.0, 2.0);
        let paint = districts
            .prepare_paint(&sim.map(), &area, None, &mut meter)
            .expect("empty unpaint should succeed");
        assert!(paint.cells.is_empty());
        assert_eq!(paint.cost, Money::ZERO);
        assert_eq!(meter.spent, 4);

        let area = OBB::new(vec2(-16.0, 16.0), Vec2::X, 10.0, 10.0);
        assert_eq!(
            districts.prepare_paint(&sim.map(), &area, None, &mut meter).err(),
            Some(Rejection::DistrictOutOfMap((-1, 0)))
        );
        assert!(meter.spent > 4);
    }

    #[test]
    fn remove_is_amortized_by_cells_per_tick() {
        let mut sim = TestCtx::new().g;
        let id = DistrictID(0);
        let count = MAX_DISTRICT_PAINT_CELLS + 1;
        let cells = (0..count as i32).map(|x| (x, 0));
        {
            let mut districts = sim.write::<Districts>();
            districts.defs.insert(id, district());
            districts.next_id = 1;
            districts.cells.extend(cells.map(|cell| (cell, id)));
            districts.rebuild_indexes();
            assert_eq!(districts.at(vec2(16.0, 16.0)), Some(id));
            districts.quote_remove(id).unwrap().commit(&mut districts);
        }

        assert_eq!(sim.read::<Districts>().at(vec2(16.0, 16.0)), None);
        let mut remaining = count;
        while remaining != 0 {
            districts_removal_update(&mut sim);
            let removed = remaining.min(REMOVE_CELLS_PER_TICK);
            remaining -= removed;
            let districts = sim.read::<Districts>();
            assert_eq!(districts.cells.len(), remaining);
            assert_eq!(districts.removed_last_tick, removed);
            assert_eq!(districts.defs.contains_key(&id), remaining != 0);
        }
    }

    #[test]
    fn paint_unowned_cell_rejected_and_map_edge_checked_first() {
        let sim = tiled_sim();
        let map = sim.map();
        let districts = Districts::default();
        for (cell, reason) in [
            ((1, 1), Rejection::DistrictCellUnowned((1, 1))),
            ((-1, 0), Rejection::DistrictOutOfMap((-1, 0))),
        ] {
            assert_eq!(
                districts.prepare_paint(&map, &paint_at(cell), None, &mut DistrictMeter::default()).err(),
                Some(reason)
            );
        }
    }

    #[test]
    fn tile_crossing_partial_coverage_rejected() {
        let sim = tiled_sim();
        let map = sim.map();
        let rect = OwnedTileRect::centered(map.land_ownership().extent().unwrap());
        let seam = vec2(f32::from(rect.origin.x), f32::from(rect.origin.y)) * LAND_TILE_SIZE;
        let area = OBB::new(seam + vec2(0.0, 48.0), Vec2::X, 64.0, 32.0);
        let denied = district_cell(seam + vec2(-16.0, 48.0));
        assert_eq!(
            Districts::default().prepare_paint(&map, &area, None, &mut DistrictMeter::default()).err(),
            Some(Rejection::DistrictCellUnowned(denied))
        );
    }

    #[test]
    fn district_over_protected_gateway_allowed_when_owned() {
        use crate::map::ProjectKind;
        use super::super::land_site::PreparedEffects;

        let sim = tiled_sim();
        let map = sim.map();
        let site = map.buildings().values().find(|building| {
            map.land_ownership().is_protected(ProjectKind::Building(building.id))
                && map.land_ownership().tile_at(building.obb.center())
                    .is_some_and(|tile| map.land_ownership().owns(tile))
        }).unwrap();
        let cell = district_cell(site.obb.center());
        let area = paint_at(cell);
        assert!(map.authorize_land_effects(PreparedEffects::Footprint(&area.corners)).is_err());
        assert_eq!(
            Districts::default().prepare_paint(&map, &area, None, &mut DistrictMeter::default()).unwrap().cells,
            vec![cell]
        );
    }

    #[test]
    fn meter_charged_before_rasterization_and_ownership() {
        let sim = tiled_sim();
        let map = sim.map();
        let districts = Districts::default();
        let area = paint_at((1, 1));
        let candidates = 9;
        let mut meter = DistrictMeter { spent: DISTRICT_FRAME_LIMIT - candidates + 1 };
        let before = meter.spent;
        assert_eq!(districts.prepare_paint(&map, &area, None, &mut meter).err(), Some(Rejection::DistrictWorkLimit));
        assert_eq!(meter.spent, before);
        meter.spent -= 1;
        assert_eq!(districts.prepare_paint(&map, &area, None, &mut meter).err(), Some(Rejection::DistrictWorkLimit));
        assert_eq!(meter.spent, DISTRICT_FRAME_LIMIT);
    }

    #[test]
    fn checked_id_exhaustion_and_monotone_ids() {
        let mut districts = Districts { next_id: u32::MAX - 1, ..Districts::default() };
        let id = DistrictID(u32::MAX - 1);
        districts.quote_create("Last ID", 0).unwrap().commit(&mut districts);
        assert!(districts.defs.contains_key(&id));
        districts.quote_remove(id).unwrap().commit(&mut districts);
        let mut sim = TestCtx::new().g;
        sim.insert(districts);
        districts_removal_update(&mut sim);
        assert_eq!(sim.read::<Districts>().quote_create("No reuse", 1).err(), Some(Rejection::DistrictIdExhausted));
    }
}
