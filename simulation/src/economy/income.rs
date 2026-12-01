use std::collections::BTreeMap;

use common::saveload::{WireDecode, WireError, WireReader};
use serde::{Deserialize, Serialize};

use crate::economy::MAX_TAX_RATE_PERMILLE;
use crate::map::{BuildingID, Map};
use crate::souls::demography::{slot_key, MIN_SLOT_KEY_BYTES};
use crate::souls::residence::Residences;
use crate::Simulation;

pub const MAX_BURDEN: u16 = 2000;

#[derive(Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct IncomeSnapshot {
    pub published_hour: Option<u64>,
    pub city_median_wage: u32,
    pub median_burden: Option<u16>,
    pub by_building: BTreeMap<BuildingID, HomeEconomics>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct HomeEconomics {
    pub income_idx: u32,
    pub rent_idx: u16,
    pub burden: Option<u16>,
    pub adults: u16,
}

#[derive(Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DemandP10 {
    pub household_formation: f32,
    pub affordability: f32,
    pub educated_unemployed: f32,
    pub uneducated_unemployed: f32,
    pub skilled_shortage: [u32; 3],
    pub effective_tax_permille: [Option<u16>; 4],
}

pub(crate) const MIN_HOME_ENTRY_BYTES: usize = MIN_SLOT_KEY_BYTES + 4;

impl WireDecode for IncomeSnapshot {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            published_hour: r.option(WireReader::u64)?,
            city_median_wage: r.u32()?,
            median_burden: r.option(WireReader::u16)?,
            by_building: r.map_entries(MIN_HOME_ENTRY_BYTES, |r| {
                let id = slot_key(r)?;
                Ok((
                    id,
                    HomeEconomics {
                        income_idx: r.u32()?,
                        rent_idx: r.u16()?,
                        burden: r.option(WireReader::u16)?,
                        adults: r.u16()?,
                    },
                ))
            })?,
        })
    }
}

impl IncomeSnapshot {
    pub(crate) fn validate(&self, sim: &Simulation, map: &Map, hour: u64) -> Result<(), String> {
        if self
            .published_hour
            .is_some_and(|published| published > hour)
            || self.median_burden.is_some_and(|burden| burden > MAX_BURDEN)
        {
            return Err("invalid income publication time or median burden".into());
        }
        let residences = sim.read::<Residences>();
        for (&building, home) in &self.by_building {
            if map.get(building).is_none()
                || !residences.by_building.contains_key(&building)
                || home.burden.is_some_and(|burden| burden > MAX_BURDEN)
            {
                return Err(format!(
                    "invalid residential income record for {building:?}"
                ));
            }
        }
        Ok(())
    }
}

impl WireDecode for DemandP10 {
    fn decode(r: &mut WireReader<'_>) -> Result<Self, WireError> {
        Ok(Self {
            household_formation: r.f32()?,
            affordability: r.f32()?,
            educated_unemployed: r.f32()?,
            uneducated_unemployed: r.f32()?,
            skilled_shortage: [r.u32()?, r.u32()?, r.u32()?],
            effective_tax_permille: [
                r.option(WireReader::u16)?,
                r.option(WireReader::u16)?,
                r.option(WireReader::u16)?,
                r.option(WireReader::u16)?,
            ],
        })
    }
}

impl DemandP10 {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if [
            self.household_formation,
            self.affordability,
            self.educated_unemployed,
            self.uneducated_unemployed,
        ]
        .into_iter()
        .any(|driver| !driver.is_finite())
            || self
                .effective_tax_permille
                .iter()
                .flatten()
                .any(|&rate| rate > MAX_TAX_RATE_PERMILLE)
        {
            return Err("invalid P10 demand driver or effective tax rate".into());
        }
        Ok(())
    }
}
