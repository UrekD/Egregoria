use crate::map::BuildingID;
use crate::souls::demography::Cohort;
use crate::Simulation;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EduTier {
    Primary,
    Secondary,
    Tertiary,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EduAccess {
    pub covered: bool,
}

pub fn education_access(_sim: &Simulation, _home: BuildingID, _tier: EduTier) -> EduAccess {
    EduAccess::default()
}

pub fn cohort_daily(_cohort: &mut Cohort, _covered: bool) {}
