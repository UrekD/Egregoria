use geom::Vec2;

use crate::souls::demography::{Life, RETIRED, RETIRE_PENDING};
use crate::utils::resources::Resources;
use crate::{HumanID, Simulation};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Workforce {
    pub employed: u32,
    pub pending_hires: u32,
    pub unemployed: u32,
    pub retired: u32,
}

pub fn is_workforce(life: Option<&Life>) -> bool {
    life.is_none_or(|life| life.flags & RETIRED == 0)
}

pub fn may_dispatch(life: Option<&Life>) -> bool {
    life.is_none_or(|life| life.flags & (RETIRED | RETIRE_PENDING) == 0)
}

pub fn workforce_counts(_sim: &Simulation) -> Workforce {
    Workforce::default()
}

pub fn apply_for_job(_resources: &Resources, _id: HumanID, _pos: Vec2) -> bool {
    false
}
