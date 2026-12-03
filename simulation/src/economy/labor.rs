use geom::Vec2;
use prototypes::ItemID;

use crate::economy::Market;
use crate::souls::demography::{Demography, EduLevel, Life, RETIRED, RETIRE_PENDING};
use crate::utils::resources::Resources;
use crate::world::HumanEnt;
use crate::{HumanID, Simulation, SoulID};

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

pub(super) fn pending_hire(human: &HumanEnt, job: ItemID) -> bool {
    human
        .bought
        .0
        .get(&job)
        .is_some_and(|trades| !trades.is_empty())
}

pub fn workforce_counts(sim: &Simulation) -> Workforce {
    let demo = sim.read::<Demography>();
    let jobs = ItemID::new("job-opening");
    let mut workforce = Workforce::default();
    for (id, human) in sim.world().humans.iter() {
        let count = if !is_workforce(demo.lives.get(&id)) {
            &mut workforce.retired
        } else if human.work.is_some() {
            &mut workforce.employed
        } else if pending_hire(human, jobs) {
            &mut workforce.pending_hires
        } else {
            &mut workforce.unemployed
        };
        *count = count.saturating_add(1);
    }
    workforce
}

pub fn apply_for_job(resources: &Resources, id: HumanID, pos: Vec2) -> bool {
    let demo = resources.try_read::<Demography>().ok();
    let life = demo.as_deref().and_then(|demo| demo.lives.get(&id));
    if !is_workforce(life) {
        return false;
    }
    let mut market = resources.write::<Market>();
    market.buy(SoulID::Human(id), pos, ItemID::new("job-opening"), 1);
    market.refresh_job_application(id, life.map_or(EduLevel::None, |life| life.edu));
    true
}

/// Move a standing order after a daily visit changes the applicant's education.
pub fn on_education_changed(resources: &Resources, human: HumanID, education: EduLevel) {
    resources
        .write::<Market>()
        .refresh_job_application(human, education);
}

/// Withdraw a standing order when retirement removes the worker from the workforce.
pub fn withdraw_application(resources: &Resources, human: HumanID) {
    resources.write::<Market>().withdraw_job_application(human);
}
