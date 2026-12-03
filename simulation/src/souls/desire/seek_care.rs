use crate::health::{Case, CaseStatus};
use crate::souls::human::HumanDecisionKind;
use crate::{HumanEnt, Map};

pub(crate) struct SeekCare;

impl SeekCare {
    pub(crate) fn decision(human: &HumanEnt, case: Case, map: &Map) -> HumanDecisionKind {
        match case.status {
            CaseStatus::Waiting => match case
                .walk_in_clinic()
                .filter(|&clinic| map.is_open_site(clinic))
            {
                Some(clinic) => HumanDecisionKind::SeekCare { clinic },
                None => human.go_home(),
            },
            CaseStatus::Recovering { .. } => human.go_home(),
            CaseStatus::Assigned { .. }
            | CaseStatus::Boarded { .. }
            | CaseStatus::ReturningAboard { .. }
            | CaseStatus::InCare { .. } => HumanDecisionKind::Yield,
        }
    }
}
