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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map_dynamic::CoverageGrid;
    use crate::souls::demography::{CohortStage, EduLevel, EventId};
    use crate::tests::TestCtx;
    use geom::{vec2, vec3, Vec2};
    use prototypes::ServiceKind;

    fn ward(origin: BuildingID) -> Cohort {
        Cohort {
            born_life_day: 0,
            n: 3,
            school_days: 0,
            edu: EduLevel::None,
            stage: CohortStage::Ward {
                since_slice: 0,
                expires_slice: 10_000,
                origin,
                last_pos: Vec2::ZERO,
            },
            come_of_age: Some((7_776, EventId(0))),
        }
    }

    #[test]
    fn schooling_accrues_only_with_coverage() {
        let test = TestCtx::new_fast();
        test.build_roads(&[vec3(70.0, 100.0, 0.0), vec3(830.0, 100.0, 0.0)]);
        let home = test.build_house_near(vec2(230.0, 130.0));
        let sim = test.g;
        let mut cohort = ward(home);
        for (score, expected_days) in [(0.0, 0), (29.9, 0), (30.0, 1), (65.0, 2), (0.0, 2)] {
            sim.write::<CoverageGrid>()
                .by_kind
                .entry(ServiceKind::School)
                .or_default()
                .insert(home, score);
            cohort_daily(&mut cohort, education_access(&sim, home, EduTier::Primary).covered);
            assert_eq!(cohort.school_days, expected_days, "coverage {score}");
        }
    }

    #[test]
    fn cohort_daily_contract_with_cohort_update() {
        let mut cohort = ward(BuildingID::default());
        cohort_daily(&mut cohort, true);
        assert_eq!(cohort.school_days, 1, "one day per cohort visit");
        assert_eq!(cohort.edu, EduLevel::None, "education is finalized at graduation");
        assert_eq!(cohort.come_of_age, Some((7_776, EventId(0))));
        assert_eq!(cohort.n, 3);

        cohort.stage = CohortStage::Waiting {
            since_slice: 7_776,
            expires_slice: 10_000,
            origin: BuildingID::default(),
            last_pos: Vec2::ZERO,
            orphan: true,
        };
        cohort.come_of_age = None;
        cohort_daily(&mut cohort, true);
        assert_eq!(cohort.school_days, 1);
    }
}
