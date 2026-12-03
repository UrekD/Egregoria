use prototypes::ServiceKind;
use slotmapd::Key;

use crate::map::BuildingID;
use crate::map_dynamic::CoverageGrid;
use crate::souls::demography::{Cohort, CohortStage, EduLevel, Life};
use crate::{HumanID, Simulation, SimulationOptions};

pub(super) const SCHOOL_COVERAGE: f32 = 30.0;
const EDUCATED_HOURS: u8 = 24;
const PRI_DAYS: u16 = 12;
const SEC_DAYS: u16 = 24;
pub const ADULT_SEC_DAYS: u16 = 24;

const MIGRATION_EDU_MIX: [u8; 3] = [25, 45, 30];
const IMMIGRANT_EDU_MIX: [u8; 3] = [25, 45, 30];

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

/// School coverage at an existing home. The tertiary path requires University.
pub fn education_access(sim: &Simulation, home: BuildingID, tier: EduTier) -> EduAccess {
    EduAccess {
        covered: tier != EduTier::Tertiary
            && sim.map().get(home).is_some()
            && sim
                .read::<CoverageGrid>()
                .coverage(home, ServiceKind::School)
                >= SCHOOL_COVERAGE,
    }
}

/// Call once per eligible cohort on its daily visit, starting at school age.
pub fn cohort_daily(cohort: &mut Cohort, covered: bool) {
    if covered
        && matches!(
            cohort.stage,
            CohortStage::Dependent { .. } | CohortStage::Ward { .. }
        )
    {
        cohort.school_days = cohort.school_days.saturating_add(1);
    }
}

pub fn adult_daily(life: &mut Life, covered: bool) {
    if covered && life.edu == EduLevel::Primary {
        life.adult_edu_days = life.adult_edu_days.saturating_add(1);
        if life.adult_edu_days >= ADULT_SEC_DAYS {
            life.edu = EduLevel::Secondary;
        }
    }
}

pub fn graduation_level(school_days: u16) -> EduLevel {
    match school_days {
        SEC_DAYS.. => EduLevel::Secondary,
        PRI_DAYS.. => EduLevel::Primary,
        _ => EduLevel::None,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LegacyEducation {
    AccruedHours,
    KeyedMix { seed: u64 },
}

impl LegacyEducation {
    /// Select a policy once for the entire snapshot before migrating its humans.
    pub fn from_snapshot(sim: &Simulation) -> Self {
        let mode = if sim
            .world()
            .humans
            .values()
            .any(|human| human.household.education_hours() > 0)
        {
            Self::AccruedHours
        } else {
            Self::KeyedMix {
                seed: sim.read::<SimulationOptions>().seed,
            }
        };
        log::info!("{}", mode.summary());
        mode
    }

    fn summary(self) -> &'static str {
        match self {
            Self::AccruedHours => "Legacy education migration used the saved 24-hour qualification threshold.",
            Self::KeyedMix { .. } => "Legacy education migration used the keyed mix because all saved hours were zero. The mix can change the 25% L4 education decision in an all-zero-hours fixture.",
        }
    }

    pub fn level(self, id: HumanID, hours: u8) -> EduLevel {
        match self {
            Self::AccruedHours => match hours {
                EDUCATED_HOURS.. => EduLevel::Secondary,
                1.. => EduLevel::Primary,
                _ => EduLevel::None,
            },
            Self::KeyedMix { seed } => {
                let roll = splitmix64(seed ^ id.data().as_ffi());
                level_from_mix(roll, MIGRATION_EDU_MIX)
            }
        }
    }
}

/// Apply the immigrant mix to the education draw from the life-course system.
pub fn immigrant_level(roll: u64) -> EduLevel {
    level_from_mix(roll, IMMIGRANT_EDU_MIX)
}

fn level_from_mix(roll: u64, mix: [u8; 3]) -> EduLevel {
    let [none, primary, secondary] = mix.map(u64::from);
    let roll = roll % (none + primary + secondary);
    if roll < none {
        EduLevel::None
    } else if roll < none + primary {
        EduLevel::Primary
    } else {
        EduLevel::Secondary
    }
}

fn splitmix64(value: u64) -> u64 {
    let value = value.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    value ^ (value >> 31)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EducationMetrics {
    pub coverage_share: Option<u16>,
    pub seat_coverage_share: Option<u16>,
}

/// Measure the coverage proxy in permille, weighted by the number of children
/// each cohort represents.
pub fn coverage_metrics(access: impl IntoIterator<Item = (EduAccess, u8)>) -> EducationMetrics {
    let mut total = 0u64;
    let mut covered = 0u64;
    for (access, children) in access {
        total += u64::from(children);
        if access.covered {
            covered += u64::from(children);
        }
    }
    EducationMetrics {
        coverage_share: (total > 0)
            .then(|| (u128::from(covered) * 1_000 / u128::from(total)) as u16),
        seat_coverage_share: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::economy::jobtiers::{professional_enabled, tier_split};
    use crate::map::ZoneKind;
    use crate::souls::demography::EventId;
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use geom::{vec2, vec3, Vec2};
    use slotmapd::KeyData;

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
            cohort_daily(
                &mut cohort,
                education_access(&sim, home, EduTier::Primary).covered,
            );
            assert_eq!(cohort.school_days, expected_days, "coverage {score}");
        }
    }

    #[test]
    fn cohort_daily_contract_with_cohort_update() {
        let mut cohort = ward(BuildingID::default());
        cohort_daily(&mut cohort, true);
        assert_eq!(cohort.school_days, 1, "one day per cohort visit");
        assert_eq!(
            cohort.edu,
            EduLevel::None,
            "education is finalized at graduation"
        );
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

    #[test]
    fn legacy_24h_maps_to_secondary() {
        let legacy = LegacyEducation::AccruedHours;
        let id = HumanID::default();
        for (hours, expected) in [
            (0, EduLevel::None),
            (1, EduLevel::Primary),
            (23, EduLevel::Primary),
            (24, EduLevel::Secondary),
            (48, EduLevel::Secondary),
        ] {
            assert_eq!(legacy.level(id, hours), expected, "{hours} hours");
        }
    }

    #[test]
    fn all_zero_hours_use_keyed_mix_and_are_reported() {
        let mut test = TestCtx::new_fast();
        test.build_roads(&[vec3(70.0, 100.0, 0.0), vec3(830.0, 100.0, 0.0)]);
        let home = test.build_house_near(vec2(230.0, 130.0));
        let id = spawn_human(&mut test.g, home).unwrap();
        let seed = test.g.read::<crate::SimulationOptions>().seed;
        let mode = LegacyEducation::from_snapshot(&test.g);
        assert_eq!(mode, LegacyEducation::KeyedMix { seed });
        assert!(mode.summary().contains("keyed mix"));
        assert!(mode.summary().contains("25% L4 education decision"));
        test.g
            .world
            .edit_human(id, |human| human.household.earn_education_hour());
        assert_eq!(
            LegacyEducation::from_snapshot(&test.g),
            LegacyEducation::AccruedHours
        );
    }

    #[test]
    fn migration_mix_is_keyed_deterministic() {
        let ids = (1..=4_096).map(|key| HumanID::from(KeyData::from_ffi(key)));
        let mode = LegacyEducation::KeyedMix { seed: 12 };
        let forward: Vec<_> = ids.clone().map(|id| mode.level(id, 0)).collect();
        let mut backward: Vec<_> = ids.clone().rev().map(|id| mode.level(id, 0)).collect();
        backward.reverse();
        assert_eq!(forward, backward);
        assert!(ids.enumerate().any(|(index, id)| {
            (LegacyEducation::KeyedMix { seed: 13 }).level(id, 0) != forward[index]
        }));
        for (level, share) in [
            (EduLevel::None, 25),
            (EduLevel::Primary, 45),
            (EduLevel::Secondary, 30),
        ] {
            let count = forward
                .iter()
                .filter(|&&assigned| assigned == level)
                .count();
            assert!((share - 3) * forward.len() <= count * 100);
            assert!(count * 100 <= (share + 3) * forward.len());
        }
    }

    #[test]
    fn coverage_and_seat_coverage_are_distinct_metrics() {
        assert_eq!(coverage_metrics([]), EducationMetrics::default());
        let metrics = coverage_metrics([
            (EduAccess { covered: true }, 3),
            (EduAccess { covered: false }, 1),
        ]);
        assert_eq!(metrics.coverage_share, Some(750));
        assert_eq!(metrics.seat_coverage_share, None);
    }

    #[test]
    fn professional_disabled_until_tertiary_path() {
        assert!(!professional_enabled());
        assert_eq!(
            tier_split(ZoneKind::Office, 1, professional_enabled()),
            [0, 16, 0]
        );
        let test = TestCtx::new_fast();
        test.build_roads(&[vec3(70.0, 100.0, 0.0), vec3(830.0, 100.0, 0.0)]);
        let home = test.build_house_near(vec2(230.0, 130.0));
        test.g
            .write::<CoverageGrid>()
            .by_kind
            .entry(ServiceKind::School)
            .or_default()
            .insert(home, 100.0);
        assert!(education_access(&test.g, home, EduTier::Secondary).covered);
        assert!(!education_access(&test.g, home, EduTier::Tertiary).covered);
        assert_eq!(graduation_level(u16::MAX), EduLevel::Secondary);
    }

    #[test]
    fn graduation_uses_school_days() {
        for (days, expected) in [
            (0, EduLevel::None),
            (11, EduLevel::None),
            (12, EduLevel::Primary),
            (23, EduLevel::Primary),
            (24, EduLevel::Secondary),
        ] {
            assert_eq!(graduation_level(days), expected);
        }
    }

    #[test]
    fn adult_schooling_upgrades_primary_at_the_threshold() {
        let mut life = Life {
            born_life_day: -54,
            edu: EduLevel::Primary,
            adult_edu_days: ADULT_SEC_DAYS - 1,
            flags: 0,
            cohorts: [None; 3],
            retire_event: None,
            senior_event: None,
            home_pos: Vec2::ZERO,
        };
        adult_daily(&mut life, false);
        assert_eq!(life.adult_edu_days, ADULT_SEC_DAYS - 1);
        assert_eq!(life.edu, EduLevel::Primary);
        adult_daily(&mut life, true);
        assert_eq!(life.adult_edu_days, ADULT_SEC_DAYS);
        assert_eq!(life.edu, EduLevel::Secondary);
        adult_daily(&mut life, true);
        assert_eq!(life.adult_edu_days, ADULT_SEC_DAYS);
    }
}
