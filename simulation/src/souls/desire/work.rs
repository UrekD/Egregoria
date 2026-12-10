use crate::economy::cargo::LoadId;
use crate::map::BuildingID;
use crate::map_dynamic::mode_choice::CAR_FREEFLOW_PACE;
use crate::map_dynamic::{Destination, Router};
use crate::souls::human::HumanDecisionKind;
use crate::transportation::Location;
use crate::world::{CompanyID, VehicleID};
use egui_inspect::Inspect;
use geom::Vec2;
use prototypes::{
    DayTime, GameTime, RecTimeInterval, MINUTES_PER_HOUR, SECONDS_PER_HOUR, SECONDS_PER_MINUTE,
    SECONDS_PER_REALTIME_SECOND,
};
use serde::{Deserialize, Serialize};

/// The pace of a walker, metres per real second: the middle of what people walk at.
pub(crate) const USUAL_WALKING_PACE: f32 = 1.2;
/// What a driver walks from the curb to the door, metres.
const CURB_TO_DOOR: f32 = 60.0;
/// Road distance over straight distance.
const COMMUTE_DETOUR: f32 = 1.3;
/// Nobody sets out for work earlier than this ahead of their shift, game seconds.
pub(crate) const MAX_COMMUTE_LEAD: i32 = 3 * SECONDS_PER_HOUR;

/// Real seconds a worker needs to get from `home` to `door`: by car when they
/// have one, and then a walk from the curb, or on foot at `walking_speed`.
pub(crate) fn commute_seconds(home: Vec2, door: Vec2, has_car: bool, walking_speed: f32) -> f32 {
    let distance = home.distance(door) * COMMUTE_DETOUR;
    if has_car {
        distance / CAR_FREEFLOW_PACE + CURB_TO_DOOR / walking_speed
    } else {
        distance / walking_speed
    }
}

/// How early, in game seconds, a worker with this commute sets out.
pub(crate) fn commute_lead(commute_seconds: f32) -> i32 {
    ((commute_seconds * SECONDS_PER_REALTIME_SECOND as f32) as i32).clamp(0, MAX_COMMUTE_LEAD)
}

#[derive(Debug, Copy, Clone, Serialize, Deserialize)]
pub enum WorkKind {
    Driver {
        deliver_order: Option<BuildingID>,
        truck: VehicleID,
        #[serde(default)]
        load: Option<LoadId>,
    },
    Worker,
}
debug_inspect_impl!(WorkKind);

#[derive(Inspect, Debug, Clone, Serialize, Deserialize)]
pub struct Work {
    pub workplace: BuildingID,
    pub work_inter: RecTimeInterval,
    pub kind: WorkKind,
    pub last_score: f32,
    #[inspect(skip)]
    #[serde(default)]
    pub(crate) employer: Option<CompanyID>,
    #[inspect(skip)]
    #[serde(default)]
    attendance: Option<(CompanyID, i32)>,
}

impl Work {
    pub fn new(workplace: BuildingID, kind: WorkKind, offset: f32) -> Self {
        Work {
            workplace,
            work_inter: RecTimeInterval::new(
                (8, (offset * MINUTES_PER_HOUR as f32) as i32),
                (18, (offset * MINUTES_PER_HOUR as f32) as i32),
            ),
            kind,
            last_score: 0.0,
            employer: None,
            attendance: None,
        }
    }

    /// `pickup` is where the driver collects the load when the depot's own
    /// truck goes to a supplier for it.
    pub fn apply(
        &mut self,
        loc: &Location,
        router: &Router,
        pickup: Option<BuildingID>,
    ) -> HumanDecisionKind {
        use HumanDecisionKind::*;
        let commute = GoWork {
            workplace: self.workplace,
            employer: self.employer,
        };
        match self.kind {
            WorkKind::Worker => commute,
            WorkKind::Driver {
                deliver_order,
                truck,
                load,
            } => {
                if &Location::Building(self.workplace) != loc {
                    MultiStack(vec![commute, SetVehicle(router.personal_car)])
                } else if let Some((b, pickup)) =
                    deliver_order.zip(pickup.filter(|_| load.is_some()))
                {
                    // The truck collects at the supplier and unloads at the depot.
                    MultiStack(vec![
                        SetVehicle(router.personal_car),
                        DeliverLoad {
                            destination: b,
                            load: load.unwrap(),
                        },
                        GoTo(Destination::Building(b)),
                        Collect(pickup),
                        SetVehicle(Some(truck)),
                    ])
                } else if let Some(b) = deliver_order {
                    MultiStack(vec![
                        SetVehicle(router.personal_car),
                        GoTo(Destination::Building(self.workplace)),
                        load.map_or(DeliverAtBuilding(b), |load| DeliverLoad {
                            destination: b,
                            load,
                        }),
                        GoTo(Destination::Building(b)),
                        SetVehicle(Some(truck)),
                    ])
                } else {
                    Yield
                }
            }
        }
    }

    pub(crate) fn record_attendance(&mut self, time: &GameTime, employer: CompanyID) {
        if self.employer == Some(employer) && self.work_inter.is_active(&time.daytime) {
            self.attendance = Some((employer, time.daytime.day));
        }
    }

    pub(crate) fn attended_today(&self, time: &GameTime, live_employer: Option<CompanyID>) -> bool {
        live_employer.is_some_and(|employer| {
            self.employer == Some(employer) && self.attendance == Some((employer, time.daytime.day))
        })
    }

    pub(crate) fn shift_ending(&self, time: &GameTime, minutes: i32) -> bool {
        let later = DayTime::new(
            time.daytime
                .gamesec()
                .saturating_add(minutes * SECONDS_PER_MINUTE),
        );
        self.work_inter.is_active(&time.daytime) && !self.work_inter.is_active(&later)
    }

    pub(crate) fn record_sick_absence(&mut self) {
        self.last_score = 0.0;
    }

    /// Whether the shift calls the worker now: for a worker who sets out `lead`
    /// game seconds before the shift begins, to be there when it does. The end of
    /// the shift stays put.
    pub(crate) fn shift_score(
        &self,
        time: &GameTime,
        loc: &Location,
        attended: Option<(BuildingID, i32)>,
        lead: i32,
    ) -> f32 {
        let ahead = DayTime::new(time.daytime.gamesec().saturating_add(lead.max(0)));
        let shift_day = if self.work_inter.is_active(&time.daytime) {
            time.daytime.day
        } else if self.work_inter.is_active(&ahead) {
            ahead.day
        } else {
            return 0.0;
        };
        let at_work = *loc == Location::Building(self.workplace);
        if at_work || attended != Some((self.workplace, shift_day)) {
            1.0
        } else {
            0.0
        }
    }

    pub fn score(&self, time: &GameTime) -> f32 {
        if self.work_inter.dist_start(&time.daytime) == 0 {
            0.5
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::INITIAL_TICK;
    use prototypes::{GameTime, Tick, TICKS_PER_MINUTE};

    /// The first time of day with this hour and minute.
    fn at(hour: i32, minute: i32) -> GameTime {
        (0..24 * 60)
            .map(|step| GameTime::new(Tick(INITIAL_TICK + step * TICKS_PER_MINUTE)))
            .find(|time| time.daytime.hour == hour && time.daytime.minute == minute)
            .unwrap()
    }

    fn driver(building: BuildingID) -> Work {
        let mut work = Work::new(building, WorkKind::Worker, 0.0);
        work.work_inter = RecTimeInterval::new((8, 0), (18, 0));
        work
    }

    #[test]
    fn bays2_a_night_driver_sets_out_before_midnight() {
        let building = BuildingID::default();
        let mut work = driver(building);
        work.work_inter = RecTimeInterval::new((1, 0), (9, 0));
        let time = at(23, 30);
        assert_eq!(
            work.shift_score(
                &time,
                &Location::Outside,
                Some((building, time.daytime.day)),
                2 * SECONDS_PER_HOUR
            ),
            1.0,
        );
    }

    #[test]
    fn freight9_a_commute_lead_opens_the_shift_early_and_leaves_its_end_alone() {
        let building = BuildingID::default();
        let work = driver(building);
        let (home, at_work) = (Location::Outside, Location::Building(building));
        let two_hours = 2 * SECONDS_PER_HOUR;
        let score = |time: GameTime, loc: &Location, lead| work.shift_score(&time, loc, None, lead);
        // Setting out two hours ahead: from six o'clock, not before.
        assert_eq!(score(at(5, 30), &home, two_hours), 0.0);
        assert_eq!(score(at(6, 30), &home, two_hours), 1.0);
        assert_eq!(score(at(6, 30), &home, 0), 0.0, "no lead, no early start");
        assert_eq!(score(at(9, 0), &home, 0), 1.0);
        // The shift still ends at its end, with or without the lead.
        assert_eq!(score(at(17, 30), &at_work, two_hours), 1.0);
        assert_eq!(score(at(18, 30), &at_work, two_hours), 0.0);
        assert_eq!(score(at(23, 0), &home, two_hours), 0.0);
        // A driver who already attended this shift need not return.
        let day = at(17, 0).daytime.day;
        let attended = Some((building, day));
        assert_eq!(
            work.shift_score(&at(17, 0), &home, attended, two_hours),
            0.0
        );
    }
}
