use std::collections::{BTreeMap, BTreeSet, VecDeque};

use prototypes::{DayTime, GameTime, ItemID, Money, Tick};
use simulation::diagnostics::elapsed_tick;
use simulation::economy::cargo::{CargoBook, IMPORT_WAIT_WARNING};
use simulation::economy::progression::{milestone_population, milestone_reward, ProgressionState};
use simulation::economy::{
    balance::{DEMAND_INTERVAL_TICKS, MIN_DEMAND_POPULATION},
    Budget, Government, ZoneDemand,
};
use simulation::garbage::{
    GarbageDepotEvent, GarbageDepotEventKind, GarbageDepotEventReader, GarbageFleet,
};
use simulation::map::{BuildingID, JunctionRuleError, ZoneKind};
use simulation::map_dynamic::{ElectricityFlow, LineID, SiteUtilityReader, Transit, UtilityStatus};
use simulation::souls::events::{FireEventKind, Fires};
use simulation::souls::residence::Residences;
use simulation::world_command::{CommandOutcomes, Rejection};
use simulation::{HumanID, PopulationScale, Simulation};
use slotmapd::Key;

const CAPACITY: usize = 200;
const SAMPLE_INTERVAL: u64 = DEMAND_INTERVAL_TICKS;
const UNEMPLOYMENT_PERCENT: usize = 25;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum NotificationKind {
    MilestoneReached,
    CommandRejected,
    NegativeBudget,
    BudgetDeficit,
    Blackout,
    NoWater,
    NoSewage,
    Fire,
    FireCollapse,
    FireUnserved,
    GarbageDepotFull,
    ClinicOverloaded,
    SevereCaseUntreated,
    ClearanceBlocked,
    SuspendedLine,
    HighUnemployment,
    StalledDemand,
    NoImportRoute,
    ImportsLagging,
}

impl NotificationKind {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::MilestoneReached => "Milestone reached",
            Self::CommandRejected => "Command rejected",
            Self::NegativeBudget => "Negative treasury",
            Self::BudgetDeficit => "Operating deficit",
            Self::Blackout => "Blackout",
            Self::NoWater => "Water shortage",
            Self::NoSewage => "Sewage shortage",
            Self::Fire => "Fire",
            Self::FireCollapse => "Fire damage",
            Self::FireUnserved => "Fire awaiting response",
            Self::GarbageDepotFull => "Garbage depot full",
            Self::ClinicOverloaded => "Clinic overloaded",
            Self::SevereCaseUntreated => "Severe case awaiting care",
            Self::ClearanceBlocked => "Clearance blocked",
            Self::SuspendedLine => "Suspended line",
            Self::HighUnemployment => "High unemployment",
            Self::StalledDemand => "Stalled demand",
            Self::NoImportRoute => "No import route",
            Self::ImportsLagging => "Imports lagging",
        }
    }

    pub(crate) fn severity(self) -> Severity {
        match self {
            Self::MilestoneReached | Self::StalledDemand => Severity::Info,
            Self::BudgetDeficit
            | Self::SuspendedLine
            | Self::HighUnemployment
            | Self::NoImportRoute
            | Self::ImportsLagging
            | Self::ClinicOverloaded
            | Self::GarbageDepotFull => Severity::Warning,
            _ => Severity::Error,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Severity {
    Info,
    Warning,
    Error,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AlertTarget {
    Building(BuildingID),
    Line(LineID),
    CityWide,
}

#[derive(Clone, Debug)]
pub(crate) struct Notification {
    pub kind: NotificationKind,
    pub severity: Severity,
    tick: Tick,
    pub daytime: DayTime,
    source: Option<AlertSource>,
    pub target: AlertTarget,
    pub text: String,
}

#[derive(Default)]
pub(crate) struct NotificationCenter {
    items: VecDeque<Notification>,
}

impl NotificationCenter {
    pub(crate) fn push(&mut self, notification: Notification) {
        push_bounded(&mut self.items, notification);
    }

    pub(crate) fn iter(
        &self,
    ) -> impl DoubleEndedIterator<Item = &Notification> + ExactSizeIterator {
        self.items.iter()
    }

    pub(crate) fn clear(&mut self) {
        self.items.clear();
    }
}

fn push_bounded(items: &mut VecDeque<Notification>, notification: Notification) {
    if items.len() == CAPACITY {
        items.pop_front();
    }
    items.push_back(notification);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum AlertSource {
    Line(LineID),
    CityWide,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct AlertKey {
    kind: NotificationKind,
    source: AlertSource,
}

#[derive(Clone, Copy)]
struct SampleTime {
    elapsed: Tick,
    calendar: GameTime,
}

impl SampleTime {
    fn daytime_at(self, tick: Tick) -> DayTime {
        // Fire events use elapsed ticks, which are independent of clock changes.
        let age = self.elapsed.0.saturating_sub(tick.0);
        if age == 0 {
            self.calendar.daytime
        } else {
            GameTime::new(Tick(self.calendar.tick.0.saturating_sub(age))).daytime
        }
    }
}

struct ActiveAlert {
    started: Tick,
    last_seen: Tick,
    target: AlertTarget,
    text: String,
}

#[derive(Default)]
struct NetworkAlert {
    first: Option<BuildingID>,
    count: usize,
    awaiting_refresh: bool,
}

impl NetworkAlert {
    fn add_affected(&mut self, id: BuildingID) {
        self.first.get_or_insert(id);
        self.count += 1;
    }

    fn record_status(&mut self, id: BuildingID, status: UtilityStatus) {
        match status {
            UtilityStatus::Shortage => self.add_affected(id),
            UtilityStatus::Unknown => self.awaiting_refresh = true,
            UtilityStatus::Served | UtilityStatus::Disconnected => {}
        }
    }
}

#[derive(Default)]
struct GarbageAlerts {
    events: Option<GarbageDepotEventReader>,
    alerted: BTreeMap<BuildingID, u64>,
}

#[derive(Default)]
struct HealthAlerts {
    observed_revision: Option<u64>,
    /// Clinics announced as full, with the last tick each was seen full.
    full_clinics: BTreeMap<BuildingID, Tick>,
    notified_cases: BTreeMap<HumanID, Tick>,
}

impl HealthAlerts {
    /// Returns the clinics that start a new full episode. An episode ends only
    /// after the clinic stays below capacity for a sampling interval, so a bed
    /// that turns over and refills does not announce the clinic again.
    fn announce_full(&mut self, full: &BTreeSet<BuildingID>, now: Tick) -> Vec<BuildingID> {
        self.full_clinics.retain(|site, seen| {
            full.contains(site) || now.0.saturating_sub(seen.0) < SAMPLE_INTERVAL
        });
        full.iter()
            .copied()
            .filter(|&site| self.full_clinics.insert(site, now).is_none())
            .collect()
    }
}

/// The HUD observes even while hidden. The next visible frame publishes the
/// bounded backlog to history and uses those notifications for the toast UI.
#[derive(Default)]
pub(super) struct NotificationSampler {
    pending: VecDeque<Notification>,
    last_batch_seq: Option<u64>,
    fire_cursor: Option<u64>,
    unserved_fires: Option<BTreeSet<u64>>,
    blocked_clearance: Option<BTreeSet<BuildingID>>,
    garbage: GarbageAlerts,
    health: HealthAlerts,
    last_milestone: Option<u8>,
    last_sampled_tick: Option<Tick>,
    active: BTreeMap<AlertKey, ActiveAlert>,
    operating_balance: Option<i128>,
    operating_losses: u8,
    stalled_samples: u8,
}

impl NotificationSampler {
    pub(super) fn track_garbage(&mut self, sim: &Simulation) {
        self.subscribe_garbage(sim);
        // This is the fresh world installation boundary, before the next
        // worker step can move an already waiting patient to another phase.
        self.observe_health(
            sim,
            SampleTime {
                elapsed: elapsed_tick(sim),
                calendar: *sim.read::<GameTime>(),
            },
        );
    }

    fn subscribe_garbage(&mut self, sim: &Simulation) {
        self.garbage = GarbageAlerts {
            events: Some(sim.read::<GarbageFleet>().subscribe_depot_events()),
            ..Default::default()
        };
    }

    fn observe_garbage(&mut self, sim: &Simulation, now: SampleTime) {
        let Some(reader) = &self.garbage.events else {
            self.subscribe_garbage(sim);
            return;
        };
        for event in reader.take_events() {
            self.record_garbage_event(event, now);
        }
    }

    fn record_garbage_event(&mut self, event: GarbageDepotEvent, now: SampleTime) {
        use GarbageDepotEventKind::*;

        let GarbageDepotEvent {
            site,
            episode,
            tick,
            kind,
        } = event;
        if matches!(kind, Recovered) {
            self.garbage.alerted.remove(&site);
            return;
        }
        if self.garbage.alerted.insert(site, episode) == Some(episode) {
            return;
        }
        let text = match kind {
            Full => "A garbage depot has no room to accept waste",
            UnloadTimeout => "A garbage truck ran out of time to unload at a full depot",
            Recovered => unreachable!(),
        };
        let tick = Tick(tick);
        self.emit(
            NotificationKind::GarbageDepotFull,
            tick,
            now.daytime_at(tick),
            None,
            AlertTarget::Building(site),
            text.into(),
        );
    }

    fn observe_health(&mut self, sim: &Simulation, now: SampleTime) {
        super::overlays::with_health_readout(sim, |health| {
            if self.health.observed_revision.replace(health.revision) == Some(health.revision) {
                return;
            }
            for site in self.health.announce_full(&health.full_clinics, now.elapsed) {
                self.emit(
                    NotificationKind::ClinicOverloaded,
                    now.elapsed,
                    now.calendar.daytime,
                    None,
                    AlertTarget::Building(site),
                    "All clinic beds are claimed by patients".into(),
                );
            }
            // Case identity survives transport, retries and detached copies.
            // Keep a delivered notice until that case leaves the sparse table.
            self.health
                .notified_cases
                .retain(|person, since| health.severe_episodes.get(person) == Some(since));
            let mut newly_untreated = Vec::new();
            for &(person, since, site) in &health.severe_untreated {
                if self.health.notified_cases.insert(person, since) != Some(since) {
                    newly_untreated.push(site);
                }
            }
            let Some(&first) = newly_untreated.first() else {
                return;
            };
            let (target, text) = match newly_untreated[..] {
                [_] => (
                    first.map_or(AlertTarget::CityWide, AlertTarget::Building),
                    "A severe case has waited 25+ min for care".into(),
                ),
                _ => (
                    AlertTarget::CityWide,
                    format!(
                        "{} severe cases have waited 25+ min for care",
                        newly_untreated.len()
                    ),
                ),
            };
            self.emit(
                NotificationKind::SevereCaseUntreated,
                now.elapsed,
                now.calendar.daytime,
                None,
                target,
                text,
            );
        });
    }

    pub(super) fn observe(&mut self, sim: &Simulation) {
        let tick = elapsed_tick(sim);
        let now = SampleTime {
            elapsed: tick,
            calendar: *sim.read::<GameTime>(),
        };
        self.observe_rejections(sim, now);
        self.observe_fires(sim, now);
        self.observe_garbage(sim, now);
        self.observe_health(sim, now);
        let milestone = sim.read::<ProgressionState>().highest_milestone;
        if let Some(previous) = self.last_milestone.replace(milestone) {
            for reached in previous.saturating_add(1)..=milestone {
                if let Some(grant) = milestone_reward(reached) {
                    self.emit(
                        NotificationKind::MilestoneReached,
                        now.elapsed,
                        now.calendar.daytime,
                        None,
                        AlertTarget::CityWide,
                        format!("Milestone {reached} reached · {grant} awarded"),
                    );
                }
            }
        }
        if self
            .last_sampled_tick
            .is_none_or(|previous| tick.0.saturating_sub(previous.0) >= SAMPLE_INTERVAL)
        {
            self.last_sampled_tick = Some(tick);
            self.sample(sim, now);
            self.observe_unserved_fires(sim, now);
            self.observe_clearance(sim, now);
            // The sampling interval gives recovered conditions a cooldown before
            // they can recur. Resolved or deleted sources keep no state.
            self.active.retain(|_, active| active.last_seen == tick);
        }
    }

    pub(super) fn drain(&mut self) -> impl ExactSizeIterator<Item = Notification> + '_ {
        self.pending.drain(..)
    }

    pub(super) fn details<'a>(&'a self, notice: &'a Notification) -> (&'a str, AlertTarget) {
        if let Some(source) = notice.source {
            let key = AlertKey {
                kind: notice.kind,
                source,
            };
            if let Some(active) = self
                .active
                .get(&key)
                .filter(|active| active.started == notice.tick)
            {
                return (&active.text, active.target);
            }
        }
        (&notice.text, notice.target)
    }

    #[cfg(test)]
    pub(super) fn is_clear(&self) -> bool {
        self.pending.is_empty()
            && self.last_batch_seq.is_none()
            && self.fire_cursor.is_none()
            && self.unserved_fires.is_none()
            && self.blocked_clearance.is_none()
            && self.garbage.events.is_none()
            && self.health.observed_revision.is_none()
            && self.health.full_clinics.is_empty()
            && self.health.notified_cases.is_empty()
            && self.last_milestone.is_none()
            && self.last_sampled_tick.is_none()
            && self.active.is_empty()
            && self.operating_balance.is_none()
            && self.operating_losses == 0
            && self.stalled_samples == 0
    }

    fn emit(
        &mut self,
        kind: NotificationKind,
        tick: Tick,
        daytime: DayTime,
        source: Option<AlertSource>,
        target: AlertTarget,
        text: String,
    ) {
        push_bounded(
            &mut self.pending,
            Notification {
                kind,
                severity: kind.severity(),
                tick,
                daytime,
                source,
                target,
                text,
            },
        );
    }

    fn observe_rejections(&mut self, sim: &Simulation, now: SampleTime) {
        let outcomes = sim.read::<CommandOutcomes>();
        self.record_rejections(
            outcomes.batch_seq(),
            outcomes.last.iter().copied(),
            now,
            sim.population_scale(),
        );
    }

    pub(super) fn observe_applied(
        &mut self,
        sim: &Simulation,
        sequence: u64,
        rejections: &[(usize, &'static str, Rejection)],
    ) {
        let now = SampleTime {
            elapsed: elapsed_tick(sim),
            calendar: *sim.read::<GameTime>(),
        };
        self.record_rejections(
            sequence,
            rejections.iter().map(|&(_, label, reason)| (label, reason)),
            now,
            sim.population_scale(),
        );
    }

    fn record_rejections(
        &mut self,
        sequence: u64,
        reasons: impl IntoIterator<Item = (&'static str, Rejection)>,
        now: SampleTime,
        scale: PopulationScale,
    ) {
        if self.last_batch_seq.replace(sequence) == Some(sequence) {
            return;
        }
        for (command, reason) in reasons {
            let message = match reason {
                Rejection::Locked { milestone } => milestone_population(milestone)
                    .map(|n| format!("Unlocks at {} citizens", scale.persons(n as usize)).into())
                    .unwrap_or_else(|| command_message(command, reason)),
                _ => command_message(command, reason),
            };
            self.emit(
                NotificationKind::CommandRejected,
                now.elapsed,
                now.calendar.daytime,
                None,
                AlertTarget::CityWide,
                format!("{}: {}", command_label(command), message),
            );
        }
    }

    fn observe_fires(&mut self, sim: &Simulation, now: SampleTime) {
        let fires = sim.read::<Fires>();
        let latest = fires.events.back().map_or(0, |event| event.seq);
        if let Some(previous) = self.fire_cursor.replace(latest) {
            if latest <= previous {
                return;
            }
            for event in fires.events_since(previous) {
                let (kind, text) = match event.kind {
                    FireEventKind::Ignited => (NotificationKind::Fire, "A building caught fire"),
                    FireEventKind::Collapsed => (
                        NotificationKind::FireCollapse,
                        "A building collapsed after a fire",
                    ),
                    FireEventKind::Extinguished => continue,
                };
                self.emit(
                    kind,
                    event.tick,
                    now.daytime_at(event.tick),
                    None,
                    AlertTarget::Building(event.building),
                    text.into(),
                );
            }
        }
    }

    fn condition(
        &mut self,
        kind: NotificationKind,
        source: AlertSource,
        now: SampleTime,
        target: AlertTarget,
        live_text: String,
        history_text: impl FnOnce() -> String,
    ) {
        let key = AlertKey { kind, source };
        if let Some(active) = self.active.get_mut(&key) {
            active.last_seen = now.elapsed;
            active.target = target;
            active.text = live_text;
            return;
        }
        self.active.insert(
            key,
            ActiveAlert {
                started: now.elapsed,
                last_seen: now.elapsed,
                target,
                text: live_text,
            },
        );
        self.emit(
            kind,
            now.elapsed,
            now.calendar.daytime,
            Some(source),
            target,
            history_text(),
        );
    }

    fn observe_unserved_fires(&mut self, sim: &Simulation, now: SampleTime) {
        use simulation::souls::events::ServiceIncidents;
        const RESPONSE_WINDOW: u64 = 25 * prototypes::TICKS_PER_MINUTE;
        let incidents = sim.read::<ServiceIncidents>();
        let fleet = sim.read::<simulation::souls::service_dispatch::FireFleet>();
        let overdue: BTreeMap<_, _> = incidents.active()
            .filter(|incident| now.elapsed.0.saturating_sub(incident.alarm_tick.0) >= RESPONSE_WINDOW
                && fleet.response(incident.site, incident.id).is_none_or(|response| !response.arrived))
            .map(|incident| (incident.id, incident.site))
            .collect();
        let Some(previous) = self.unserved_fires.replace(overdue.keys().copied().collect()) else {
            return;
        };
        let mut newly_overdue = overdue.into_iter()
            .filter(|(id, _)| !previous.contains(id))
            .map(|(_, site)| site);
        let Some(site) = newly_overdue.next() else {
            return;
        };
        let others = newly_overdue.count();
        let (target, text) = if others == 0 {
            (AlertTarget::Building(site), "Fire awaiting response for at least 25 min".into())
        } else {
            (AlertTarget::CityWide, format!("{} fires awaiting response for at least 25 min", others + 1))
        };
        self.emit(NotificationKind::FireUnserved, now.elapsed, now.calendar.daytime, None, target, text);
    }

    fn observe_clearance(&mut self, sim: &Simulation, now: SampleTime) {
        use simulation::souls::demolition::SiteRemnants;
        let blocked = sim.read::<SiteRemnants>().blocked_jobs().collect();
        let Some(previous) = self.blocked_clearance.replace(blocked) else {
            return;
        };
        let mut changed = self.blocked_clearance.as_ref().unwrap().difference(&previous);
        let Some(&first) = changed.next() else {
            return;
        };
        let others = changed.count();
        let (target, text) = if others == 0 {
            (AlertTarget::Building(first), "Paid work is complete. The site is blocked.".into())
        } else {
            (AlertTarget::CityWide, format!("{} paid clearance jobs are blocked", others + 1))
        };
        self.emit(NotificationKind::ClearanceBlocked, now.elapsed, now.calendar.daytime, None, target, text);
    }

    fn sample(&mut self, sim: &Simulation, now: SampleTime) {
        use AlertSource::CityWide;
        use NotificationKind::*;

        let treasury = sim.read::<Government>().money;
        if treasury < Money::ZERO {
            self.condition(
                NegativeBudget,
                CityWide,
                now,
                AlertTarget::CityWide,
                format!("The treasury balance is {treasury}"),
                || format!("The treasury balance fell to {treasury}"),
            );
        }
        let operating_balance = sim
            .read::<Budget>()
            .days()
            .values()
            .flat_map(|day| day.iter())
            .filter(|(category, _)| category.is_operating())
            .map(|(_, delta)| *delta)
            .sum::<i128>();
        if let Some(previous) = self.operating_balance.replace(operating_balance) {
            if operating_balance < previous {
                self.operating_losses = self.operating_losses.saturating_add(1);
            } else if operating_balance > previous {
                self.operating_losses = 0;
            }
        }
        if self.operating_losses >= 2 {
            self.condition(
                BudgetDeficit,
                CityWide,
                now,
                AlertTarget::CityWide,
                "Operating expenses have repeatedly exceeded income".into(),
                || "Operating expenses repeatedly exceeded income".into(),
            );
        }

        let humans = &sim.world().humans;
        let population = humans.len();
        let jobs = ItemID::new("job-opening");
        let unemployed = humans
            .values()
            .filter(|human| {
                human.work.is_none() && human.bought.0.get(&jobs).is_none_or(Vec::is_empty)
            })
            .count();
        if population >= MIN_DEMAND_POPULATION
            && unemployed * 100 >= population * UNEMPLOYMENT_PERCENT
        {
            let scale = sim.population_scale();
            let (unemployed, population) = (scale.persons(unemployed), scale.persons(population));
            self.condition(
                HighUnemployment,
                CityWide,
                now,
                AlertTarget::CityWide,
                format!("{unemployed} of {population} citizens are unemployed"),
                || format!("{unemployed} of {population} citizens were unemployed"),
            );
        }
        let demand = sim.read::<ZoneDemand>();
        let stalled = population >= MIN_DEMAND_POPULATION
            && [
                ZoneKind::Residential,
                ZoneKind::Commercial,
                ZoneKind::Industrial,
                ZoneKind::Office,
            ]
            .into_iter()
            .all(|zone| demand.values.get(&zone).is_some_and(|&value| value <= 0.0));
        self.stalled_samples = if stalled {
            self.stalled_samples.saturating_add(1)
        } else {
            0
        };
        if self.stalled_samples >= 2 {
            self.condition(
                StalledDemand,
                CityWide,
                now,
                AlertTarget::CityWide,
                "Demand has stalled across all zone types".into(),
                || "Demand stalled across all zone types".into(),
            );
        }

        self.sample_imports(sim, now);

        for line in sim
            .read::<Transit>()
            .lines
            .values()
            .filter(|line| line.suspended)
        {
            self.condition(
                SuspendedLine,
                AlertSource::Line(line.id),
                now,
                AlertTarget::Line(line.id),
                format!(
                    "Transit line {} is suspended",
                    line.id.data().as_ffi() as u32
                ),
                || {
                    format!(
                        "Transit line {} suspended service",
                        line.id.data().as_ffi() as u32
                    )
                },
            );
        }
        self.sample_networks(sim, now);
    }

    /// Imports come by train and station truck. Businesses that cannot get
    /// them, or wait too long, need a station or local industry.
    fn sample_imports(&mut self, sim: &Simulation, now: SampleTime) {
        use NotificationKind::*;

        let problems = sim.read::<CargoBook>().import_problems(now.elapsed.0);
        let businesses = |count: usize| {
            if count == 1 {
                ("1 business".to_owned(), "is", "was")
            } else {
                (format!("{count} businesses"), "are", "were")
            }
        };
        if let Some(&first) = problems.no_route.first() {
            let (who, is, was) = businesses(problems.no_route.len());
            let tail = "no freight station with trains reaches them by road. \
                        Connect a station or zone industry nearby";
            self.condition(
                NoImportRoute,
                AlertSource::CityWide,
                now,
                AlertTarget::Building(first),
                format!("{who} {is} short of inputs and {tail}"),
                || format!("{who} {was} short of inputs and {tail}"),
            );
        }
        if let Some(&first) = problems.slow.first() {
            let (who, _, _) = businesses(problems.slow.len());
            let hours = IMPORT_WAIT_WARNING / prototypes::TICKS_PER_HOUR;
            self.condition(
                ImportsLagging,
                AlertSource::CityWide,
                now,
                AlertTarget::Building(first),
                format!(
                    "{who} waited over {hours} h for imported goods. \
                     Zone industry to supply them locally"
                ),
                || {
                    format!(
                        "{who} waited over {hours} h for imported goods. \
                         Zone industry to supply them locally"
                    )
                },
            );
        }
    }

    fn sample_networks(&mut self, sim: &Simulation, now: SampleTime) {
        use NotificationKind::*;

        let map = sim.map();
        let power = sim.read::<ElectricityFlow>();
        let mut utilities = SiteUtilityReader::new(sim);
        let mut blackout = NetworkAlert::default();
        let mut water = NetworkAlert::default();
        let mut sewage = NetworkAlert::default();
        for network in map.electricity.networks() {
            let in_blackout = power.blackout(network.id);
            for &id in &network.buildings {
                if map.get(id).is_none_or(|building| building.is_orphaned()) {
                    continue;
                }
                if in_blackout {
                    blackout.add_affected(id);
                }
                if let Some(status) = utilities.status(id) {
                    water.record_status(id, status.water);
                    sewage.record_status(id, status.sewage);
                }
            }
        }
        for (kind, alert, issue) in [
            (Blackout, blackout, "power"),
            (NoWater, water, "water"),
            (NoSewage, sewage, "sewage service"),
        ] {
            // The graph ID is the lowest member and can change while an outage persists.
            let source = AlertSource::CityWide;
            if let Some(building) = alert.first {
                let count = alert.count;
                let (buildings, verb) = if count == 1 {
                    ("building", "lacks")
                } else {
                    ("buildings", "lack")
                };
                self.condition(
                    kind,
                    source,
                    now,
                    AlertTarget::Building(building),
                    format!("{count} {buildings} {verb} {issue}"),
                    || format!("{count} {buildings} lacked {issue}"),
                );
            } else if alert.awaiting_refresh {
                // Utility totals can lag a topology edit until the next utility pass.
                if let Some(active) = self.active.get_mut(&AlertKey { kind, source }) {
                    active.last_seen = now.elapsed;
                }
            }
        }
    }
}

fn command_label(command: &str) -> &'static str {
    match command {
        "Init" => "Create city",
        "MapRemoveIntersection" => "Demolish intersection",
        "MapRemoveRoad" => "Demolish road",
        "MapStartDemolition" => "Start demolition",
        "MapBuildHouse" => "Build house",
        "Terraform" => "Edit terrain",
        "EditWater" => "Edit water",
        "BuyTile" => "Buy land",
        "SendMessage" => "Send message",
        "SpawnRandomCars" => "Spawn cars",
        "AddTrain" | "SpawnTrain" => "Place train",
        "MapMakeConnection" | "MapMakeMultipleConnections" => "Build road or track",
        "MapUpdateIntersectionPolicy" | "MapSetJunctionRules" => "Edit intersection",
        "MapBuildSpecialBuilding" => "Place building",
        "MapLoadParis" | "MapLoadTestField" => "Load map",
        "UpdateZone" => "Resize building zone",
        "SetGameTime" => "Set game clock",
        "ZonePaint" => "Paint zoning",
        "SetTaxRate" => "Set tax rate",
        "TransitAddStop" => "Add bus stop",
        "TransitRemoveStop" => "Remove bus stop",
        "TransitCreateLine" => "Create bus line",
        "TransitEditLine" => "Edit bus line",
        "TransitRemoveLine" => "Remove bus line",
        "TransitSetVehicles" => "Set bus fleet size",
        "TransitSetFare" => "Set bus fare",
        "SetWarehousePolicy" => "Set warehouse policy",
        "SetWarehouseRestock" => "Set warehouse restock levels",
        "SetFreightTerminalPolicy" => "Set freight terminal policy",
        "MapRetrofitServiceAccess" => "Restore service access",
        "SetLotLayout" => "Change plot layout",
        "MapMakeWalkingPath" => "Build footpath",
        "MapPlaceParkingLot" => "Build parking lot",
        _ => "City action",
    }
}

/// What stops a surface parking lot, in the player's terms.
pub(crate) fn lot_fault_message(fault: simulation::map::building_parking::LotFault) -> &'static str {
    use simulation::map::building_parking::LotFault::*;
    match fault {
        Slope => "The ground is too steep or uneven here. Choose flatter land or a smaller lot",
        Water => "Part of the lot or its entrance road is under water",
        Frontage => {
            "The lot's front must follow a straight stretch of road. Move away from the bend or junction"
        }
        Entrance => {
            "Choose a vehicle entrance on the curb in front of the lot, on a straight stretch away from junctions"
        }
        EntrancesClose => "The two vehicle entrances are too close together",
        EntranceBlocked => {
            "This curb cannot take an entrance: it needs a straight lane with traffic on this side, away from junctions"
        }
        Gate => "The pedestrian gate must be a sidewalk or footpath beside the lot, with a clear way in",
        Aisle => "The driving aisles do not fit inside the paving. Add an entrance or shrink the lot",
        NoStalls => "No parking stall fits this layout",
        Junction => "The lot would overlap a junction",
        Road => "The lot would overlap a road",
    }
}

pub(crate) fn command_message(command: &str, reason: Rejection) -> std::borrow::Cow<'static, str> {
    use Rejection::*;
    if let Locked { milestone } = reason {
        return format!("Unlocks at milestone {milestone}").into();
    }
    let message = match (command, reason) {
        (_, Rejection::InvalidCommandEncoding) => {
            "This action contains invalid or oversized input."
        }
        ("MapPlaceParkingLot", InvalidBuilding) => {
            "This lot layout is not valid. Check its footprint and entrances."
        }
        (_, ServiceAccess(_)) => "The service needs a usable truck apron and road access",
        (_, ParkingLotSite(fault)) => lot_fault_message(fault),
        ("MapPlaceParkingLot", BusyConflict) => {
            "A vehicle or another parking entrance blocks this lot"
        }
        ("MapPlaceParkingLot", StaleRoadQuote | StaleRoadEdit) => {
            "The lot or its curb changed. Check the layout again."
        }
        ("MapPlaceParkingGarage", InvalidBuilding) => {
            "The selected curb needs a clear driveway and a dry, level footprint"
        }
        ("MapPlaceParkingGarage", BusyConflict) => {
            "A driveway or occupied curb bay blocks the entrance"
        }
        ("MapRemoveBuilding", BusyConflict) => {
            "Close parking and wait for the remaining cars to leave"
        }
        (_, Rejection::BuildingOverlap) => "Another building already occupies this site.",
        ("TransitAddStop", MissingReference | InvalidConnection) => {
            "Choose a driving lane beside a sidewalk and away from junctions"
        }
        ("TransitCreateLine" | "TransitEditLine", InvalidConnection) => {
            "The stops must form a drivable loop"
        }
        (_, MissingReference) => "Object no longer exists",
        ("MapMakeWalkingPath", InvalidConnection) => {
            "A footpath joins two different roads, paths or open ground. Keep clear of junctions and leave roads at a wide angle"
        }
        (_, InvalidConnection) => "Invalid connection",
        (_, InvalidRoadPattern) => "Choose a supported road lane pattern",
        (_, RoadWorkLimit) => "The road edit exceeds the work limit",
        (_, StaleRoadEdit | StaleRoadQuote) => {
            "The road or its quote changed. Preview the edit again."
        }
        (_, RoadTopologyUnavailable) => "This road topology change is unavailable in this session",
        ("MapMakeWalkingPath" | "MapMakeConnection" | "MapMakeMultipleConnections", ParkingLotAccess) => {
            "A surface parking lot uses this road. Join another road or an existing junction"
        }
        (_, ParkingEntranceTooClose) => {
            "A driveway or parking entrance is in the way. Move the junction clear of it"
        }
        (_, ParkingLotAccess) => "This edit would alter a surface parking lot's access",
        ("MapMakeWalkingPath" | "MapMakeConnection" | "MapMakeMultipleConnections", BusyConflict) => {
            "Cars are entering or leaving a driveway here. Try again in a moment"
        }
        (_, BusyConflict) => "Traffic or a service route still needs this movement",
        (_, LegacyBuildingRemoval) => "Get a demolition quote for this site",
        (_, StaleDemolitionQuote) => "The demolition quote changed. Review the site again.",
        (_, FireAccess(_)) => "The fire station needs a clear truck bay and a legal return loop",
        (_, StaleFireApronQuote) => "The apron quote changed. Review the frontage again.",
        (_, DemolitionWorkLimit) => "The clearance queue or the batch reached its work limit",
        (_, InvalidJunctionRules(JunctionRuleError::Signalized)) => {
            "Approach priorities require an unsignalized junction"
        }
        (_, InvalidJunctionRules(JunctionRuleError::RailConflict)) => {
            "Junction control requires clear separation from rail traffic"
        }
        (_, InvalidJunctionRules(_)) => "Choose an existing approach or directed vehicle turn",
        (_, InvalidBatchIndex) => "Invalid connection group",
        (_, InvalidBuilding) => "Building cannot be placed here",
        (_, InvalidZone) => "Zoning area is outside the map or too large",
        (_, UnsupportedDensity { .. }) => "Mixed Use requires Medium or High density",
        (_, MixedUseUnavailable) => "Mixed Use is unavailable in this city",
        (_, UnsupportedTax(_)) => "Mixed Use has no separate tax rate",
        (_, InvalidTaxRate) => "Tax rate is outside the allowed range",
        (_, InvalidTerraform) => "Terrain edit is outside the allowed range",
        (_, TooManyRandomCars) => "A command can spawn at most 1,000 random cars",
        (_, InvalidTrain) => "Train cannot be placed here",
        (_, CostOverflow) => "Construction cost is too large",
        (_, InsufficientFunds) => "Not enough money",
        (_, MutationFailed) => "The map change could not be applied",
        (_, TransitNotImplemented) => "Transit editing is unavailable",
        (_, UnexpectedInit) => "Init is available only when creating a world",
        (_, InvalidInitOptions) => "Invalid world options",
        (_, Locked { .. }) => "Locked by city progression",
        (_, InvalidWarehouse) => "Choose an active warehouse",
        (_, InvalidFreightTerminal) => "Choose an active freight terminal",
        (_, InvalidFreightPolicy) => "Freight limits are outside the allowed range",
        (_, StaleFreightPolicy) => "Freight settings changed. Apply the setting again.",
        (_, OccupiedTrack) => "A train already occupies this track",
        (_, WaterEditFailed) => "The water edit could not be applied",
        (_, WetFootprint) => "Choose a dry footprint",
        (_, TileLocked) => "Part of the zone is on locked land",
        (_, WaterConnection(error)) => return error.to_string().into(),
        (_, WaterWorkLimit) => "The batch exceeds the water work limit",
        (_, WaterConfigured) => "This map already has configured water",
        (_, WaterTerrainConflict) => "The terrain edit conflicts with water or nearby structures",
        (_, WaterServiceSite(site)) => return site.to_string().into(),
        (_, TileUnavailable) => "Land tile is unavailable",
        (_, TileAlreadyOwned) => "The city already owns this tile",
        (_, TileNotAdjacent) => "Choose a tile next to land the city owns",
        (_, LandSetup(_)) => "The tiled city could not be initialized",
        (_, LandDenied(denial)) => match denial {
            simulation::map::LandDenial::OutsideMap => "Construction extends outside the map",
            simulation::map::LandDenial::Unowned(tile) => {
                return format!("The city does not own tile ({}, {})", tile.x, tile.y).into();
            }
            simulation::map::LandDenial::ProtectedGateway => "The external corridor is protected",
            simulation::map::LandDenial::RequiresMutableAccess => "Choose an editable access road",
            simulation::map::LandDenial::ForbiddenOperation => {
                "This action is unavailable on a tiled map"
            }
            simulation::map::LandDenial::WorkLimit => "The edit exceeds the land work limit",
        },
    };
    message.into()
}

#[cfg(test)]
#[test]
fn p4_notification_history_evicts_oldest_and_clears() {
    let mut center = NotificationCenter::default();
    for tick in 0..=CAPACITY as u64 {
        center.push(Notification {
            kind: NotificationKind::Blackout,
            severity: Severity::Warning,
            tick: Tick(tick),
            daytime: GameTime::new(Tick(tick)).daytime,
            source: None,
            target: AlertTarget::CityWide,
            text: "Blackout".into(),
        });
    }
    let ticks: Vec<_> = center.iter().map(|item| item.tick.0).collect();
    assert_eq!(ticks, (1..=CAPACITY as u64).collect::<Vec<_>>());
    center.clear();
    assert_eq!(center.iter().len(), 0);
}

#[cfg(test)]
mod tests {
    use geom::vec2;
    use prototypes::GameTime;
    use scenarios::{
        builders::{fill_houses, grid_city},
        ScenarioCtx,
    };
    use simulation::map_dynamic::{electricity_flow_system, utility_flow_update};
    use simulation::world_command::WorldCommand;
    use simulation::SimulationOptions;

    use super::*;
    use crate::gui::overlays::SEVERE_UNTREATED_WINDOW;

    #[test]
    fn p9b_2c_loaded_severe_case_is_reported_once_across_a_detached_edit() {
        use crate::sim_thread::tests::apply_detached_map_batch;
        use simulation::health::{CaseOrigin, Conditions, Severity as CaseSeverity};
        use simulation::map::{LanePatternBuilder, MapProject};
        use simulation::souls::human::spawn_human;
        use simulation::world_command::WorldCommands;

        let (mut town, home) = city();
        let patient = spawn_human(&mut town.sim, home).unwrap();
        assert!(Conditions::register_case(
            &town.sim,
            patient,
            CaseSeverity::Severe,
            CaseOrigin::Illness { site: home },
        ));
        idle_ticks(&mut town.sim, SEVERE_UNTREATED_WINDOW);
        let snapshot = town
            .sim
            .encode_slot(simulation::SnapshotRevision::new(1))
            .unwrap();
        let loaded =
            Simulation::load_compressed_snapshot(&snapshot.into_snapshot_bytes(), usize::MAX)
                .unwrap();
        let notices = |sampler: &mut NotificationSampler| {
            sampler
                .drain()
                .filter(|notice| {
                    notice.kind == NotificationKind::SevereCaseUntreated
                        && notice.target == AlertTarget::Building(home)
                })
                .count()
        };
        let edit = || {
            WorldCommands::from(vec![WorldCommand::MapMakeConnection {
                from: MapProject::ground(geom::vec3(500.0, 500.0, 0.0)),
                to: MapProject::ground(geom::vec3(600.0, 500.0, 0.0)),
                inter: None,
                pat: LanePatternBuilder::default().build(),
            }])
        };
        let snapshot = loaded
            .encode_slot(simulation::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        for already_visible in [false, true] {
            let loaded = Simulation::load_compressed_snapshot(&snapshot, usize::MAX).unwrap();
            let mut sampler = NotificationSampler::default();
            sampler.track_garbage(&loaded);
            if already_visible {
                sampler.observe(&loaded);
                assert_eq!(notices(&mut sampler), 1);
            }
            let (view, applied) = apply_detached_map_batch(loaded, edit());
            assert_eq!(applied.accepted_indices, [0], "{:?}", applied.rejections);
            let published = view.try_read().unwrap();
            sampler.observe(&published);
            assert_eq!(notices(&mut sampler), usize::from(!already_visible));
            sampler.observe(&published);
            assert_eq!(notices(&mut sampler), 0);
        }
    }

    #[test]
    fn p9b_2c_severe_case_alerts_after_the_untreated_window_in_one_notice() {
        use simulation::health::{CaseOrigin, Conditions, Severity as CaseSeverity};
        use simulation::souls::human::spawn_human;

        let (mut town, home) = city();
        for _ in 0..2 {
            let patient = spawn_human(&mut town.sim, home).unwrap();
            assert!(Conditions::register_case(
                &town.sim,
                patient,
                CaseSeverity::Severe,
                CaseOrigin::Illness { site: home },
            ));
        }
        let mut sampler = NotificationSampler::default();
        let notices = |sampler: &mut NotificationSampler| {
            sampler
                .drain()
                .filter(|notice| notice.kind == NotificationKind::SevereCaseUntreated)
                .collect::<Vec<_>>()
        };
        sampler.observe(&town.sim);
        assert!(notices(&mut sampler).is_empty(), "alert fired at onset");
        let badged = |sim: &Simulation| {
            crate::gui::overlays::with_health_readout(sim, |health| !health.severe_at.is_empty())
        };
        assert!(!badged(&town.sim), "badge shown at onset");
        idle_ticks(&mut town.sim, SEVERE_UNTREATED_WINDOW - 100);
        sampler.observe(&town.sim);
        assert!(notices(&mut sampler).is_empty(), "alert fired before the window");
        idle_ticks(&mut town.sim, 200);
        sampler.observe(&town.sim);
        let merged = notices(&mut sampler);
        assert!(badged(&town.sim));
        assert_eq!(merged.len(), 1, "{merged:?}");
        assert_eq!(merged[0].target, AlertTarget::CityWide);
        assert!(merged[0].text.starts_with("2 "), "{}", merged[0].text);
        sampler.observe(&town.sim);
        assert!(notices(&mut sampler).is_empty());
    }

    #[test]
    fn p9b_2c_refilled_clinic_is_announced_once_per_episode() {
        let (_, clinic) = city();
        let full = BTreeSet::from([clinic]);
        let none = BTreeSet::new();
        let mut alerts = HealthAlerts::default();
        assert_eq!(alerts.announce_full(&full, Tick(0)), [clinic]);
        assert!(alerts.announce_full(&full, Tick(5)).is_empty());
        // A bed turns over and refills inside the cooldown.
        assert!(alerts.announce_full(&none, Tick(6)).is_empty());
        assert!(alerts.announce_full(&full, Tick(7)).is_empty());
        // Below capacity for a whole sampling interval ends the episode.
        assert!(alerts.announce_full(&none, Tick(8)).is_empty());
        assert!(alerts
            .announce_full(&none, Tick(8 + SAMPLE_INTERVAL))
            .is_empty());
        assert_eq!(
            alerts.announce_full(&full, Tick(9 + SAMPLE_INTERVAL)),
            [clinic]
        );
    }

    #[test]
    fn p9b_1d_missed_recovery_does_not_absorb_later_timeout() {
        use GarbageDepotEventKind::*;

        let (_, site) = city();
        let mut sampler = NotificationSampler::default();
        let now = SampleTime {
            elapsed: Tick(30),
            calendar: GameTime::new(Tick(30)),
        };
        let mut record = |episode, tick, kind| {
            sampler.record_garbage_event(
                GarbageDepotEvent {
                    site,
                    episode,
                    tick,
                    kind,
                },
                now,
            );
        };
        record(1, 10, Full);
        record(1, 11, UnloadTimeout);
        record(1, 12, Recovered);
        record(2, 14, Full);
        record(2, 29, UnloadTimeout);
        let alerts = sampler.drain().collect::<Vec<_>>();
        assert_eq!(alerts.len(), 2);
        assert!(alerts
            .iter()
            .all(|notice| notice.target == AlertTarget::Building(site)));
        assert_eq!((alerts[0].tick, alerts[1].tick), (Tick(10), Tick(14)));
    }

    #[test]
    fn p9b_1d_full_after_first_depot_batch_alerts() {
        use crate::gui::overlays::tests::{
            garbage_city_with_idle_depots, garbage_schedule, tick_to_garbage_phase,
        };
        use simulation::garbage::{seed_fixture_storage, ServiceTripPhase};
        use simulation::souls::development::{remove_site, RemovalCause};

        let (mut sim, depot, generator) = garbage_city_with_idle_depots(32);
        let mut schedule = garbage_schedule();
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Returning);
        {
            let fleet = sim.read::<GarbageFleet>();
            assert_eq!(fleet.depots().nth(32).unwrap().0, depot);
        }
        let mut sampler = NotificationSampler::default();
        sampler.observe(&sim);
        assert!(sampler
            .drain()
            .all(|notice| notice.kind != NotificationKind::GarbageDepotFull));
        seed_fixture_storage(&sim, depot, 200 * 256).unwrap();
        assert!(remove_site(&mut sim, generator, RemovalCause::Bulldoze));
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Unloading);
        sampler.observe(&sim);
        assert_eq!(
            sampler
                .drain()
                .filter(|notice| notice.kind == NotificationKind::GarbageDepotFull)
                .map(|notice| notice.target)
                .collect::<Vec<_>>(),
            [AlertTarget::Building(depot)]
        );
    }

    /// Advances the clock without running health, so a case stays waiting.
    fn idle_ticks(sim: &mut Simulation, ticks: u64) {
        let mut schedule = simulation::utils::scheduler::SeqSchedule::default();
        for _ in 0..ticks {
            sim.tick(&mut schedule, std::iter::empty());
        }
    }

    fn city() -> (ScenarioCtx, BuildingID) {
        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut test, vec2(150.0, 150.0), 2, 2, 160.0);
        let house = fill_houses(&mut test, 1)[0];
        test.run_ticks(1);
        (test, house)
    }

    #[test]
    fn p9b_1d_live_unload_timeout_shares_the_full_depot_alert() {
        use crate::gui::overlays::tests::{garbage_city, garbage_schedule, tick_to_garbage_phase};
        use simulation::garbage::{seed_fixture_storage, ServiceTripPhase, UNLOAD_TIMEOUT};
        use simulation::souls::development::{remove_site, RemovalCause};

        let (mut sim, depot, generator) = garbage_city();
        let mut schedule = garbage_schedule();
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Returning);
        let cargo = sim
            .read::<GarbageFleet>()
            .depot(depot)
            .unwrap()
            .vehicles()
            .find_map(|(_, _, trip)| Some(trip?.onboard_q8))
            .unwrap();
        let mut sampler = NotificationSampler::default();
        let alert_count = |sampler: &mut NotificationSampler| {
            sampler
                .drain()
                .filter(|notice| notice.kind == NotificationKind::GarbageDepotFull)
                .count()
        };
        sampler.observe(&sim);
        assert_eq!(alert_count(&mut sampler), 0);
        seed_fixture_storage(&sim, depot, 200 * 256 - cargo / 2).unwrap();
        assert!(remove_site(&mut sim, generator, RemovalCause::Bulldoze));
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Unloading);
        sampler.observe(&sim);
        assert_eq!(alert_count(&mut sampler), 1);
        sampler.observe(&sim);
        assert_eq!(alert_count(&mut sampler), 0);

        let snapshot = sim
            .encode_slot(common::saveload::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let mut loaded = Simulation::load_compressed_snapshot(&snapshot, usize::MAX).unwrap();
        let mut loaded_sampler = NotificationSampler::default();
        loaded_sampler.observe(&loaded);
        assert_eq!(alert_count(&mut loaded_sampler), 0);

        for _ in 0..=UNLOAD_TIMEOUT {
            sim.tick(&mut schedule, []);
        }
        assert_eq!(
            sim.read::<GarbageFleet>()
                .depot(depot)
                .unwrap()
                .unload_timeouts,
            1
        );
        sampler.observe(&sim);
        assert_eq!(alert_count(&mut sampler), 0);
        let mut loaded_schedule = garbage_schedule();
        for _ in 0..=UNLOAD_TIMEOUT {
            loaded.tick(&mut loaded_schedule, []);
        }
        loaded_sampler.observe(&loaded);
        assert_eq!(
            alert_count(&mut loaded_sampler),
            1,
            "live timeout after opening a full depot"
        );
        loaded_sampler.observe(&loaded);
        assert_eq!(alert_count(&mut loaded_sampler), 0);
        let mut reopened_sampler = NotificationSampler::default();
        reopened_sampler.observe(&sim);
        assert_eq!(alert_count(&mut reopened_sampler), 0);
    }

    #[test]
    fn p9b_1d_loaded_full_depot_alerts_on_rejected_import() {
        assert_loaded_depot_alert_on_map_edit(false);
    }

    #[test]
    fn p9b_1d_loaded_full_depot_alerts_on_accepted_detached_map_edit() {
        assert_loaded_depot_alert_on_map_edit(true);
    }

    fn assert_loaded_depot_alert_on_map_edit(accepted: bool) {
        let (sim, depot, _) = full_depot_before_timeout();
        let snapshot = sim
            .encode_slot(common::saveload::SnapshotRevision::new(1))
            .unwrap()
            .into_snapshot_bytes();
        let loaded = Simulation::load_compressed_snapshot(&snapshot, usize::MAX).unwrap();
        let deadline = Tick(elapsed_tick(&loaded).0 + 1);
        let mut sampler = NotificationSampler::default();
        sampler.track_garbage(&loaded);
        sampler.observe(&loaded);
        assert!(garbage_notices(&mut sampler).is_empty());

        import_on_timeout(loaded, depot, &mut sampler, accepted);

        let notices = garbage_notices(&mut sampler);
        assert_eq!(notices.len(), 1, "the import tick must report one timeout");
        assert_eq!(notices[0].tick, deadline);
        assert_eq!(notices[0].target, AlertTarget::Building(depot));
        assert!(notices[0].text.contains("ran out of time"));
    }

    #[test]
    fn p9b_1d_import_preserves_undelivered_depot_events() {
        let (sim, depot, mut sampler) = full_depot_before_timeout();
        import_on_timeout(sim, depot, &mut sampler, false);

        let notices = garbage_notices(&mut sampler);
        assert_eq!(
            notices.len(),
            1,
            "queued onset must precede the import timeout"
        );
        assert_eq!(notices[0].target, AlertTarget::Building(depot));
        assert!(notices[0].text.contains("has no room"));
    }

    #[test]
    fn p9b_1d_import_does_not_repeat_a_delivered_depot_alert() {
        let (sim, depot, mut sampler) = full_depot_before_timeout();
        sampler.observe(&sim);
        assert_eq!(garbage_notices(&mut sampler).len(), 1);

        import_on_timeout(sim, depot, &mut sampler, false);

        assert!(garbage_notices(&mut sampler).is_empty());
    }

    fn garbage_notices(sampler: &mut NotificationSampler) -> Vec<Notification> {
        sampler
            .drain()
            .filter(|notice| notice.kind == NotificationKind::GarbageDepotFull)
            .collect()
    }

    fn full_depot_before_timeout() -> (Simulation, BuildingID, NotificationSampler) {
        use crate::gui::overlays::tests::{garbage_city, garbage_schedule, tick_to_garbage_phase};
        use simulation::garbage::{elapsed_ticks, seed_fixture_storage, ServiceTripPhase};
        use simulation::souls::development::{remove_site, RemovalCause};

        let (mut sim, depot, generator) = garbage_city();
        let mut schedule = garbage_schedule();
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Returning);
        let mut sampler = NotificationSampler::default();
        sampler.track_garbage(&sim);
        seed_fixture_storage(&sim, depot, 200 * 256).unwrap();
        assert!(remove_site(&mut sim, generator, RemovalCause::Bulldoze));
        tick_to_garbage_phase(&mut sim, &mut schedule, depot, ServiceTripPhase::Unloading);
        let deadline = sim
            .read::<GarbageFleet>()
            .depot(depot)
            .unwrap()
            .vehicles()
            .find_map(|(_, _, trip)| trip?.unload_deadline())
            .unwrap();
        for _ in elapsed_ticks(&sim) + 1..deadline {
            sim.tick(&mut schedule, []);
        }
        let fleet = sim.read::<GarbageFleet>();
        assert!(fleet.is_depot_full(depot));
        assert_eq!(fleet.depot(depot).unwrap().unload_timeouts, 0);
        drop(fleet);
        (sim, depot, sampler)
    }

    fn import_on_timeout(
        sim: Simulation,
        depot: BuildingID,
        sampler: &mut NotificationSampler,
        accepted: bool,
    ) {
        use crate::sim_thread::{tests, ReplyKind, Request, SimThread};
        use simulation::map::{LanePatternBuilder, MapProject};
        use simulation::world_command::WorldCommands;

        let tick = elapsed_tick(&sim);
        let (view, applied) = if accepted {
            let edit = WorldCommand::MapMakeConnection {
                from: MapProject::ground(geom::vec3(500.0, 500.0, 0.0)),
                to: MapProject::ground(geom::vec3(600.0, 500.0, 0.0)),
                inter: None,
                pat: LanePatternBuilder::default().build(),
            };
            tests::apply_detached_map_batch(sim, WorldCommands::from(vec![edit]))
        } else {
            let mut driver = SimThread::start(sim, Simulation::schedule(), 9, None);
            let commands = WorldCommands::from(vec![WorldCommand::MapLoadTestField {
                pos: vec2(800.0, 800.0),
                size: 28,
                spacing: 28.0,
            }]);
            assert!(driver.submit(Request::Batch(commands)).is_ok());
            let ReplyKind::Applied(applied) = tests::receive(&mut driver).kind else {
                panic!("expected the detached import acknowledgement");
            };
            (driver.view(), applied)
        };
        assert!(applied.advanced);
        if accepted {
            assert_eq!(applied.accepted_indices, [0], "{:?}", applied.rejections);
        } else {
            assert_eq!(
                applied.rejections,
                [(0, "MapLoadTestField", Rejection::RoadTopologyUnavailable)]
            );
        }

        let sim = view.try_read().unwrap();
        assert!(view.take_replaced());
        assert_eq!(elapsed_tick(&sim).0, tick.0 + 1);
        let fleet = sim.read::<GarbageFleet>();
        assert_eq!(fleet.depot(depot).unwrap().unload_timeouts, 1);
        drop(fleet);
        sampler.observe(&sim);
        sampler.observe(&sim);
    }

    #[test]
    fn p4g_equal_rejected_batches_alert_once_each() {
        let (mut test, _) = city();
        let mut sampler = NotificationSampler::default();
        let mut center = NotificationCenter::default();
        let rejected = [WorldCommand::MapBuildHouse(Default::default())];
        sampler.observe(&test.sim);
        for _ in 0..2 {
            test.sim.apply_commands(&rejected);
            sampler.observe(&test.sim);
            sampler.observe(&test.sim);
        }
        for notice in sampler.drain() {
            center.push(notice);
        }
        let rejections = center
            .iter()
            .filter(|item| item.kind == NotificationKind::CommandRejected)
            .collect::<Vec<_>>();
        assert_eq!(rejections.len(), 2);
        assert_eq!(rejections[0].text, rejections[1].text);
    }

    #[test]
    fn p4g_first_observation_reports_the_first_rejected_batch() {
        let mut test = ScenarioCtx::new(SimulationOptions {
            terrain_size: 1,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        test.sim
            .apply_commands(&[WorldCommand::MapBuildHouse(Default::default())]);
        let mut sampler = NotificationSampler::default();
        sampler.observe(&test.sim);
        sampler.observe(&test.sim);
        let notices = sampler.drain().collect::<Vec<_>>();
        assert_eq!(notices.len(), 1);
        assert_eq!(notices[0].kind, NotificationKind::CommandRejected);
        assert_eq!(
            notices[0].text,
            "Build house: Object no longer exists"
        );
    }

    #[test]
    fn s5c_warehouse_policy_has_a_command_label() {
        assert_eq!(command_label("SetWarehousePolicy"), "Set warehouse policy");
    }

    #[test]
    fn zone2_lot_layout_has_a_command_label() {
        assert_eq!(command_label("SetLotLayout"), "Change plot layout");
    }

    #[test]
    fn af1_sustained_water_alert_refreshes_its_count_without_a_second_toast() {
        let (mut test, _) = city();
        let mut sampler = NotificationSampler::default();
        let mut center = NotificationCenter::default();
        let mut sample = |test: &mut ScenarioCtx, tick| {
            *test.sim.write::<GameTime>() = GameTime::new(Tick(tick));
            let (world, resources) = test.sim.unrestricted_world_res().unwrap();
            electricity_flow_system(world, resources);
            utility_flow_update(&mut test.sim);
            sampler.observe(&test.sim);
            let notices = sampler.drain().collect::<Vec<_>>();
            let toasts = notices
                .iter()
                .filter(|n| n.kind == NotificationKind::NoWater)
                .count();
            for notice in notices {
                center.push(notice);
            }
            let notice = center
                .iter()
                .find(|n| n.kind == NotificationKind::NoWater)
                .unwrap();
            let (text, target) = sampler.details(notice);
            assert!(matches!(target, AlertTarget::Building(_)));
            assert_eq!(
                notice.daytime,
                GameTime::new(Tick(SAMPLE_INTERVAL + 1)).daytime
            );
            (toasts, text.to_owned())
        };
        assert_eq!(
            sample(&mut test, SAMPLE_INTERVAL + 1),
            (1, "1 building lacks water".into())
        );
        fill_houses(&mut test, 1);
        assert_eq!(
            sample(&mut test, 2 * SAMPLE_INTERVAL + 1),
            (0, "2 buildings lack water".into())
        );
    }

    #[test]
    fn p4g_removing_building_3v1_preserves_sustained_network_alerts() {
        let (mut test, first_house) = city();
        let other_house = fill_houses(&mut test, 1)[0];
        assert_eq!(first_house.data().as_ffi(), (1 << 32) | 3);
        let network = test.sim.map().electricity.net_id(first_house).unwrap();
        assert_eq!(
            test.sim.map().electricity.net_id(other_house),
            Some(network)
        );

        let sample = |test: &mut ScenarioCtx, sampler: &mut NotificationSampler, tick| {
            *test.sim.write::<GameTime>() = GameTime::new(Tick(tick));
            let (world, resources) = test.sim.unrestricted_world_res().unwrap();
            electricity_flow_system(world, resources);
            utility_flow_update(&mut test.sim);
            let status = test
                .sim
                .read::<simulation::map_dynamic::UtilityFlow>()
                .status(&test.sim.map(), &test.sim.read::<Residences>(), other_house)
                .unwrap();
            assert_eq!(status.water, UtilityStatus::Shortage);
            assert_eq!(status.sewage, UtilityStatus::Shortage);
            assert_eq!(status.totals.unwrap().sewage_demand, 0.0);
            sampler.observe(&test.sim);
            sampler
                .drain()
                .filter_map(|notice| match notice.kind {
                    NotificationKind::Blackout
                    | NotificationKind::NoWater
                    | NotificationKind::NoSewage => Some(notice.kind),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        let mut sampler = NotificationSampler::default();
        let first = sample(&mut test, &mut sampler, SAMPLE_INTERVAL + 1);
        let quote = simulation::souls::demolition::demolition_quote(&test.sim, first_house).unwrap().quote;
        test.sim.apply_commands([&WorldCommand::MapStartDemolition { site: first_house, quote }]);
        assert_ne!(
            test.sim.map().electricity.net_id(other_house),
            Some(network)
        );
        assert!(sample(&mut test, &mut sampler, 2 * SAMPLE_INTERVAL + 1).is_empty());
        assert_eq!(
            first,
            [
                NotificationKind::Blackout,
                NotificationKind::NoWater,
                NotificationKind::NoSewage,
            ]
        );
    }

    #[test]
    fn imports_a_short_business_without_an_import_route_alerts_the_advisor() {
        let (mut test, _) = city();
        // The startup terminal has no train, so nothing can be imported.
        scenarios::builders::place_company(&mut test, "bakery", vec2(230.0, 150.0))
            .expect("bakery site");
        test.run_ticks(prototypes::TICKS_PER_MINUTE);
        let mut sampler = NotificationSampler::default();
        sampler.observe(&test.sim);
        let alerts: Vec<_> = sampler
            .drain()
            .filter(|notice| notice.kind == NotificationKind::NoImportRoute)
            .collect();
        assert_eq!(alerts.len(), 1);
        assert!(matches!(alerts[0].target, AlertTarget::Building(_)));
        assert!(
            alerts[0].text.contains("zone industry"),
            "{}",
            alerts[0].text
        );
    }

    #[test]
    fn p9_fire_alarms_from_a_loaded_city_do_not_replay() {
        let (mut test, house) = city();
        assert!(simulation::souls::events::offer_fixture_fire(&test.sim, house));
        simulation::souls::events::events_update(&mut test.sim);
        let mut sampler = NotificationSampler::default();
        sampler.observe(&test.sim);
        sampler.observe(&test.sim);
        assert_eq!(sampler.drain().filter(|notice| notice.kind == NotificationKind::Fire).count(), 0);
    }

    #[test]
    fn p9_overdue_fire_alerts_once() {
        let (mut test, site) = city();
        let mut sampler = NotificationSampler::default();
        sampler.observe(&test.sim);
        assert!(simulation::souls::events::offer_fixture_fire(&test.sim, site));
        simulation::souls::events::events_update(&mut test.sim);
        let start = test.sim.get_tick();
        for (minutes, expected) in [(14, 0), (25, 1), (36, 0)] {
            test.sim.write::<GameTime>().tick.0 = start + minutes * prototypes::TICKS_PER_MINUTE;
            sampler.observe(&test.sim);
            assert_eq!(
                sampler.drain().filter(|notice| notice.kind == NotificationKind::FireUnserved).count(),
                expected
            );
        }
    }

    #[test]
    fn p4g_pending_hires_are_excluded_from_unemployment_alerts() {
        use simulation::economy::{Trade, TradeTarget};
        use simulation::souls::human::spawn_human;
        use simulation::SoulID;

        let (mut test, _) = city();
        let houses = fill_houses(&mut test, MIN_DEMAND_POPULATION);
        assert_eq!(houses.len(), MIN_DEMAND_POPULATION);
        let jobs = ItemID::new("job-opening");
        for house in houses {
            let id = spawn_human(&mut test.sim, house).unwrap();
            let target = TradeTarget(SoulID::Human(id));
            let human = test.sim.world_mut_unchecked().humans.get_mut(id).unwrap();
            human.bought.0.insert(
                jobs,
                vec![Trade {
                    buyer: target,
                    seller: target,
                    qty: 1,
                    kind: jobs,
                    money_delta: Money::ZERO,
                }],
            );
        }
        let mut sampler = NotificationSampler::default();
        sampler.observe(&test.sim);
        assert!(!sampler
            .drain()
            .any(|notice| notice.kind == NotificationKind::HighUnemployment));
    }

    #[test]
    fn p4g_sustained_blackout_alerts_once_and_recovery_rearms_it() {
        let (test, house) = city();
        let mut sampler = NotificationSampler::default();
        let blackout = {
            let mut flow = test.sim.write::<ElectricityFlow>();
            std::mem::take(&mut *flow)
        };
        let network = test.sim.map().electricity.net_id(house).unwrap();
        assert!(blackout.blackout(network));
        let count = |sampler: &mut NotificationSampler| {
            sampler
                .drain()
                .filter(|item| item.kind == NotificationKind::Blackout)
                .count()
        };
        let elapsed = test.sim.get_tick();
        let sample_at = |sampler: &mut NotificationSampler, offset| {
            *test.sim.write::<GameTime>() = GameTime::new(Tick(elapsed + offset));
            sampler.observe(&test.sim);
        };
        sample_at(&mut sampler, 0);
        assert_eq!(count(&mut sampler), 0);
        *test.sim.write::<ElectricityFlow>() = blackout;
        sample_at(&mut sampler, SAMPLE_INTERVAL - 1);
        assert_eq!(count(&mut sampler), 0);
        sample_at(&mut sampler, SAMPLE_INTERVAL + 7);
        assert_eq!(count(&mut sampler), 1);
        sample_at(&mut sampler, 2 * SAMPLE_INTERVAL + 7);
        assert_eq!(count(&mut sampler), 0);
        let blackout = std::mem::take(&mut *test.sim.write::<ElectricityFlow>());
        sample_at(&mut sampler, 3 * SAMPLE_INTERVAL + 7);
        assert_eq!(count(&mut sampler), 0);
        assert!(!sampler
            .active
            .keys()
            .any(|key| key.kind == NotificationKind::Blackout));
        *test.sim.write::<ElectricityFlow>() = blackout;
        sample_at(&mut sampler, 4 * SAMPLE_INTERVAL + 7);
        assert_eq!(count(&mut sampler), 1);
    }

    #[test]
    fn p4g_world_swap_clears_published_and_pending_notifications() {
        use common::saveload::SlotId;
        use geom::{Camera, Vec3};

        use crate::gui::hud::ToastState;
        use crate::rendering::OrbitCamera;
        use crate::session::{apply_world_replacement, WorldReplacement};
        use crate::uiworld::UiWorld;

        crate::init::init();
        let (mut test, house) = city();
        let (replacement, new_house) = city();
        assert_eq!(house, new_house);
        let mut uiw = UiWorld::with_defaults();
        let mut camera = Camera::new(Vec3::ZERO, 1280.0, 720.0);
        camera.update();
        uiw.insert(camera);
        uiw.insert(OrbitCamera::from_camera(camera));
        uiw.write::<ToastState>().track_test_world(&test.sim);
        uiw.write::<NotificationCenter>().push(Notification {
            kind: NotificationKind::Blackout,
            severity: Severity::Error,
            tick: Tick(1),
            daytime: GameTime::new(Tick(1)).daytime,
            source: None,
            target: AlertTarget::Building(house),
            text: "An electrical network is in blackout".into(),
        });
        assert!(!uiw.read::<ToastState>().world_state_is_clear());
        apply_world_replacement(
            &uiw,
            &mut test.sim,
            &mut Simulation::schedule(),
            WorldReplacement::Snapshot(replacement.sim, SlotId::legacy()),
            |_| {},
        );
        assert_eq!(uiw.read::<NotificationCenter>().iter().len(), 0);
        assert!(uiw.read::<ToastState>().world_state_is_clear());
    }
}
