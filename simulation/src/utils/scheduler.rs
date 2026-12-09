use super::par::{self, Adaptive, KernelCtx, KernelRun, PoolCost};
use super::resources::Resources;
use crate::world::{CompanyEnt, HumanEnt, TrainEnt, VehicleEnt, WagonEnt};
use crate::{FreightStationEnt, ParCommandBuffer, Simulation, World};
use common::history::History;
use ordered_float::OrderedFloat;
use rayon::{ThreadPool, ThreadPoolBuildError, ThreadPoolBuilder};
use std::num::NonZeroUsize;
use std::time::Instant;

pub use super::par::{KernelStats, ParPolicy, ThreadSetting};

pub(crate) type KernelFn = fn(&mut World, &mut Resources, KernelCtx<'_>) -> KernelRun;

pub trait RunnableSystem: Send {
    fn run(&self, sim: &mut Simulation);
    fn name(&self) -> &'static str;
}

pub struct RunnableFn<F: Fn(&mut Simulation)> {
    pub f: F,
    pub name: &'static str,
}

impl<F: Fn(&mut Simulation) + Send> RunnableSystem for RunnableFn<F> {
    fn run(&self, sim: &mut Simulation) {
        (self.f)(sim)
    }

    fn name(&self) -> &'static str {
        self.name
    }
}

#[derive(Default)]
pub struct SeqSchedule {
    systems: Vec<ScheduledSystem>,
    pool: Option<ThreadPool>,
    policy: ParPolicy,
    /// Present exactly when there is a pool. Decides serial or pooled per
    /// kernel under `ParPolicy::Auto`, and learns from every run.
    adaptive: Option<Adaptive>,
}

enum Dispatch {
    Ordinary(Box<dyn RunnableSystem>),
    Kernel {
        name: &'static str,
        run: KernelFn,
        stats: KernelStats,
    },
}

impl Dispatch {
    fn name(&self) -> &'static str {
        match self {
            Self::Ordinary(system) => system.name(),
            Self::Kernel { name, .. } => name,
        }
    }
}

struct ScheduledSystem {
    dispatch: Dispatch,
    history: History,
}

impl SeqSchedule {
    pub fn add_system(&mut self, s: Box<dyn RunnableSystem>) -> &mut Self {
        self.systems.push(ScheduledSystem {
            dispatch: Dispatch::Ordinary(s),
            history: History::new(100),
        });
        self
    }

    /// Keep the selected stock phases in their original order for an authored workload.
    pub fn retain_systems(&mut self, mut keep: impl FnMut(&str) -> bool) {
        self.systems.retain(|system| keep(system.dispatch.name()));
    }

    pub(crate) fn add_kernel(&mut self, name: &'static str, run: KernelFn) {
        self.systems.push(ScheduledSystem {
            dispatch: Dispatch::Kernel {
                name,
                run,
                stats: KernelStats::default(),
            },
            history: History::new(100),
        });
    }

    pub fn policy(&self) -> ParPolicy {
        self.policy
    }

    /// Force kernels serial or parallel, or leave the choice to the controller.
    /// Results never depend on it; only the timing does.
    pub fn set_policy(&mut self, policy: ParPolicy) {
        self.policy = policy;
    }

    /// Simulation threads: the pool's workers plus the caller, which runs the
    /// first chunk of every pooled pass.
    pub fn workers(&self) -> NonZeroUsize {
        self.pool.as_ref().map_or(NonZeroUsize::MIN, |pool| {
            NonZeroUsize::new(pool.current_num_threads() + 1).unwrap()
        })
    }

    /// Change the pool at an owner boundary. A build error leaves the current
    /// configuration intact. The one-worker path runs on the caller's thread.
    pub fn set_workers(&mut self, workers: NonZeroUsize) -> Result<(), ThreadPoolBuildError> {
        self.set_workers_with_cost(workers, None)
    }

    fn set_workers_with_cost(
        &mut self,
        workers: NonZeroUsize,
        cost: Option<PoolCost>,
    ) -> Result<(), ThreadPoolBuildError> {
        if workers == self.workers() && (cost.is_none() || workers == NonZeroUsize::MIN) {
            return Ok(());
        }
        if workers == NonZeroUsize::MIN {
            self.pool = None;
            self.adaptive = None;
            return Ok(());
        }
        let pool = ThreadPoolBuilder::new()
            .num_threads(workers.get() - 1)
            .thread_name(|index| format!("sim-kernel-{index}"))
            .build()?;
        let cost = cost.unwrap_or_else(|| par::pool_cost(&pool, workers.get()));
        self.adaptive = Some(Adaptive::new(cost.dispatch_ns));
        self.pool = Some(pool);
        Ok(())
    }

    /// Apply `--threads` / `EGREGORIA_SIM_THREADS`. `Auto` calibrates once,
    /// within about 50 ms, and keeps the result in memory only.
    pub fn use_threads(&mut self, setting: ThreadSetting) -> Result<(), ThreadPoolBuildError> {
        match setting {
            ThreadSetting::Fixed(workers) => self.set_workers(workers),
            ThreadSetting::Auto => {
                let cpus = std::thread::available_parallelism().map_or(1, NonZeroUsize::get);
                let max = cpus.saturating_sub(2).clamp(1, 8);
                let (workers, cost) = par::calibrate(max, std::time::Duration::from_millis(50));
                self.set_workers_with_cost(NonZeroUsize::new(workers).unwrap(), Some(cost))
            }
        }
    }

    /// Cumulative counts from this schedule, including configured serial runs.
    pub fn kernel_stats(&self) -> impl Iterator<Item = (&'static str, KernelStats)> + '_ {
        self.systems
            .iter()
            .filter_map(|system| match &system.dispatch {
                Dispatch::Kernel { name, stats, .. } => Some((*name, *stats)),
                Dispatch::Ordinary(_) => None,
            })
    }

    #[inline(never)]
    pub fn execute(&mut self, sim: &mut Simulation) {
        profiling::scope!("scheduler::execute");
        for system in &mut self.systems {
            let start = Instant::now();

            match &mut system.dispatch {
                Dispatch::Ordinary(sys) => sys.run(sim),
                Dispatch::Kernel { name, run, stats } => {
                    let (world, resources) = sim.world_res();
                    let pooled = match (&self.pool, self.policy) {
                        (None, _) | (_, ParPolicy::Never) => None,
                        (Some(pool), ParPolicy::Always) => Some(pool),
                        (Some(pool), ParPolicy::Auto) => self
                            .adaptive
                            .as_mut()
                            .is_some_and(|adaptive| adaptive.decide(name, world.humans.len()))
                            .then_some(pool),
                    };
                    let kernel = pooled.map_or(KernelCtx::Serial, KernelCtx::Pool);
                    let run = run(world, resources, kernel);
                    if let Some(adaptive) = &mut self.adaptive {
                        adaptive.observe(name, &run, start.elapsed().as_nanos() as u64);
                    }
                    stats.record(run);
                }
            }

            drain_commands(sim);

            let elapsed = start.elapsed();

            system.history.add_value(1000.0 * elapsed.as_secs_f32());
        }
    }

    #[cfg(test)]
    pub(crate) fn execute_observed(
        &self,
        sim: &mut Simulation,
        mut observe: impl FnMut(&'static str, &mut Simulation),
    ) {
        let kernel = match (&self.pool, self.policy) {
            (Some(pool), ParPolicy::Auto | ParPolicy::Always) => KernelCtx::Pool(pool),
            _ => KernelCtx::Serial,
        };
        for system in &self.systems {
            match &system.dispatch {
                Dispatch::Ordinary(sys) => sys.run(sim),
                Dispatch::Kernel { run, .. } => {
                    let (world, resources) = sim.world_res();
                    run(world, resources, kernel);
                }
            }
            drain_commands(sim);
            observe(system.dispatch.name(), sim);
        }
    }

    pub fn times(&self) -> Vec<(String, f32)> {
        let mut times = self
            .systems
            .iter()
            .map(|s| (s.dispatch.name().to_string(), s.history.avg()))
            .collect::<Vec<_>>();
        times.sort_unstable_by_key(|(_, t)| OrderedFloat(-*t));
        times
    }

    /// Return each system's latest execution time in milliseconds, in schedule order.
    pub fn latest_samples(&self) -> impl Iterator<Item = (&'static str, f32)> + '_ {
        self.systems
            .iter()
            .filter(|system| system.history.start_value != 0)
            .map(|system| {
                (
                    system.dispatch.name(),
                    *system.history.values.last().unwrap(),
                )
            })
    }
}

pub(crate) fn drain_commands(sim: &mut Simulation) {
    // Each buffer must run on every pass, including those after a cascade.
    while ParCommandBuffer::<VehicleEnt>::apply(sim)
        | ParCommandBuffer::<HumanEnt>::apply(sim)
        | ParCommandBuffer::<TrainEnt>::apply(sim)
        | ParCommandBuffer::<WagonEnt>::apply(sim)
        | ParCommandBuffer::<FreightStationEnt>::apply(sim)
        | ParCommandBuffer::<CompanyEnt>::apply(sim)
    {}
}

#[cfg(test)]
mod tests {
    use super::{RunnableFn, SeqSchedule};
    use crate::map::LaneKind;
    use crate::map_dynamic::{
        itinerary_kernel, itinerary_update, reroute_batch_kernel, Itinerary,
    };
    use crate::utils::par::{KernelCtx, KernelRun};
    use crate::souls::human::spawn_human;
    use crate::tests::TestCtx;
    use crate::transportation::road::{vehicle_decision_kernel, vehicle_decision_system};
    use crate::transportation::{
        pedestrian_decision_kernel, pedestrian_decision_system, spawn_driving_vehicle,
        transport_grid_synchronize, VehicleKind,
    };
    use crate::utils::resources::Resources;
    use crate::{HumanEnt, Simulation, World};
    use common::saveload::{Bincode, Encoder};
    use geom::{vec2, vec3, Transform, Vec3};
    use std::num::NonZeroUsize;

    #[test]
    fn scale_t0_schedule_is_send() {
        fn assert_send<T: Send>() {}
        assert_send::<SeqSchedule>();
    }

    #[test]
    fn scale_l3_decision_phases_match_legacy_order_with_reused_slots() {
        const VEHICLES: u64 = 1_088;
        const ROUTES: u64 = 16;

        fn fixture() -> Simulation {
            let mut ctx = TestCtx::new_fast();
            ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
            let home = ctx.build_house_near(vec2(150.0, 150.0));
            let first = spawn_human(&mut ctx.g, home).unwrap();
            let template = Bincode::encode(&ctx.g.world.humans[first]).unwrap();
            let (lane, start) = {
                let map = ctx.g.map();
                let lane = map
                    .lanes()
                    .values()
                    .find(|lane| lane.kind == LaneKind::Driving)
                    .unwrap();
                (lane.id, lane.points.point_along(10.0))
            };
            for index in 0..VEHICLES {
                let pos = vec3(
                    100.0 + (index % 32) as f32 * 6.0,
                    200.0 + (index / 32) as f32 * 6.0,
                    0.0,
                );
                let mut human: HumanEnt = Bincode::decode(&template).unwrap();
                human.trans.pos = pos;
                human.it = Itinerary::simple(vec![pos + Vec3::X * 30.0]);
                ctx.g.world.insert(human);
                let vehicle =
                    spawn_driving_vehicle(&mut ctx.g, VehicleKind::Car, Transform::new(pos))
                        .unwrap();
                let vehicle = &mut ctx.g.world.vehicles[vehicle];
                vehicle.it = match index {
                    0 => {
                        vehicle.trans.pos = start;
                        Itinerary::wait_for_reroute_to_lane(lane, 100.0)
                    }
                    1..ROUTES => Itinerary::wait_for_reroute_to_lane(Default::default(), 0.0),
                    _ => Itinerary::simple(vec![pos + Vec3::X * 30.0]),
                };
            }
            ctx.g.world.humans.remove(first).unwrap();
            let mut human: HumanEnt = Bincode::decode(&template).unwrap();
            human.it = Itinerary::simple(vec![human.trans.pos + Vec3::Y]);
            assert_ne!(ctx.g.world.insert(human), first);
            ctx.g
        }

        let mut legacy = fixture();
        let mut expected = Vec::new();
        let systems: [(&str, fn(&mut World, &mut Resources)); 5] = [
            ("pedestrian", pedestrian_decision_system),
            ("grid", transport_grid_synchronize),
            ("vehicle", vehicle_decision_system),
            ("reroute", |world, resources| {
                reroute_batch_kernel(world, resources, KernelCtx::Serial);
            }),
            ("itinerary", itinerary_update),
        ];
        for (name, system) in systems {
            let (world, resources) = legacy.world_res();
            system(world, resources);
            expected.push((name, legacy.hashes()));
        }

        let mut parallel = fixture();
        let mut schedule = SeqSchedule::default();
        schedule.set_workers(NonZeroUsize::new(4).unwrap()).unwrap();
        schedule.set_policy(super::ParPolicy::Always);
        schedule.add_kernel("pedestrian", pedestrian_decision_kernel);
        schedule.add_system(Box::new(RunnableFn {
            name: "grid",
            f: |sim| {
                let (world, resources) = sim.world_res();
                transport_grid_synchronize(world, resources);
            },
        }));
        schedule.add_kernel("vehicle", vehicle_decision_kernel);
        schedule.add_kernel("reroute", reroute_batch_kernel);
        schedule.add_kernel("itinerary", itinerary_kernel);
        let mut expected = expected.into_iter();
        schedule.execute_observed(&mut parallel, |name, sim| {
            assert_eq!((name, sim.hashes()), expected.next().unwrap());
        });
        assert!(expected.next().is_none());
        schedule.execute(&mut fixture());
        for (name, stats) in schedule.kernel_stats() {
            if name == "itinerary" {
                // Movement shares sinks across users and stays serial.
                assert_eq!(stats.parallel_runs, 0, "{name}");
                continue;
            }
            assert_eq!(stats.parallel_runs, 1, "{name}");
            let items = match name {
                "reroute" => ROUTES,
                "pedestrian" => VEHICLES + 1,
                _ => VEHICLES,
            };
            assert_eq!(stats.parallel_items, items, "{name}");
            if name == "reroute" {
                assert_eq!(stats.driving_cache_primes, 1);
                eprintln!("driving cache prime: {} ns", stats.driving_cache_prime_ns);
            }
        }
    }

    #[test]
    fn scale_s6_auto_threads_calibrate_quickly_and_stay_serial_below_the_agent_floor() {
        use super::ThreadSetting;
        use std::time::Instant;

        let mut sim = TestCtx::new_fast().g;
        let mut schedule = Simulation::schedule();
        let start = Instant::now();
        schedule.use_threads(ThreadSetting::Auto).unwrap();
        let elapsed = start.elapsed();
        eprintln!(
            "auto calibration: {} workers in {elapsed:?}",
            schedule.workers()
        );
        // The budget is 50 ms; a loaded host may overrun it, a hang may not.
        assert!(elapsed.as_secs() < 2, "{elapsed:?}");
        for _ in 0..5 {
            sim.tick(&mut schedule, []);
        }
        let stats: Vec<_> = schedule.kernel_stats().collect();
        assert!(!stats.is_empty());
        for (name, stat) in stats {
            assert_eq!(stat.parallel_runs, 0, "{name}");
            assert_eq!(stat.serial_runs + stat.fallback_runs, 5, "{name}");
        }
    }

    #[test]
    fn scale_s6_batched_reroutes_match_serial_for_repeated_and_failing_endpoints() {
        fn fixture() -> Simulation {
            let mut ctx = TestCtx::new_fast();
            ctx.build_roads(&[vec3(70.0, 180.0, 0.0), vec3(470.0, 180.0, 0.0)]);
            let (lane, start) = {
                let map = ctx.g.map();
                let lane = map
                    .lanes()
                    .values()
                    .find(|lane| lane.kind == LaneKind::Driving)
                    .unwrap();
                (lane.id, lane.points.point_along(10.0))
            };
            for index in 0..24u32 {
                // Three vehicles share each start, so later ones meet the
                // failure an earlier one recorded.
                let pos = start + Vec3::X * (index / 3) as f32 * 7.0;
                let spawn = vec3(100.0 + (index % 12) as f32 * 6.0, 200.0 + (index / 12) as f32 * 6.0, 0.0);
                let vehicle = spawn_driving_vehicle(
                    &mut ctx.g,
                    VehicleKind::Car,
                    Transform::new(spawn),
                )
                .unwrap();
                let vehicle = &mut ctx.g.world.vehicles[vehicle];
                vehicle.trans.pos = pos;
                vehicle.it = if index % 2 == 0 {
                    Itinerary::wait_for_reroute_to_lane(lane, 100.0)
                } else {
                    Itinerary::wait_for_reroute_to_lane(Default::default(), 0.0)
                };
            }
            ctx.g
        }

        let mut serial = fixture();
        let mut batched = fixture();
        let pool = rayon::ThreadPoolBuilder::new().num_threads(3).build().unwrap();
        for tick in 0..3 {
            let (world, resources) = serial.world_res();
            itinerary_update(world, resources);
            let (world, resources) = batched.world_res();
            let run = reroute_batch_kernel(world, resources, KernelCtx::Pool(&pool));
            if tick == 0 {
                // Three vehicles share each start and two targets alternate:
                // 24 askers, at most 16 distinct searches.
                assert!(matches!(run, KernelRun::Parallel { items, .. } if (1..24).contains(&items)));
            }
            itinerary_update(world, resources);
            assert_eq!(serial.hashes(), batched.hashes(), "tick {tick}");
        }
    }
}
