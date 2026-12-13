//! P9B-0a1: nothing creates or keeps a reference to a closed site.
//!
//! A site is "closed but unswept" when its map record is `SiteRemnant` while the
//! rest of the simulation still names it. The fixtures reach that state by
//! flipping the map record alone (`Map::close_building`).
use super::TestCtx;
use crate::economy::TripPurpose;
use crate::map::{BuildingID, BuildingKind};
use crate::map_dynamic::{routing_changed_system, Destination, Router, RoutingStep};
use crate::souls::desire::{Work, WorkKind};
use crate::souls::human::{spawn_human, update_decision_system, HumanDecisionKind};
use crate::transportation::{spawn_parked_vehicle, Location, VehicleKind};
use crate::{HumanID, Simulation, VehicleID};
use common::saveload::{Bincode, Encoder};
use geom::{vec2, vec3};

struct Fixture {
    ctx: TestCtx,
    home: BuildingID,
    site: BuildingID,
    human: HumanID,
}

fn fixture() -> Fixture {
    let mut ctx = TestCtx::new();
    ctx.build_roads(&[
        vec3(75., 100., 0.),
        vec3(450., 100., 0.),
        vec3(450., 280., 0.),
        vec3(75., 280., 0.),
        vec3(75., 100., 0.),
    ]);
    ctx.set_residential_demand(1.0);
    let home = ctx.build_house_near(vec2(300., 120.));
    let site = ctx.build_house_near(vec2(190., 120.));
    let human = spawn_human(&mut ctx.g, home).unwrap();
    Fixture {
        ctx,
        home,
        site,
        human,
    }
}

impl Fixture {
    fn close(&mut self) {
        assert!(self.ctx.g.map_mut().close_building(self.site).is_some());
        assert!(!self.ctx.g.map().is_open_site(self.site));
    }

    fn close_home(&mut self) {
        assert!(self.ctx.g.map_mut().close_building(self.home).is_some());
    }

    /// The real closure path: map flip, remnant record and queued departures, with the
    /// settlement of references still pending. This is the state a save can contain.
    fn ruin(&mut self) {
        let cause = crate::souls::demolition::SiteRemnantCause::Decline;
        crate::souls::demolition::ruin_site(&mut self.ctx.g, self.site, cause).unwrap();
        // Saves are taken between ticks, after the command buffers have drained.
        crate::utils::scheduler::drain_commands(&mut self.ctx.g);
        assert!(!self.ctx.g.map().is_open_site(self.site));
    }

    fn human(&self) -> &crate::world::HumanEnt {
        &self.ctx.g.world.humans[self.human]
    }

    /// Run one decision pass for the human with `kind` as its current decision.
    fn decide(&mut self, kind: HumanDecisionKind) {
        self.ctx
            .g
            .world
            .edit_human(self.human, |human| human.decision.kind = kind);
        self.decision_pass();
    }

    fn decision_pass(&mut self) {
        self.ctx
            .g
            .world
            .edit_human(self.human, |human| human.decision.wait = 0);
        let (world, resources) = self.ctx.g.world_res();
        update_decision_system(world, resources);
    }

    /// One tick with the decision system kept quiet, so only the routers move.
    fn tick_routers(&mut self) {
        self.ctx
            .g
            .world
            .edit_human(self.human, |human| human.decision.wait = u8::MAX);
        self.ctx.tick_fast();
    }

    fn assert_clean(&self) {
        let router = &self.human().router;
        assert!(
            !router.references_building(self.site),
            "router still names the closed site: {}",
            describe(router)
        );
        assert!(router.target_dest.is_none(), "target_dest survived");
        assert!(
            router.trip_start.is_none() && router.trip_purpose == TripPurpose::Other,
            "the trip record outlived the trip"
        );
        assert!(!router.has_route_step(), "steps survived");
        assert!(
            !router.has_reserved_spot(|_| true),
            "parking reservation survived"
        );
        assert!(!self
            .human()
            .decision
            .kind
            .references_any_building(|id| id == self.site));
    }
}

fn describe(router: &Router) -> String {
    format!(
        "target {:?}, step {:?}",
        router.target_dest,
        router.cur_step()
    )
}

fn open_decisions(site: BuildingID) -> Vec<(&'static str, HumanDecisionKind)> {
    vec![
        ("GoTo", HumanDecisionKind::GoTo(Destination::Building(site))),
        ("GoHome", HumanDecisionKind::GoHome(site)),
        (
            "GoWork",
            HumanDecisionKind::GoWork {
                workplace: site,
                employer: None,
            },
        ),
        (
            "stacked GoTo",
            HumanDecisionKind::MultiStack(vec![HumanDecisionKind::GoTo(Destination::Building(
                site,
            ))]),
        ),
    ]
}

#[test]
fn p9b_open_site_follows_the_map_record() {
    let mut fx = fixture();
    assert!(fx.ctx.g.map().is_open_site(fx.site));
    assert!(fx.ctx.g.map().is_open_site(fx.home));
    fx.close();
    assert!(fx.ctx.g.map().get(fx.site).is_some(), "the record is kept");
    assert_eq!(
        fx.ctx.g.map().get(fx.site).unwrap().kind,
        BuildingKind::SiteRemnant
    );
    assert!(fx.ctx.g.map().is_open_site(fx.home));
    assert!(!fx.ctx.g.map().is_open_site(BuildingID::default()));
}

#[test]
fn p9b_go_to_open_refuses_a_closed_site_and_leaves_the_router_untouched() {
    let mut fx = fixture();
    fx.close();
    let mut router = Router::new(None);
    router.go_to_for(
        Destination::Outside(vec3(100., 100., 0.)),
        TripPurpose::Other,
    );
    let before = Bincode::encode(&router).unwrap();
    for purpose in [TripPurpose::Work, TripPurpose::Home, TripPurpose::Other] {
        let result = router.go_to_open(&fx.ctx.g.map(), Destination::Building(fx.site), purpose);
        assert!(result.is_err());
    }
    assert_eq!(Bincode::encode(&router).unwrap(), before);
    // An open building and an outside point are ordinary requests.
    let map = fx.ctx.g.map();
    assert_eq!(
        router.go_to_open(&map, Destination::Building(fx.home), TripPurpose::Other),
        Ok(false)
    );
    assert_eq!(router.target_dest, Some(Destination::Building(fx.home)));
}

#[test]
fn p9b_refuse_site_clears_both_fields_and_defers_the_rest() {
    let fx = fixture();
    let site = fx.site;
    let mut router = Router::new(None);
    router.set_test_route(
        Destination::Building(site),
        vec![
            RoutingStep::WalkTo(vec3(190., 100., 0.)),
            RoutingStep::GetInBuilding(site),
        ],
    );
    router.refuse_site(site);
    assert!(router.target_dest.is_none());
    assert!(router.last_error.is_none());
    assert!(
        router.needs_route_change(&Location::Outside),
        "cleanup is scheduled"
    );
    // Another destination is left alone.
    let mut other = Router::new(None);
    other.set_test_route(Destination::Building(fx.home), vec![]);
    other.refuse_site(site);
    assert_eq!(other.target_dest, Some(Destination::Building(fx.home)));
}

#[test]
fn p9b_each_decision_refuses_a_closed_site() {
    for index in 0..open_decisions(BuildingID::default()).len() {
        let mut fx = fixture();
        let (site, human) = (fx.site, fx.human);
        fx.ctx.g.world.edit_human(human, |h| {
            h.work = Some(Work::new(site, WorkKind::Worker, 0.0));
        });
        fx.close();
        let (name, kind) = open_decisions(site).into_iter().nth(index).unwrap();
        fx.decide(kind);
        assert!(
            fx.human().router.target_dest.is_none(),
            "{name} set a target for a closed site"
        );
        fx.assert_clean();
        // The loop does not stop at the decision: nothing downstream takes the site up again.
        for _ in 0..3 {
            fx.tick_routers();
            assert_ne!(fx.human().location, Location::Building(site), "{name}");
        }
        fx.assert_clean();
    }
}

#[test]
fn p9b_a_driver_does_not_deliver_to_a_closed_site() {
    let mut fx = fixture();
    let (home, site, human) = (fx.home, fx.site, fx.human);
    fx.ctx.g.world.edit_human(human, |h| {
        h.work = Some(Work::new(
            home,
            WorkKind::Driver {
                deliver_order: Some(site),
                truck: VehicleID::default(),
                load: None,
            },
            0.0,
        ));
    });
    fx.close();
    let stack = || {
        HumanDecisionKind::MultiStack(vec![
            HumanDecisionKind::DeliverAtBuilding(site),
            HumanDecisionKind::GoTo(Destination::Building(site)),
        ])
    };
    // The stack runs its last step first: the refused trip, then the delivery.
    fx.decide(stack());
    fx.decision_pass();
    let work = fx.human().work.as_ref().unwrap();
    assert!(
        matches!(
            work.kind,
            WorkKind::Driver {
                deliver_order: None,
                ..
            }
        ),
        "the closed delivery order is dropped"
    );
    fx.assert_clean();
}

#[test]
fn p9b_planner_refusal_clears_target_and_cur_dest() {
    let mut fx = fixture();
    let (site, human) = (fx.site, fx.human);
    fx.ctx.g.world.edit_human(human, |h| {
        h.router
            .go_to_for(Destination::Building(site), TripPurpose::Work);
    });
    fx.close();
    // The contract is "empty after one pass": one tick, no slack.
    fx.tick_routers();
    fx.assert_clean();
    assert!(
        fx.human().router.target_dest.is_none() && !fx.human().router.references_building(site)
    );
    // A second request for the same site is a new trip, not an arrival.
    let arrived = fx.ctx.g.world.edit_human(human, |h| {
        h.router
            .go_to_for(Destination::Building(site), TripPurpose::Other)
    });
    assert_eq!(
        arrived,
        Some(false),
        "a refused site was reported as reached"
    );
}

#[test]
fn p9b_direct_go_to_is_cleared_by_the_backstop_within_one_router_pass() {
    let mut fx = fixture();
    let (site, human) = (fx.site, fx.human);
    fx.close();
    fx.ctx.g.world.edit_human(human, |h| {
        h.router.go_to(Destination::Building(site));
    });
    fx.tick_routers();
    fx.assert_clean();
}

/// A human still inside a closed site asks for it again. The same-location shortcut used to
/// mark the destination as planned before the planner looked at the map, so a repeat request
/// was reported as an arrival.
#[test]
fn p9b_a_closed_site_is_not_reached_by_an_occupant_asking_again() {
    let mut fx = fixture();
    let (site, human) = (fx.site, fx.human);
    let door = fx.ctx.g.map().get(site).unwrap().door_pos;
    fx.ctx.g.world.edit_human(human, |h| {
        h.location = Location::Building(site);
        h.trans.pos = door;
    });
    fx.close();
    let first = fx
        .ctx
        .g
        .world
        .edit_human(human, |h| h.router.go_to(Destination::Building(site)));
    assert_eq!(first, Some(false));
    fx.tick_routers();
    fx.assert_clean();
    let again = fx
        .ctx
        .g
        .world
        .edit_human(human, |h| h.router.go_to(Destination::Building(site)));
    assert_eq!(again, Some(false), "a closed site was reported as reached");
    fx.tick_routers();
    fx.assert_clean();
    assert!(
        fx.human().router.target_dest.is_none() && !fx.human().router.references_building(site)
    );
}

#[test]
fn p9b_refusal_ends_the_trip_record() {
    let fx = fixture();
    let site = fx.site;
    let mut router = Router::new(None);
    router.set_test_route(Destination::Building(site), vec![]);
    router.trip_start = Some(prototypes::Tick(5));
    router.trip_purpose = TripPurpose::Work;
    router.refuse_site(site);
    assert!(
        router.trip_start.is_none(),
        "the trip clock outlived the trip"
    );
    assert_eq!(router.trip_purpose, TripPurpose::Other);
    assert!(router.trip_origin().is_none());
    // A refusal for another site leaves a running trip alone.
    let mut other = Router::new(None);
    other.set_test_route(Destination::Building(fx.home), vec![]);
    other.trip_start = Some(prototypes::Tick(5));
    other.trip_purpose = TripPurpose::Work;
    other.refuse_site(site);
    assert_eq!(other.trip_start, Some(prototypes::Tick(5)));
    assert_eq!(other.trip_purpose, TripPurpose::Work);
}

#[test]
fn p9b_an_arrival_recorded_before_closure_cannot_be_reported_again() {
    let mut fx = fixture();
    let (site, id) = (fx.site, fx.human);
    let door = fx.ctx.g.map().get(site).unwrap().door_pos;
    {
        let mut infos = fx.ctx.g.write::<crate::map_dynamic::BuildingInfos>();
        infos.get_out(fx.home, crate::SoulID::Human(id));
        infos.get_in(site, crate::SoulID::Human(id));
    }
    let dest = Destination::Building(site);
    fx.ctx.g.world.edit_human(id, |human| {
        human.location = Location::Building(site);
        human.trans.pos = door;
        human.router.go_to(dest);
    });
    let (world, resources) = fx.ctx.g.world_res();
    routing_changed_system(world, resources);
    assert_eq!(
        fx.ctx
            .g
            .world
            .edit_human(id, |human| human.router.go_to(dest)),
        Some(true)
    );
    fx.ruin();
    let (world, resources) = fx.ctx.g.world_res();
    routing_changed_system(world, resources);
    assert_eq!(
        fx.ctx
            .g
            .world
            .edit_human(id, |human| human.router.go_to(dest)),
        Some(false)
    );
    let (world, resources) = fx.ctx.g.world_res();
    routing_changed_system(world, resources);
    fx.assert_clean();
}

#[test]
fn p9b_parking_is_not_offered_at_a_closed_site() {
    use crate::map_dynamic::{parking_eligible, BuildingInfos};
    use crate::SoulID;
    let mut fx = fixture();
    let (home, human) = (fx.home, fx.human);
    let eligible = |fx: &Fixture| {
        parking_eligible(
            &fx.ctx.g.map(),
            &fx.ctx.g.read::<BuildingInfos>(),
            human,
            home,
            Some(Destination::Building(home)),
            TripPurpose::Home,
            None,
            None,
        )
    };
    assert_eq!(
        fx.ctx
            .g
            .read::<BuildingInfos>()
            .residence_of(SoulID::Human(human)),
        Some(home)
    );
    assert!(eligible(&fx), "an open home takes its resident's car");
    assert!(fx.ctx.g.map_mut().close_building(home).is_some());
    assert!(!eligible(&fx), "a closed home offered parking");
}

#[test]
fn p9b_the_closing_car_pass_sends_nobody_to_a_closed_home() {
    use crate::map_dynamic::closing_car_goal;
    let mut fx = fixture();
    let (home, site) = (fx.home, fx.site);
    let door = vec3(1., 2., 0.);
    let goal = |fx: &Fixture, location: Location| {
        closing_car_goal(&fx.ctx.g.map(), home, &location, site, door)
    };
    assert_eq!(
        goal(&fx, Location::Outside),
        Destination::Building(home),
        "an open home elsewhere is the goal"
    );
    assert_eq!(
        goal(&fx, Location::Building(home)),
        Destination::Outside(door),
        "someone already home only leaves the property"
    );
    assert!(fx.ctx.g.map_mut().close_building(home).is_some());
    assert_eq!(
        goal(&fx, Location::Outside),
        Destination::Outside(door),
        "a closed home is not a goal"
    );
}

/// The reservation a refused trip holds is released by the router's next pass, and by nothing
/// sooner or later.
#[test]
fn p9b_refusal_releases_a_real_parking_reservation_in_exactly_one_pass() {
    use crate::map_dynamic::ParkingManagement;
    let mut fx = fixture();
    let (site, human) = (fx.site, fx.human);
    let door = fx.ctx.g.map().get(site).unwrap().door_pos;
    let car = crate::transportation::spawn_parked_vehicle(
        &mut fx.ctx.g,
        crate::transportation::VehicleKind::Car,
        door,
    )
    .unwrap();
    let reservation = {
        let map = fx.ctx.g.map();
        fx.ctx
            .g
            .write::<ParkingManagement>()
            .reserve_near(door, &map)
            .expect("a spot beside the site")
    };
    let spot = reservation.id();
    fx.ctx.g.world.edit_human(human, |h| {
        h.router = Router::new(Some(car));
        h.router.set_test_route(
            Destination::Building(site),
            vec![
                RoutingStep::Park(car, Some(reservation)),
                RoutingStep::WalkTo(door),
                RoutingStep::GetInBuilding(site),
            ],
        );
        h.location = Location::Outside;
    });
    let parking = |fx: &Fixture| fx.ctx.g.read::<ParkingManagement>().is_spot_free(spot);
    assert!(fx.human().router.has_reserved_spot(|_| true));
    assert!(!parking(&fx), "the trip holds the spot");
    fx.close();
    // The refusal is recorded at once, the cleanup is the router pass.
    fx.ctx
        .g
        .world
        .edit_human(human, |h| h.router.refuse_site(site));
    assert!(!parking(&fx), "the pass has not run yet");
    {
        let (world, resources) = fx.ctx.g.world_res();
        world.invalidate_derived("test");
        routing_changed_system(world, resources);
    }
    assert!(
        !fx.human().router.has_reserved_spot(|_| true),
        "the router pass left a reservation"
    );
    assert!(parking(&fx), "the spot was not freed");
    fx.assert_clean();
}

/// Walk or drive toward the site, then close it in transit.
fn commute_then_close(fx: &mut Fixture, close: fn(&mut Fixture)) {
    let (site, human) = (fx.site, fx.human);
    fx.ctx.g.world.edit_human(human, |h| {
        h.router
            .go_to_for(Destination::Building(site), TripPurpose::Work);
    });
    let mut left = false;
    for _ in 0..3_000 {
        fx.tick_routers();
        if fx.human().location != Location::Building(fx.home) {
            left = true;
            break;
        }
    }
    assert!(left, "the commuter never left home");
    assert!(fx.human().router.references_building(site));
    close(fx);
}

fn converge(fx: &mut Fixture, sim_ticks: usize) {
    for tick in 0..sim_ticks {
        fx.tick_routers();
        assert_ne!(
            fx.human().location,
            Location::Building(fx.site),
            "entered a closed site at tick {tick}"
        );
        if !fx.human().router.references_building(fx.site) {
            return;
        }
    }
    panic!(
        "reference to the closed site survived {sim_ticks} ticks: {}",
        describe(&fx.human().router)
    );
}

#[test]
fn p9b_a_commuter_in_flight_is_refused_at_the_door() {
    let mut fx = fixture();
    commute_then_close(&mut fx, Fixture::close);
    converge(&mut fx, 15_000);
    for _ in 0..3 {
        fx.tick_routers();
    }
    fx.assert_clean();
}

#[test]
fn p9b_close_then_reload_before_any_sweep_still_converges() {
    let mut fx = fixture();
    commute_then_close(&mut fx, Fixture::ruin);
    let bytes = Bincode::encode(&fx.ctx.g).unwrap();
    let reloaded: Simulation = Bincode::decode(&bytes).expect("a closed, unswept site loads");
    assert!(!reloaded.map().is_open_site(fx.site));
    fx.ctx.g = reloaded;
    converge(&mut fx, 15_000);
    for _ in 0..3 {
        fx.tick_routers();
    }
    fx.assert_clean();
}

#[test]
fn p9b_refusal_during_transit_completes_at_alight() {
    use crate::map_dynamic::Router;
    let mut fx = fixture();
    let (site, human) = (fx.site, fx.human);
    let alight_pos = vec3(210., 108., 0.);
    {
        let (world, resources) = fx.ctx.g.world_res();
        let h = &mut world.humans[human];
        h.location = Location::Transit(VehicleID::default());
        h.router.set_test_route(
            Destination::Building(site),
            vec![
                RoutingStep::RideTransit {
                    line: Default::default(),
                    alight: Default::default(),
                },
                RoutingStep::WalkTo(vec3(190., 100., 0.)),
                RoutingStep::GetInBuilding(site),
            ],
        );
        h.router.refuse_site(site);
        world.invalidate_derived("test");
        routing_changed_system(world, resources);
        let router = &world.humans[human].router;
        assert!(
            router.references_building(site),
            "a rider keeps its steps until alighting"
        );
        assert!(router.target_dest.is_none());
        Router::alight(&mut world.humans[human], alight_pos, resources);
        world.invalidate_derived("test");
        routing_changed_system(world, resources);
    }
    fx.assert_clean();
    assert_eq!(fx.human().location, Location::Outside);
}

/// A rider is on a real bus when the destination closes: boarding, riding and alighting go
/// through the transit systems, and the refusal completes once the rider is on foot.
mod transit {
    use super::*;
    use crate::map_dynamic::transit::{self as transit_sys, BusRun};
    use crate::map_dynamic::{BuildingInfos, LineID, StopID, Transit};
    use crate::souls::residence::Residences;
    use crate::tests::p3_spine::loop_fixture;
    use crate::transportation::{spawn_driving_vehicle, VehicleKind};
    use crate::SoulID;
    use geom::Transform;
    use prototypes::{GameTime, Tick};

    fn two_stops(sim: &Simulation, line: LineID) -> [StopID; 2] {
        sim.read::<Transit>().lines[line]
            .stops
            .clone()
            .try_into()
            .unwrap()
    }

    fn bus_at(sim: &mut Simulation, line: LineID, index: usize, dwell: Tick) -> VehicleID {
        let stops = two_stops(sim, line);
        let stop = sim.read::<Transit>().stops[stops[index]].clone();
        let bus = spawn_driving_vehicle(
            sim,
            VehicleKind::Bus,
            Transform {
                pos: stop.berth,
                dir: stop.dir.z0(),
            },
        )
        .unwrap();
        let now = transit_sys::elapsed_ticks(sim.world_res().1);
        let mut transit = sim.write::<Transit>();
        transit.lines[line].target_vehicles += 1;
        transit.runs.insert(
            bus,
            BusRun {
                line,
                next_stop_idx: index,
                dwell_until: Some(dwell),
                leg_started: now,
                failures: 0,
            },
        );
        bus
    }

    /// A human waiting at `stop` for a ride to `alight`, bound for the building `site`.
    fn rider(
        sim: &mut Simulation,
        line: LineID,
        stop: StopID,
        alight: StopID,
        site: BuildingID,
    ) -> HumanID {
        let home = *sim.read::<Residences>().by_building.keys().next().unwrap();
        sim.write::<Residences>()
            .by_building
            .get_mut(&home)
            .unwrap()
            .capacity = 100;
        let id = spawn_human(sim, home).unwrap();
        sim.write::<BuildingInfos>()
            .get_out(home, SoulID::Human(id));
        let transit = sim.read::<Transit>();
        let from = transit.stops[stop].walk_pos;
        let to = transit.stops[alight].walk_pos;
        drop(transit);
        let door = sim.map().get(site).unwrap().door_pos;
        let human = &mut sim.world.humans[id];
        human.location = Location::Outside;
        human.trans.pos = from;
        human.router.set_test_route(
            Destination::Building(site),
            vec![
                RoutingStep::WaitAtStop {
                    stop,
                    line,
                    since: Tick(0),
                },
                RoutingStep::RideTransit { line, alight },
                RoutingStep::WalkTo(to),
                RoutingStep::WalkTo(door),
                RoutingStep::GetInBuilding(site),
            ],
        );
        human.decision.wait = u8::MAX;
        id
    }

    #[test]
    fn p9b_a_rider_is_refused_at_the_door_when_the_site_closes_during_the_ride() {
        let (mut ctx, line) = loop_fixture();
        let [first, second] = two_stops(&ctx.g, line);
        // A short walk from the stop where the rider gets off.
        let site = ctx.build_house_near(vec2(262., 100.));
        *ctx.g.write::<GameTime>() = GameTime::new(Tick(crate::INITIAL_TICK + 5));
        let bus = bus_at(&mut ctx.g, line, 0, Tick(crate::INITIAL_TICK + 150));
        let id = rider(&mut ctx.g, line, second, first, site);
        {
            let (world, resources) = ctx.g.world_res();
            assert!(
                Router::board(&mut world.humans[id], bus, resources),
                "the rider boards the bus"
            );
        }
        assert!(matches!(
            ctx.g.world.humans[id].location,
            Location::Transit(_)
        ));
        // The site closes while the rider is on the bus.
        assert!(ctx.g.map_mut().close_building(site).is_some());
        {
            let (world, resources) = ctx.g.world_res();
            transit_sys::transit_board_update(world, resources);
            crate::utils::scheduler::drain_commands(&mut ctx.g);
        }
        assert_eq!(
            ctx.g.world.humans[id].location,
            Location::Outside,
            "the bus let the rider off"
        );
        let mut clean = false;
        // The door is a walk of a couple of hundred metres.
        for tick in 0..20_000 {
            ctx.g.world.edit_human(id, |h| h.decision.wait = u8::MAX);
            ctx.tick_fast();
            let human = &ctx.g.world.humans[id];
            assert_ne!(
                human.location,
                Location::Building(site),
                "entered a closed site at tick {tick}"
            );
            if !human.router.references_building(site) {
                clean = true;
                break;
            }
        }
        assert!(
            clean,
            "the reference survived the walk to the door: {} at {:?}, {:?}, error {:?}, it {:?}",
            describe(&ctx.g.world.humans[id].router),
            ctx.g.world.humans[id].location,
            ctx.g.world.humans[id].trans.pos,
            ctx.g.world.humans[id].router.last_error,
            ctx.g.world.humans[id].it.is_wait_for_reroute(),
        );
        let router = &ctx.g.world.humans[id].router;
        assert!(router.target_dest.is_none() && !router.has_route_step());
        assert!(!router.has_reserved_spot(|_| true));
    }
}

/// A closed park is neither chosen for a visit nor kept as one.
mod leisure {
    use super::*;
    use crate::map::{Map, ProjectFilter, ProjectKind};
    use crate::map_dynamic::{BuildingInfos, ElectricityFlow, WalkingReach};
    use crate::souls::desire::ParkChoices;
    use crate::souls::household::HouseholdClaims;
    use crate::SoulID;
    use geom::{Vec2, OBB};
    use prototypes::GoodsCompanyID;

    fn park(fx: &mut Fixture) -> BuildingID {
        let at = vec2(233., 145.);
        let ProjectKind::Road(road) = fx
            .ctx
            .g
            .map()
            .project(vec3(at.x, 100., 0.), 2., ProjectFilter::ROAD)
            .kind
        else {
            panic!("no frontage on the fixture street");
        };
        let proto = GoodsCompanyID::new("park").prototype();
        let kind = BuildingKind::GoodsCompany(proto.id);
        let building = fx
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(at, Vec2::X, 20., 20.),
                kind,
                proto.bgen,
                None,
                Some(road),
            )
            .unwrap();
        crate::souls::growth::on_growable_placed(&fx.ctx.g, building, kind);
        crate::souls::add_souls_to_empty_buildings(&mut fx.ctx.g);
        let Some(SoulID::GoodsCompany(company)) = fx.ctx.g.read::<BuildingInfos>().owner(building)
        else {
            panic!("the park has no company");
        };
        // A park runs on its staff: fill the roster.
        let staff = fx.ctx.g.world.companies[company].comp.max_workers as usize;
        fx.ctx.g.world.companies[company].workers.0 = vec![HumanID::default(); staff];
        building
    }

    /// The park the human would claim now, if any.
    fn claim(fx: &Fixture) -> Option<BuildingID> {
        let (world, resources) = (fx.ctx.g.world(), &fx.ctx.g.resources);
        let choices = ParkChoices {
            companies: &world.companies,
            map: &resources.read::<Map>(),
            infos: &resources.read::<BuildingInfos>(),
            electricity: &resources.read::<ElectricityFlow>(),
            walk_distances: Default::default(),
        };
        let human = fx.human();
        choices.claim(
            &resources.read::<HouseholdClaims>(),
            &mut resources.write::<WalkingReach>(),
            human.trans.pos,
            human.pedestrian.walking_speed,
            &Location::Outside,
            None,
            None,
        )
    }

    #[test]
    fn p9b_a_closed_park_is_not_claimed_for_a_visit() {
        let mut fx = fixture();
        let park = park(&mut fx);
        assert_eq!(claim(&fx), Some(park), "the fixture park is claimable");
        // Closed but still owned and staffed: the state a settlement pass has yet to clear.
        assert!(fx.ctx.g.map_mut().close_building(park).is_some());
        assert_eq!(claim(&fx), None, "a closed park was claimed");
    }

    #[test]
    fn p9b_a_visit_to_a_park_that_closes_is_cancelled() {
        let mut fx = fixture();
        let (park, human) = (park(&mut fx), fx.human);
        fx.ctx.g.world.edit_human(human, |h| {
            h.household.leisure_visit = Some(park);
            h.household.leisure_started = 0;
        });
        {
            let (world, resources) = fx.ctx.g.world_res();
            let h = &mut world.humans[human];
            resources
                .write::<HouseholdClaims>()
                .add_park_claim(park, human, &h.household);
            h.router
                .go_to_for(Destination::Building(park), TripPurpose::Leisure);
            h.decision.kind = HumanDecisionKind::VisitLeisure(park);
        }
        assert!(fx.ctx.g.map_mut().close_building(park).is_some());
        fx.decision_pass();
        let h = fx.human();
        assert!(h.household.leisure_visit.is_none(), "the visit survived");
        assert!(!h.router.references_building(park));
        assert!(h.router.target_dest.is_none());
        assert!(fx
            .ctx
            .g
            .read::<HouseholdClaims>()
            .parks
            .get(&park)
            .is_none_or(|visitors| visitors.is_empty()));
    }
}

/// A closed home takes no deposit, ends a trip toward it whatever deadline the trip had, and is
/// not somewhere to go home to.
mod homebound {
    use super::*;
    use crate::souls::household::HOMEBOUND_TRAVEL_LIMIT;
    use prototypes::ItemID;

    fn carry(fx: &mut Fixture) {
        fx.ctx.g.world.edit_human(fx.human, |h| {
            h.household
                .carried
                .insert(ItemID::new("groceries"), 3);
        });
    }

    #[test]
    fn p9b_nothing_is_deposited_in_a_closed_home() {
        let mut fx = fixture();
        let (home, human) = (fx.home, fx.human);
        carry(&mut fx);
        assert_eq!(fx.human().location, Location::Building(home));
        fx.close_home();
        fx.decide(HumanDecisionKind::DepositAtHome);
        let h = fx.human();
        assert_eq!(
            h.household.carried.values().sum::<u32>(),
            3,
            "goods were put into a closed home"
        );
        assert!(h.household.on_hand.values().sum::<u32>() == 0);
        assert!(h.household.homebound_until.is_none());
        assert!(
            !matches!(h.decision.kind, HumanDecisionKind::DepositAtHome),
            "the deposit decision was kept"
        );
        let _ = human;
    }

    #[test]
    fn p9b_a_homebound_trip_ends_when_the_home_closes() {
        let mut fx = fixture();
        let (home, human) = (fx.home, fx.human);
        carry(&mut fx);
        fx.ctx.g.world.edit_human(human, |h| {
            h.location = Location::Outside;
            h.household.homebound_until = Some(u64::MAX / 2);
            h.router
                .go_to_for(Destination::Building(home), TripPurpose::Home);
        });
        assert!(HOMEBOUND_TRAVEL_LIMIT > 0);
        fx.close_home();
        fx.decide(HumanDecisionKind::DepositAtHome);
        let h = fx.human();
        assert!(
            h.household.homebound_until.is_none(),
            "the trip kept its deadline"
        );
        assert!(h.router.target_dest.is_none(), "the trip toward a closed home went on");
        assert!(h.household.next_deposit > 0, "a retry is scheduled, not an immediate one");
    }

    #[test]
    fn p9b_a_closed_home_is_not_chosen_as_where_to_go() {
        let mut fx = fixture();
        let (home, human) = (fx.home, fx.human);
        fx.ctx.g.world.edit_human(human, |h| {
            h.location = Location::Outside;
            h.decision.kind = HumanDecisionKind::Yield;
        });
        fx.close_home();
        fx.decision_pass();
        assert!(
            !matches!(fx.human().decision.kind, HumanDecisionKind::GoHome(id) if id == home),
            "a closed home was chosen again"
        );
    }

    #[test]
    fn p9b_a_driver_with_an_order_for_a_closed_site_decides_nothing_from_it() {
        let mut fx = fixture();
        let (home, site, human) = (fx.home, fx.site, fx.human);
        fx.ctx.g.world.edit_human(human, |h| {
            let mut work = Work::new(
                home,
                WorkKind::Driver {
                    deliver_order: Some(site),
                    truck: VehicleID::default(),
                    load: None,
                },
                0.0,
            );
            work.work_inter = prototypes::RecTimeInterval::always();
            h.work = Some(work);
            h.decision.kind = HumanDecisionKind::Yield;
        });
        fx.close();
        fx.decision_pass();
        let h = fx.human();
        assert!(
            !h.decision.kind.references_any_building(|id| id == site),
            "a decision was made from a stale order: {:?}",
            h.decision.kind
        );
        assert!(matches!(
            h.work.as_ref().unwrap().kind,
            WorkKind::Driver {
                deliver_order: None,
                ..
            }
        ));
    }
}

mod purchases {
    use super::*;
    use crate::economy::{Market, Trade, TradeTarget};
    use crate::map::{ProjectFilter, ProjectKind};
    use crate::map_dynamic::BuildingInfos;
    use crate::SoulID;
    use geom::{Vec2, OBB};
    use prototypes::{GoodsCompanyID, ItemID};

    fn store(fx: &mut Fixture) -> (BuildingID, SoulID) {
        let at = vec2(233., 145.);
        let ProjectKind::Road(road) = fx
            .ctx
            .g
            .map()
            .project(vec3(at.x, 100., 0.), 2., ProjectFilter::ROAD)
            .kind
        else {
            panic!("no frontage on the fixture street");
        };
        let proto = GoodsCompanyID::new("commercial-l1").prototype();
        let kind = BuildingKind::GoodsCompany(proto.id);
        let building = fx
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(at, Vec2::X, 20., 20.),
                kind,
                proto.bgen,
                None,
                Some(road),
            )
            .unwrap();
        crate::souls::growth::on_growable_placed(&fx.ctx.g, building, kind);
        crate::souls::add_souls_to_empty_buildings(&mut fx.ctx.g);
        let seller = fx.ctx.g.read::<BuildingInfos>().owner(building).unwrap();
        (building, seller)
    }

    fn stock_shelf(fx: &Fixture, building: BuildingID, seller: SoulID, units: i32) {
        let door = fx.ctx.g.map().get(building).unwrap().door_pos;
        let mut market = fx.ctx.g.write::<Market>();
        for item in ["groceries", "retail-goods"] {
            let item = ItemID::new(item);
            market.produce(seller, item, units);
            market.sell_all(seller, door.xy(), item, 0);
        }
    }

    fn due(fx: &mut Fixture) {
        fx.ctx.g.world.edit_human(fx.human, |h| {
            h.household.next_shop = 0;
            h.household.needs.food = 0.0;
            h.household.needs.goods = 0.0;
            h.decision.wait = 0;
        });
    }

    #[test]
    fn p9b_no_basket_is_reserved_at_a_closed_seller() {
        let mut fx = fixture();
        let (store, seller) = store(&mut fx);
        stock_shelf(&fx, store, seller, 6);
        // Closed but still owned: the state a settlement pass has yet to clear.
        assert!(fx.ctx.g.map_mut().close_building(store).is_some());
        assert_eq!(fx.ctx.g.read::<BuildingInfos>().owner(store), Some(seller));
        for _ in 0..400 {
            due(&mut fx);
            fx.ctx.tick_fast();
            let human = fx.human();
            assert!(
                human.household.reservation.is_none(),
                "reserved at a closed seller"
            );
            assert!(!human.router.references_building(store));
        }
    }

    #[test]
    fn p9b_a_pending_basket_is_cancelled_when_the_seller_closes() {
        let mut fx = fixture();
        let (store, seller) = store(&mut fx);
        stock_shelf(&fx, store, seller, 6);
        let mut reserved = false;
        for _ in 0..400 {
            due(&mut fx);
            fx.ctx.tick_fast();
            if fx.human().household.reservation.is_some() {
                reserved = true;
                break;
            }
        }
        assert!(reserved, "the fixture never reserved a basket");
        assert!(fx.ctx.g.map_mut().close_building(store).is_some());
        for _ in 0..200 {
            fx.ctx.tick_fast();
            assert_ne!(fx.human().location, Location::Building(store));
            if fx.human().household.reservation.is_none() {
                break;
            }
        }
        assert!(
            fx.human().household.reservation.is_none(),
            "basket survived"
        );
        for _ in 0..3 {
            fx.ctx.tick_fast();
        }
        assert!(!fx.human().router.references_building(store));
    }

    #[test]
    fn p9b_a_legacy_goods_purchase_is_cancelled_when_the_store_closes() {
        let mut fx = fixture();
        let (store, seller) = store(&mut fx);
        let item = ItemID::new("retail-goods");
        let (human, id) = (SoulID::Human(fx.human), fx.human);
        stock_shelf(&fx, store, seller, 6);
        let door = fx.ctx.g.map().get(store).unwrap().door_pos;
        {
            let mut market = fx.ctx.g.write::<Market>();
            market.buy(human, door.xy(), item, 1);
        }
        fx.ctx.g.world.edit_human(id, |h| {
            h.bought.0.entry(item).or_default().push(Trade {
                buyer: TradeTarget(human),
                seller: TradeTarget(seller),
                qty: 1,
                kind: item,
                money_delta: prototypes::Money::ZERO,
            });
        });
        assert!(fx.ctx.g.map_mut().close_building(store).is_some());
        for _ in 0..200 {
            fx.ctx.g.world.edit_human(id, |h| h.decision.wait = 0);
            fx.ctx.tick_fast();
            assert_ne!(fx.human().location, Location::Building(store));
            if fx.human().bought.0.get(&item).is_none_or(Vec::is_empty) {
                break;
            }
        }
        assert!(
            fx.human().bought.0.get(&item).is_none_or(Vec::is_empty),
            "the trade toward a closed store survived"
        );
        for _ in 0..3 {
            fx.ctx.tick_fast();
        }
        assert!(!fx.human().router.references_building(store));
        assert!(!fx.human().goods.has_pickup());
    }
}

/// P9B-0a2: the settlement of a closure is staged in the closure sweep, not done on the loss tick.
mod staged {
    use super::*;
    use crate::economy::cargo::{CargoBook, Endpoint};
    use crate::economy::{Market, Trade, TradeTarget};
    use crate::map::{ProjectFilter, ProjectKind};
    use crate::map_dynamic::BuildingInfos;
    use crate::souls::demolition::{ruin_site, SiteRemnantCause};
    use crate::souls::lifecycle::{
        closure_update, ClosureSweeps, SettleBudget, SettleMeter, CARGO, COMPANIES, HUMANS,
    };
    use crate::utils::scheduler::drain_commands;
    use crate::SoulID;
    use geom::{Vec2, OBB};
    use prototypes::{GoodsCompanyID, ItemID, Money};

    struct Town {
        ctx: TestCtx,
        houses: Vec<BuildingID>,
    }

    impl Town {
        /// A street loop with `houses` houses and nobody living in them yet.
        fn new(houses: usize) -> Self {
            Self::sized(houses, 750., 500.)
        }

        /// The same street, with its far corner at `(right, bottom)`.
        fn sized(houses: usize, right: f32, bottom: f32) -> Self {
            let mut ctx = TestCtx::new();
            ctx.build_roads(&[
                vec3(75., 100., 0.),
                vec3(right, 100., 0.),
                vec3(right, bottom, 0.),
                vec3(75., bottom, 0.),
                vec3(75., 100., 0.),
            ]);
            ctx.set_residential_demand(0.0);
            let mut town = Self {
                ctx,
                houses: Vec::new(),
            };
            town.build_houses(houses);
            town
        }

        fn build_houses(&mut self, count: usize) {
            // Building splits the lots around it, so ask for the lots again until enough are built.
            for _ in 0..8 {
                let lots: Vec<_> = self.ctx.g.map().lots().values().map(|lot| lot.id).collect();
                for lot in lots {
                    if self.houses.len() == count {
                        break;
                    }
                    let built = self.ctx.g.map_mut().build_house(lot);
                    if let Some(house) = built {
                        self.ctx.g.write::<BuildingInfos>().insert(house);
                        crate::souls::residence::on_house_built(&self.ctx.g, house);
                        self.houses.push(house);
                    }
                }
                if self.houses.len() == count {
                    break;
                }
            }
            assert_eq!(self.houses.len(), count, "the street has too few lots");
        }

        fn fill(&mut self, house: BuildingID) -> Vec<HumanID> {
            let mut humans = Vec::new();
            while let Some(human) = spawn_human(&mut self.ctx.g, house) {
                humans.push(human);
            }
            assert!(!humans.is_empty());
            humans
        }

        fn employ(&mut self, humans: &[HumanID], site: BuildingID) {
            for &human in humans {
                self.ctx.g.world.edit_human(human, |h| {
                    h.work = Some(Work::new(site, WorkKind::Worker, 0.0));
                });
            }
        }

        fn works_at(&self, human: HumanID, site: BuildingID) -> bool {
            self.ctx.g.world.humans[human]
                .work
                .as_ref()
                .is_some_and(|work| work.workplace == site)
        }
    }

    // Free functions so a reloaded simulation can be driven the same way.
    fn close(sim: &mut Simulation, site: BuildingID) {
        ruin_site(sim, site, SiteRemnantCause::Decline).unwrap();
        drain_commands(sim);
    }

    fn budget(sim: &Simulation, units: u32, floor: u32) {
        sim.write::<ClosureSweeps>().budget = SettleBudget { units, floor };
    }

    fn idle(sim: &Simulation) -> bool {
        sim.read::<ClosureSweeps>().is_idle()
    }

    fn step(sim: &mut Simulation) -> SettleMeter {
        closure_update(sim);
        drain_commands(sim);
        sim.read::<ClosureSweeps>().meters.last
    }

    fn settle(sim: &mut Simulation) -> Vec<SettleMeter> {
        let mut steps = Vec::new();
        for _ in 0..10_000 {
            if idle(sim) {
                return steps;
            }
            steps.push(step(sim));
        }
        panic!("the sweep never finished");
    }

    fn store(town: &mut Town, x: f32) -> (BuildingID, SoulID) {
        company_at(town, x, "commercial-l1")
    }

    fn company_at(town: &mut Town, x: f32, name: &str) -> (BuildingID, SoulID) {
        let at = vec2(x, 145.);
        let ProjectKind::Road(road) = town
            .ctx
            .g
            .map()
            .project(vec3(at.x, 100., 0.), 2., ProjectFilter::ROAD)
            .kind
        else {
            panic!("no frontage on the fixture street");
        };
        let proto = GoodsCompanyID::new(name).prototype();
        let kind = BuildingKind::GoodsCompany(proto.id);
        let building = town
            .ctx
            .g
            .map_mut()
            .build_special_building(
                &OBB::new(at, Vec2::X, 20., 20.),
                kind,
                proto.bgen,
                None,
                Some(road),
            )
            .unwrap();
        crate::souls::growth::on_growable_placed(&town.ctx.g, building, kind);
        crate::souls::add_souls_to_empty_buildings(&mut town.ctx.g);
        let owner = town.ctx.g.read::<BuildingInfos>().owner(building).unwrap();
        (building, owner)
    }

    /// The first `empty` houses are sites nobody lives in; every other house is filled.
    fn census_with(houses: usize, empty: usize) -> (Town, BuildingID, Vec<HumanID>) {
        let mut town = Town::new(houses);
        let site = town.houses[0];
        let mut humans = Vec::new();
        for house in town.houses[empty..].to_vec() {
            humans.extend(town.fill(house));
        }
        (town, site, humans)
    }

    fn census(houses: usize) -> (Town, BuildingID, Vec<HumanID>) {
        census_with(houses, 1)
    }

    #[test]
    fn p9b_a_closure_leaves_the_scrub_to_the_sweep() {
        let (mut town, site, humans) = census(8);
        town.employ(&humans, site);
        close(&mut town.ctx.g, site);
        // The loss tick did the local part only: the site is recorded, nobody is scrubbed.
        assert!(town.ctx.g.read::<ClosureSweeps>().pending_site(site));
        assert!(
            humans.iter().all(|&human| town.works_at(human, site)),
            "the loss tick scrubbed references that the sweep owns"
        );
        budget(&town.ctx.g, 8, 2);
        let steps = settle(&mut town.ctx.g);
        assert!(humans.iter().all(|&human| !town.works_at(human, site)));
        assert!(!town.ctx.g.read::<ClosureSweeps>().pending_site(site));
        let record = *town
            .ctx
            .g
            .read::<ClosureSweeps>()
            .meters
            .passes
            .last()
            .unwrap();
        assert!(
            steps.len() as u64 <= record.t_pass,
            "{} ticks exceeded the recorded bound {}",
            steps.len(),
            record.t_pass
        );
        for meter in &steps {
            assert!(
                meter.settle_units <= 8 + meter.max_entity_records,
                "{meter:?}"
            );
        }
        assert_eq!(
            steps.iter().map(|m| m.human_slots_visited).sum::<u32>() as usize,
            humans.len(),
            "each human is visited once"
        );
    }

    #[test]
    fn p9b_every_class_gets_its_floor_while_it_has_work() {
        let (mut town, site, humans) = census(8);
        let stores: Vec<_> = [233., 333., 433.].map(|x| store(&mut town, x)).to_vec();
        town.employ(&humans, site);
        let other = town.houses[1];
        let from = Endpoint {
            soul: SoulID::Human(humans[0]),
            building: other,
        };
        let to = Endpoint {
            soul: SoulID::Human(humans[0]),
            building: site,
        };
        for _ in 0..8 {
            town.ctx.g.write::<CargoBook>().add_test_shipment(from, to);
        }
        close(&mut town.ctx.g, site);
        assert_eq!(town.ctx.g.read::<CargoBook>().test_cargo_count(), 8);
        budget(&town.ctx.g, 6, 2);
        let steps = settle(&mut town.ctx.g);
        let first = steps[0];
        assert_eq!(first.class_had_work, [true; 3]);
        for class in [HUMANS, COMPANIES, CARGO] {
            assert!(
                first.class_units[class] >= 2,
                "class {class} starved: {first:?}"
            );
        }
        for meter in &steps {
            assert!(
                meter.settle_units <= 6 + meter.max_entity_records,
                "{meter:?}"
            );
            for class in [HUMANS, COMPANIES, CARGO] {
                assert!(
                    !meter.class_had_work[class] || meter.class_units[class] > 0,
                    "a class with work made no progress: {meter:?}"
                );
            }
        }
        assert_eq!(
            steps.iter().map(|m| m.cargo_records_released).sum::<u32>(),
            8
        );
        assert_eq!(town.ctx.g.read::<CargoBook>().test_cargo_count(), 0);
        assert_eq!(
            steps.iter().map(|m| m.company_slots_visited).sum::<u32>() as usize,
            town.ctx.g.world.companies.len()
        );
        for (building, _) in stores {
            assert!(
                town.ctx.g.map().is_open_site(building),
                "other sites stay open"
            );
        }
    }

    #[test]
    fn p9b_churn_during_a_pass_never_extends_it() {
        let (mut town, site, humans) = census(8);
        town.employ(&humans, site);
        close(&mut town.ctx.g, site);
        budget(&town.ctx.g, 6, 2);
        let mut survivors = humans.clone();
        let mut steps = Vec::new();
        for _ in 0..10_000 {
            if idle(&town.ctx.g) {
                break;
            }
            steps.push(step(&mut town.ctx.g));
            // Churn: the highest-slot human leaves and a newcomer takes the slot.
            if let Some(gone) = survivors.pop() {
                let home = town.ctx.g.world.humans[gone].home.house;
                crate::souls::lifecycle::despawn_human(&mut town.ctx.g, gone);
                drain_commands(&mut town.ctx.g);
                assert!(spawn_human(&mut town.ctx.g, home).is_some());
            }
        }
        assert!(idle(&town.ctx.g));
        let record = *town
            .ctx
            .g
            .read::<ClosureSweeps>()
            .meters
            .passes
            .last()
            .unwrap();
        let visits: u32 = steps.iter().map(|m| m.human_slots_visited).sum();
        assert!(
            visits <= record.human_end,
            "{visits} visits for {} slots",
            record.human_end
        );
        for meter in &steps {
            if let Some(slot) = meter.max_human_slot {
                assert!(
                    slot < record.human_end,
                    "visited slot {slot} of {}",
                    record.human_end
                );
            }
        }
        assert!(steps.len() as u64 <= record.t_pass);
        for &human in &survivors {
            assert!(
                !town.works_at(human, site),
                "a surviving human kept the reference"
            );
        }
    }

    /// A tower whose residents have nowhere to go: they all depart.
    fn tower() -> (
        Town,
        BuildingID,
        Vec<HumanID>,
        HumanID,
        SoulID,
        Vec<HumanID>,
    ) {
        let mut town = Town::new(4);
        let site = town.houses[0];
        let residents = town.fill(site);
        let mut others = Vec::new();
        for house in town.houses[1..].to_vec() {
            others.extend(town.fill(house));
        }
        let (_, company) = store(&mut town, 233.);
        let survivor = others[0];
        let bread = ItemID::new("bread");
        let trade = |buyer, seller| Trade {
            buyer: TradeTarget(buyer),
            seller: TradeTarget(seller),
            qty: 1,
            kind: bread,
            money_delta: Money::ZERO,
        };
        town.ctx.g.world.humans[survivor].bought.0.insert(
            bread,
            vec![
                trade(SoulID::Human(survivor), SoulID::Human(residents[0])),
                trade(SoulID::Human(survivor), company),
            ],
        );
        let SoulID::GoodsCompany(id) = company else {
            panic!("the store has no company");
        };
        let employer = &mut town.ctx.g.world.companies[id];
        employer.workers.0.extend(residents.iter().copied());
        employer.comp.driver = Some(residents[residents.len() - 1]);
        employer
            .sold
            .0
            .push(trade(SoulID::Human(residents[0]), company));
        crate::tests::reseat(&town.ctx.g);
        (town, site, residents, survivor, company, others)
    }

    #[test]
    fn p9b_departed_workers_release_jobs_before_the_sweep_scrubs_trades() {
        let (mut town, site, residents, survivor, company, _) = tower();
        let occupants = town
            .ctx
            .g
            .read::<BuildingInfos>()
            .get(site)
            .unwrap()
            .inside
            .len() as u32;
        close(&mut town.ctx.g, site);
        let bread = ItemID::new("bread");
        for &resident in &residents {
            assert!(
                town.ctx.g.get(resident).is_none(),
                "nowhere to go: they depart"
            );
            assert!(town
                .ctx
                .g
                .read::<ClosureSweeps>()
                .is_departed(SoulID::Human(resident)));
        }
        // The tiered job book is ready to save while the sweep still owns the trades.
        assert_eq!(town.ctx.g.world.humans[survivor].bought.0[&bread].len(), 2);
        let SoulID::GoodsCompany(id) = company else {
            unreachable!()
        };
        assert!(town.ctx.g.world.companies[id].workers.0.is_empty());
        assert!(residents.iter().all(|id| {
            !town.ctx.g.read::<crate::economy::jobtiers::JobTiers>().assign.contains_key(id)
        }));

        budget(&town.ctx.g, 4, 1);
        let steps = settle(&mut town.ctx.g);
        let trades = &town.ctx.g.world.humans[survivor].bought.0[&bread];
        assert_eq!(trades.len(), 1);
        assert_eq!(trades[0].seller, TradeTarget(company));
        let employer = &town.ctx.g.world.companies[id];
        assert!(employer.workers.0.is_empty());
        assert_eq!(employer.comp.driver, None);
        assert!(employer.sold.0.is_empty());
        for &resident in &residents {
            for (_, market) in town.ctx.g.read::<Market>().iter() {
                assert!(market.buy_order(SoulID::Human(resident)).is_none());
                assert!(market.sell_order(SoulID::Human(resident)).is_none());
            }
        }
        let released: u32 = steps.iter().map(|m| m.trade_records_removed).sum();
        assert!(released >= 2, "{released} trade records released");
        let meters = &town.ctx.g.read::<ClosureSweeps>().meters;
        let people = residents.len() as u32;
        assert!(
            meters.max_closure_local_units <= 2 * people + occupants,
            "local work {} for {people} residents and {occupants} occupants",
            meters.max_closure_local_units
        );
        assert!(meters.evictee_candidates_scanned <= 64 + 32 * u64::from(people));
    }

    #[test]
    fn p9b_a_departed_residents_car_is_scrubbed_by_the_sweep_not_by_a_scan() {
        use crate::transportation::{spawn_parked_vehicle, VehicleKind};
        let (mut town, site, residents, survivor, ..) = tower();
        let owner = residents[0];
        let pos = town.ctx.g.world.humans[owner].trans.pos;
        let car = spawn_parked_vehicle(&mut town.ctx.g, VehicleKind::Car, pos).unwrap();
        town.ctx.g.world.humans[owner].router.personal_car = Some(car);
        // The survivor rides along: the one reference that is not the owner's.
        town.ctx.g.world.humans[survivor].location = Location::Vehicle(car);
        close(&mut town.ctx.g, site);
        assert!(town.ctx.g.get(owner).is_none() && town.ctx.g.get(car).is_none());
        assert!(town.ctx.g.read::<ClosureSweeps>().is_departed_car(car));
        budget(&town.ctx.g, 4, 1);
        settle(&mut town.ctx.g);
        let survivor = &town.ctx.g.world.humans[survivor];
        assert_eq!(
            survivor.location,
            Location::Outside,
            "the passenger is put outside"
        );
        assert!(!survivor.router.references_vehicle(car));
        assert!(!town.ctx.g.read::<ClosureSweeps>().is_departed_car(car));
    }

    #[test]
    fn p9b_closures_in_one_tick_and_in_consecutive_ticks_merge_into_passes() {
        let (mut town, first, humans) = census_with(8, 3);
        let (second, third) = (town.houses[1], town.houses[2]);
        // Humans of the last three houses work at the three sites.
        let groups: Vec<_> = humans.chunks(3).take(3).map(<[_]>::to_vec).collect();
        for (site, group) in [first, second, third].into_iter().zip(&groups) {
            town.employ(group, site);
        }
        budget(&town.ctx.g, 6, 2);
        close(&mut town.ctx.g, first);
        close(&mut town.ctx.g, second);
        step(&mut town.ctx.g);
        // A closure on the next tick waits for the running pass and gets its own.
        close(&mut town.ctx.g, third);
        {
            let sweeps = town.ctx.g.read::<ClosureSweeps>();
            let pass = sweeps.pass.as_ref().expect("the first batch is in a pass");
            assert_eq!(
                pass.batch.sites.keys().copied().collect::<Vec<_>>().len(),
                2
            );
            assert!(
                pass.batch.sites.contains_key(&first) && pass.batch.sites.contains_key(&second)
            );
            assert!(sweeps.next.sites.contains_key(&third));
        }
        let steps = settle(&mut town.ctx.g);
        let sweeps = town.ctx.g.read::<ClosureSweeps>();
        assert_eq!(sweeps.meters.passes.len(), 2);
        let (a, b) = (sweeps.meters.passes[0], sweeps.meters.passes[1]);
        assert!(a.id < b.id && a.sites == 2 && b.sites == 1);
        drop(sweeps);
        for (site, group) in [first, second, third].into_iter().zip(&groups) {
            assert!(group.iter().all(|&human| !town.works_at(human, site)));
        }
        assert!(!steps.is_empty());
    }

    fn assert_same_hashes(a: &Simulation, b: &Simulation, when: &str) {
        let (a, b) = (a.hashes(), b.hashes());
        let differing: Vec<_> = a
            .iter()
            .filter(|(key, hash)| b.get(*key) != Some(hash))
            .map(|(key, _)| key.as_str())
            .collect();
        assert!(
            differing.is_empty(),
            "{when}: resources differ: {differing:?}"
        );
    }

    #[test]
    fn p9b_reload_mid_sweep_matches_the_uninterrupted_run() {
        let (mut town, site, residents, ..) = tower();
        let humans: Vec<_> = town.ctx.g.world.humans.keys().collect();
        town.employ(&humans, site);
        budget(&town.ctx.g, 4, 1);
        close(&mut town.ctx.g, site);
        step(&mut town.ctx.g);
        step(&mut town.ctx.g);
        assert!(
            town.ctx.g.read::<ClosureSweeps>().pass.is_some(),
            "the cut is mid-pass"
        );
        assert!(!residents.is_empty());
        let mut resumed: Simulation =
            Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).expect("a mid-pass save loads");
        assert_same_hashes(&town.ctx.g, &resumed, "after reload");
        budget(&resumed, 4, 1);
        settle(&mut town.ctx.g);
        settle(&mut resumed);
        assert_same_hashes(&town.ctx.g, &resumed, "after settlement");
    }

    #[test]
    fn p9b_reload_after_demolition_before_settlement_matches_the_uninterrupted_run() {
        let (mut town, site, residents, ..) = tower();
        let humans: Vec<_> = town.ctx.g.world.humans.keys().collect();
        town.employ(&humans, site);
        close(&mut town.ctx.g, site);
        assert!(!residents.is_empty());
        {
            // The paid clearance finishes before the first sweep tick.
            let g = &mut town.ctx.g;
            let mut remaining = usize::MAX;
            g.map()
                .prepare_demolition_clearance(site, &mut remaining)
                .unwrap();
            g.map_mut().clear_prepared_building(site).unwrap();
            crate::souls::demolition::forget_site(g, site);
        }
        assert!(town.ctx.g.map().get(site).is_none());
        assert!(town.ctx.g.read::<ClosureSweeps>().pending_site(site));
        let mut resumed: Simulation = Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap())
            .expect("a demolished pending site loads");
        assert!(resumed.read::<ClosureSweeps>().pending_site(site));
        assert!(!resumed.read::<ClosureSweeps>().next.departed.is_empty());
        assert_same_hashes(&town.ctx.g, &resumed, "after reload");
        budget(&town.ctx.g, 4, 1);
        budget(&resumed, 4, 1);
        settle(&mut town.ctx.g);
        settle(&mut resumed);
        assert!(humans
            .iter()
            .all(|&h| !town.ctx.g.world.humans.contains_key(h) || !town.works_at(h, site)));
        assert_same_hashes(&town.ctx.g, &resumed, "after settlement");
    }

    #[test]
    fn p9b_restore_rejects_a_pending_site_that_is_not_closed_and_a_live_departed_soul() {
        let (mut town, site, ..) = census(3);
        let live = town.houses[1];
        let human = town.ctx.g.world.humans.keys().next().unwrap();
        for corrupt in 0..2 {
            let mut sim: Simulation =
                Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).unwrap();
            {
                let mut sweeps = sim.write::<ClosureSweeps>();
                if corrupt == 0 {
                    sweeps.next.sites.insert(live, geom::Vec3::ZERO);
                } else {
                    sweeps.next.departed.insert(SoulID::Human(human));
                }
            }
            let bytes = Bincode::encode(&sim).unwrap();
            assert!(
                Bincode::decode::<Simulation>(&bytes).is_err(),
                "case {corrupt} loaded"
            );
        }
        let _ = site;
    }

    #[test]
    fn p9b_a_save_without_the_sweep_resource_loads_with_an_empty_sweep() {
        let (town, ..) = census(3);
        let mut sim: Simulation = Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).unwrap();
        assert!(sim.read::<ClosureSweeps>().is_idle());
        sim.write::<ClosureSweeps>().next_pass_id = 7;
        assert_eq!(sim.read::<ClosureSweeps>().next_pass_id, 7);
    }

    /// G-iter: resuming a slot-ordered walk. `HopSlotMap` has no `iter_from`, so the candidate is
    /// `iter().skip(k)`; the adopted fallback is the recorded key list. The numbers go to stderr
    /// (run with `--nocapture`); the assertions are functional only, because ns timings flake.
    #[test]
    fn p9b_g_iter_resume_cost_report() {
        use std::time::Instant;

        fn median(mut samples: Vec<u128>) -> u128 {
            samples.sort_unstable();
            samples[samples.len() / 2]
        }
        for slots in [10_000usize, 100_000] {
            let mut map = slotmapd::HopSlotMap::<HumanID, u32>::with_key();
            let keys: Vec<_> = (0..slots as u32).map(|n| map.insert(n)).collect();
            // Vacate every seventh slot so the walk has hops to take.
            for key in keys.iter().step_by(7) {
                map.remove(*key);
            }
            let occupied: Vec<HumanID> = map.keys().collect();
            let mut line = format!("G-iter slots={slots}:");
            for (name, at) in [("1%", 1usize), ("50%", 50), ("99%", 99)] {
                let cursor = occupied.len() * at / 100;
                let reps = 200;
                let skip = median(
                    (0..reps)
                        .map(|_| {
                            let start = Instant::now();
                            let next = map.keys().skip(cursor).next();
                            let ns = start.elapsed().as_nanos();
                            assert_eq!(next, Some(occupied[cursor]));
                            ns
                        })
                        .collect(),
                );
                let listed = median(
                    (0..reps)
                        .map(|_| {
                            let start = Instant::now();
                            let next = map.get(occupied[cursor]).map(|_| occupied[cursor]);
                            let ns = start.elapsed().as_nanos();
                            assert_eq!(next, Some(occupied[cursor]));
                            ns
                        })
                        .collect(),
                );
                line += &format!(" {name}: skip {skip} ns, key list {listed} ns;");
            }
            eprintln!("{line}");
        }
    }

    #[test]
    fn p9b_work_assignment_skips_a_closed_workplace() {
        let mut town = Town::new(2);
        let house = town.houses[0];
        let human = spawn_human(&mut town.ctx.g, house).unwrap();
        let proto = GoodsCompanyID::new("flour-factory").prototype();
        town.ctx
            .apply(&[crate::WorldCommand::MapBuildSpecialBuilding {
                pos: OBB::new(vec2(509.0, 100.0), Vec2::X, 20.0, 20.0),
                kind: BuildingKind::GoodsCompany(proto.id),
                gen: proto.bgen,
                zone: None,
                connected_road: None,
            }]);
        let workplace = town
            .ctx
            .g
            .map()
            .buildings()
            .iter()
            .find_map(|(id, b)| (b.kind == BuildingKind::GoodsCompany(proto.id)).then_some(id))
            .unwrap();
        let Some(SoulID::GoodsCompany(company)) =
            crate::souls::goods_company::company_soul(&mut town.ctx.g, workplace, proto.id)
        else {
            panic!("no company for the factory");
        };
        town.ctx.g.world.companies[company].workers.0.push(human);
        assert!(town.ctx.g.map_mut().close_building(workplace).is_some());
        let (world, resources) = town.ctx.g.world_res();
        crate::souls::goods_company::company_system(world, resources);
        assert!(
            world.humans[human].work.is_none(),
            "a worker was assigned to a closed workplace"
        );
    }

    /// The staffing pass seats the first worker of a civic service, and not at a closed site.
    #[test]
    fn p9b_hiring_skips_a_closed_workplace() {
        for closed in [false, true] {
            let mut town = Town::new(2);
            let house = town.houses[0];
            let human = spawn_human(&mut town.ctx.g, house).unwrap();
            // PI-HOTFIX-0161-H: the first lot can sit off the street network,
            // leaving the applicant with no walking route to the clinic. Park a
            // car for them on the fixture street so the hiring gate judges a
            // drivable commute instead of an isolated lot.
            let car =
                spawn_parked_vehicle(&mut town.ctx.g, VehicleKind::Car, vec3(300., 100., 0.))
                    .unwrap();
            town.ctx.g.world.humans[human].router.personal_car = Some(car);
            let (building, owner) = company_at(&mut town, 433., "clinic");
            let SoulID::GoodsCompany(company) = owner else {
                panic!("the clinic has no company");
            };
            if closed {
                assert!(town.ctx.g.map_mut().close_building(building).is_some());
            }
            let tick = town.ctx.g.read::<prototypes::GameTime>().tick;
            let trades = {
                let (world, resources) = town.ctx.g.world_res();
                let mut market = resources.write::<Market>();
                market.prepare_legacy_job_matches(world, resources, ItemID::new("job-opening"), tick)
            };
            let hired = trades
                .iter()
                .any(|trade| trade.seller.0 == owner && trade.buyer.0 == SoulID::Human(human));
            assert_eq!(hired, !closed, "closed {closed}: {trades:?}");
            let _ = company;
        }
    }

    fn trade(buyer: SoulID, seller: SoulID) -> Trade {
        Trade {
            buyer: TradeTarget(buyer),
            seller: TradeTarget(seller),
            qty: 1,
            kind: ItemID::new("bread"),
            money_delta: Money::ZERO,
        }
    }

    #[test]
    fn p9b_a_closed_stores_cargo_is_released_by_the_sweep_not_on_the_loss_tick() {
        let (mut town, _, humans) = census(4);
        let (building, owner) = store(&mut town, 233.);
        let from = Endpoint {
            soul: owner,
            building,
        };
        let to = Endpoint {
            soul: SoulID::Human(humans[0]),
            building: town.houses[1],
        };
        for _ in 0..24 {
            town.ctx.g.write::<CargoBook>().add_test_shipment(from, to);
        }
        close(&mut town.ctx.g, building);
        assert!(
            town.ctx.g.read::<ClosureSweeps>().is_departed(owner),
            "the store's company departed with the closure"
        );
        assert_eq!(
            town.ctx.g.read::<CargoBook>().test_cargo_count(),
            24,
            "the loss tick released cargo that the sweep owns"
        );
        budget(&town.ctx.g, 8, 2);
        let steps = settle(&mut town.ctx.g);
        assert_eq!(town.ctx.g.read::<CargoBook>().test_cargo_count(), 0);
        let mut total = 0;
        for meter in &steps {
            assert!(meter.settle_units <= 8, "{meter:?}");
            assert!(meter.cargo_records_released <= 8, "{meter:?}");
            total += meter.cargo_records_released;
        }
        assert_eq!(total, 24);
        assert!(
            steps
                .iter()
                .filter(|m| m.cargo_records_released > 0)
                .count()
                >= 3,
            "the release was staged over several ticks"
        );
    }

    /// Two classes that each overrun their floor, and a third with work, used to add up to more
    /// than the shared budget plus any one entity.
    #[test]
    fn p9b_simultaneous_floor_overruns_never_exceed_the_shared_budget() {
        let (mut town, site, residents, _, _, others) = tower();
        let stores = [store(&mut town, 333.), store(&mut town, 433.)];
        let gone = SoulID::Human(residents[0]);
        for &holder in &others[..3] {
            town.ctx.g.world.humans[holder].bought.0.insert(
                ItemID::new("bread"),
                (0..20)
                    .map(|_| trade(SoulID::Human(holder), gone))
                    .collect(),
            );
        }
        for (_, owner) in stores {
            let SoulID::GoodsCompany(id) = owner else {
                unreachable!()
            };
            town.ctx.g.world.companies[id]
                .sold
                .0
                .extend((0..20).map(|_| trade(gone, owner)));
        }
        let from = Endpoint {
            soul: SoulID::Human(others[0]),
            building: town.houses[1],
        };
        let to = Endpoint {
            soul: SoulID::Human(others[0]),
            building: site,
        };
        for _ in 0..12 {
            town.ctx.g.write::<CargoBook>().add_test_shipment(from, to);
        }
        close(&mut town.ctx.g, site);
        budget(&town.ctx.g, 10, 3);
        let steps = settle(&mut town.ctx.g);
        for meter in &steps {
            assert!(
                meter.settle_units <= 10,
                "a tick spent {} of a shared budget of 10: {meter:?}",
                meter.settle_units
            );
            assert!(meter.settle_units <= 10 + meter.max_entity_records);
            for class in [HUMANS, COMPANIES, CARGO] {
                assert!(
                    !meter.class_had_work[class] || meter.class_units[class] > 0,
                    "a class with work made no progress: {meter:?}"
                );
            }
        }
        let removed: u32 = steps.iter().map(|m| m.trade_records_removed).sum();
        assert!(
            removed >= 100,
            "only {removed} records: the fixture is too light"
        );
        assert_eq!(town.ctx.g.read::<CargoBook>().test_cargo_count(), 0);
        for &holder in &others[..3] {
            let trades = &town.ctx.g.world.humans[holder].bought.0;
            assert!(
                trades
                    .get(&ItemID::new("bread"))
                    .is_none_or(|left| left.iter().all(|t| t.seller.0 != gone)),
                "a trade with a departed soul survived"
            );
        }
    }

    #[test]
    fn p9b_the_pass_bound_includes_heavy_ledgers() {
        let (mut town, site, residents, survivor, company, _) = tower();
        let gone = SoulID::Human(residents[0]);
        let surviving = SoulID::Human(survivor);
        let mixed: Vec<_> = (0..256)
            .flat_map(|_| [trade(surviving, company), trade(surviving, gone)])
            .collect();
        town.ctx.g.world.humans[survivor]
            .bought
            .0
            .insert(ItemID::new("bread"), mixed);
        close(&mut town.ctx.g, site);
        budget(&town.ctx.g, 8, 2);
        let steps = settle(&mut town.ctx.g);
        let sweeps = town.ctx.g.read::<ClosureSweeps>();
        let pass = sweeps.meters.passes.last().unwrap();
        assert!(
            steps.len() as u64 <= pass.t_pass,
            "{} slices, {pass:?}",
            steps.len()
        );
        assert_eq!(pass.entity_records_examined[HUMANS], 512);
        for meter in &steps {
            assert_eq!(
                meter.settle_units,
                meter.human_slots_visited
                    + meter.company_slots_visited
                    + meter.entity_records_examined.iter().sum::<u32>()
                    + meter.cargo_records_released
            );
        }
        assert_eq!(
            town.ctx.g.world.humans[survivor].bought.0[&ItemID::new("bread")].len(),
            256
        );
    }

    #[test]
    fn p9b_restore_rejects_an_exhausted_pass_sequence_and_a_live_departed_vehicle() {
        use crate::transportation::{spawn_parked_vehicle, VehicleKind};
        let (mut town, ..) = census(3);
        let pos = town.ctx.g.world.humans.values().next().unwrap().trans.pos;
        let car = spawn_parked_vehicle(&mut town.ctx.g, VehicleKind::Car, pos).unwrap();
        for corrupt in 0..3 {
            let mut sim: Simulation =
                Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).unwrap();
            {
                let mut sweeps = sim.write::<ClosureSweeps>();
                match corrupt {
                    0 => sweeps.next_pass_id = u64::MAX,
                    1 => {
                        sweeps.next.cars.insert(car);
                    }
                    _ => sweeps.next_pass_id = u64::MAX - 1,
                }
            }
            let loads = Bincode::decode::<Simulation>(&Bincode::encode(&sim).unwrap()).is_ok();
            assert!(!loads, "case {corrupt}");
        }
    }

    #[test]
    fn p9b_the_last_pass_id_round_trips_and_advances() {
        let (mut town, site, _) = census(4);
        close(&mut town.ctx.g, site);
        town.ctx.g.write::<ClosureSweeps>().next_pass_id = u64::MAX - 2;
        budget(&town.ctx.g, 1, 1);
        assert_eq!(step(&mut town.ctx.g).pass, u64::MAX - 2);
        let mut resumed: Simulation =
            Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).unwrap();
        assert_eq!(resumed.read::<ClosureSweeps>().next_pass_id, 0);
        settle(&mut resumed);
        assert!(!crate::souls::lifecycle::site_settling(&resumed, site));
    }

    #[test]
    fn p9b_a_hostile_declared_count_is_refused_before_it_is_read() {
        // pass: None, then a batch whose maps and sets declare far more than the bytes hold.
        for (name, bytes) in [
            (
                "one count past the input",
                Bincode::encode(&(0u8, 1u64 << 40, 0u64, 0u64, 0u64)).unwrap(),
            ),
            ("counts that fit alone but not together", {
                // One departed soul, then a car count that is below the length of the input
                // but above what the soul left of it.
                let mut honest = ClosureSweeps::default();
                honest
                    .next
                    .departed
                    .insert(SoulID::Human(HumanID::default()));
                let mut bytes = Bincode::encode(&honest).unwrap();
                let at = Bincode::encode(&(0u8, 0u64, vec![SoulID::Human(HumanID::default())]))
                    .unwrap()
                    .len();
                assert_eq!(bytes[at], 0, "the car count");
                bytes[at] = bytes.len() as u8;
                bytes
            }),
        ] {
            let error = ClosureSweeps::decode(&bytes).err().expect(name);
            assert!(
                error.to_string().contains("exceeds the bytes present"),
                "{name}: {error}"
            );
        }
        // An honest resource still decodes.
        let honest = ClosureSweeps::default();
        let bytes = Bincode::encode(&honest).unwrap();
        assert!(ClosureSweeps::decode(&bytes).is_ok());
    }

    #[test]
    fn p9b_sweep_decode_rejects_duplicate_sites_and_departures() {
        // A bincode map and a Vec of (key, value) have the same wire format.
        let site = BuildingID::default();
        let soul = SoulID::Human(HumanID::default());
        for bytes in [
            Bincode::encode(&(0u8, vec![(site, geom::Vec3::ZERO); 2], 0u64, 0u64, 0u64)).unwrap(),
            Bincode::encode(&(0u8, 0u64, vec![soul; 2], 0u64, 0u64)).unwrap(),
        ] {
            let error = ClosureSweeps::decode(&bytes)
                .err()
                .expect("duplicate accepted");
            assert!(error.to_string().contains("duplicate"), "{error}");
        }
    }

    #[test]
    fn p9b_a_loaded_sweep_repeats_the_cache_purge_of_its_departed_souls() {
        let (mut town, site, ..) = tower();
        close(&mut town.ctx.g, site);
        let sim: Simulation = Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).unwrap();
        let sweeps = sim.read::<ClosureSweeps>();
        assert!(!sweeps.next.departed.is_empty());
        assert_eq!(sweeps.fresh_len(), sweeps.next.departed.len());
    }

    #[test]
    fn p9b_a_cached_food_store_is_forgotten_after_a_reload() {
        let (mut town, site, humans) = census(3);
        let holder = humans[0];
        town.ctx.g.world.humans[holder]
            .food
            .remember_store_for_test(site);
        assert!(town.ctx.g.world.humans[holder]
            .food
            .references_store(|id| id == site));
        close(&mut town.ctx.g, site);
        let mut resumed: Simulation =
            Bincode::decode(&Bincode::encode(&town.ctx.g).unwrap()).unwrap();
        assert!(resumed.world.humans[holder]
            .food
            .references_store(|id| id == site));
        settle(&mut resumed);
        assert!(!resumed.world.humans[holder]
            .food
            .references_store(|id| id == site));
    }

    /// The vacant home nearest to `from`, as the placement should choose it.
    fn nearest_vacant(sim: &Simulation, houses: &[BuildingID], from: BuildingID) -> BuildingID {
        use ordered_float::OrderedFloat;
        let map = sim.map();
        let door = map.get(from).unwrap().door_pos;
        *houses
            .iter()
            .filter(|&&house| house != from)
            .min_by_key(|&&house| {
                (
                    OrderedFloat(map.get(house).unwrap().door_pos.distance2(door)),
                    house,
                )
            })
            .unwrap()
    }

    #[test]
    fn p9b_evictees_move_to_the_nearest_vacant_home_not_the_lowest_id() {
        // A window of two vacant homes stands for a city whose index holds thousands.
        let _window = crate::souls::residence::tests_window::Narrowed::to(2);
        let mut town = Town::new(12);
        let houses = town.houses.clone();
        // A source whose nearest neighbour is not among the two lowest ids: an index cut by
        // building id cannot see it.
        let source = houses
            .iter()
            .copied()
            .rev()
            .find(|&house| {
                let near = nearest_vacant(&town.ctx.g, &houses, house);
                houses.iter().position(|&h| h == near).unwrap() >= 3
            })
            .expect("a house whose nearest neighbour is built late");
        let near = nearest_vacant(&town.ctx.g, &houses, source);
        let human = spawn_human(&mut town.ctx.g, source).unwrap();
        close(&mut town.ctx.g, source);
        let home = town.ctx.g.world.humans[human].home.house;
        assert_eq!(
            home, near,
            "the evictee did not take the nearest vacant home"
        );
        let meters = &town.ctx.g.read::<ClosureSweeps>().meters;
        assert!(
            meters.evictee_candidates_scanned <= 2,
            "{} candidates for a window of 2",
            meters.evictee_candidates_scanned
        );
    }

    #[test]
    fn p9b_a_window_of_skipped_homes_does_not_hide_a_valid_vacancy() {
        let _window = crate::souls::residence::tests_window::Narrowed::to(8);
        let mut town = Town::new(8);
        let houses = town.houses.clone();
        let source = houses[0];
        let human = spawn_human(&mut town.ctx.g, source).unwrap();
        {
            // The three homes after the source are abandoned: vacant, and never a destination.
            let mut residences = town.ctx.g.write::<crate::souls::residence::Residences>();
            for &house in &houses[1..=3] {
                residences.abandon_for_test(house);
            }
        }
        close(&mut town.ctx.g, source);
        assert!(
            town.ctx.g.get(human).is_some(),
            "the evictee departed although {} homes were free",
            houses.len() - 4
        );
        let home = town.ctx.g.world.humans[human].home.house;
        assert!(
            houses[4..].contains(&home),
            "the evictee was housed in a skipped home"
        );
    }
}
