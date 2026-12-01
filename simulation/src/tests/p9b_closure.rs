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
use crate::transportation::Location;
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

    /// The real closure path: map flip, remnant record and queued departures, with the
    /// settlement of references still pending. This is the state a save can contain.
    fn ruin(&mut self) {
        let cause = crate::souls::demolition::SiteRemnantCause::Decline;
        crate::souls::demolition::ruin_site(&mut self.ctx.g, self.site, cause).unwrap();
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
    fx.tick_routers();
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
    fx.tick_routers();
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
