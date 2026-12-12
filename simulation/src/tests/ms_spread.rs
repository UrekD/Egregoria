//! MS-PLAN part B1: the race-key spread for shops (`market.rs`) and parks (`leisure.rs`).
//!
//! The class keys (throttle, fill, preferred) keep their rank above the race key; only the
//! distance component of the sort becomes `mode_choice::race_key`. Distribution assertions
//! carry generous bounds: `neglog`/`exp` are Q16 table interpolations and `exp_q16` clamps at
//! `d/τ = 16`, where distant keys saturate and can collide (the item-ID tie-break decides).

use super::TestCtx;
use crate::economy::{BasketRequest, Market};
use crate::map::{BuildingID, BuildingKind, Map, ProjectFilter, ProjectKind};
use crate::map_dynamic::mode_choice::{self, CityExtent, DestKind};
use crate::map_dynamic::{BuildingInfos, ElectricityFlow, WalkingReach};
use crate::souls::desire::ParkChoices;
use crate::souls::household::HouseholdClaims;
use crate::transportation::Location;
use crate::world::CompanyID;
use crate::{HumanID, SoulID};
use geom::{vec2, vec3, OBB, Vec2, Vec3};
use prototypes::{GoodsCompanyID, ItemID};
use slotmapd::Key;
use std::collections::BTreeMap;

/// τ used by the spread tests: the frozen shop/park multiplier proposal at a 1 km r_rms.
const TAU: f32 = 300.0;
fn groceries() -> ItemID {
    ItemID::new("groceries")
}

fn company_soul(n: u64) -> SoulID {
    SoulID::GoodsCompany(CompanyID::from(slotmapd::KeyData::from_ffi(n)))
}

fn fake_building(n: u64) -> BuildingID {
    BuildingID::from(slotmapd::KeyData::from_ffi(n))
}

fn shopper(n: u64) -> HumanID {
    HumanID::from(slotmapd::KeyData::from_ffi(n))
}

fn request(staples: u32) -> BasketRequest {
    BasketRequest {
        staples,
        ..Default::default()
    }
}

/// A market with one stocked grocery shelf per distance, `sellers[i]` at `distances[i]` from
/// the origin `(0, 0)`. The shelves never run empty, so no class key but the race decides.
fn shop_market(distances: &[f32]) -> (TestCtx, Vec<SoulID>) {
    let test = TestCtx::new_fast();
    let groceries = groceries();
    let mut market = test.g.write::<Market>();
    let sellers: Vec<SoulID> = distances
        .iter()
        .enumerate()
        .map(|(i, &d)| {
            let seller = company_soul(1 + i as u64);
            market.produce(seller, groceries, 1_000_000);
            market.sell(seller, Vec2::new(d, 0.0), groceries, 1_000_000, 1_000_000);
            seller
        })
        .collect();
    drop(market);
    (test, sellers)
}

/// `n` shoppers pick a basket each, at distinct ticks so the per-tick throttle never bites.
/// `attract(seller)` is the seller's Huff attractiveness in Q8 (MS-B1 addendum).
fn picks(
    test: &mut TestCtx,
    sellers: &[SoulID],
    n: usize,
    radius: f32,
    tau: f32,
    attract: impl Fn(SoulID) -> u32,
) -> Vec<SoulID> {
    let mut market = test.g.write::<Market>();
    (0..n as u64)
        .map(|i| {
            market
                .reserve_basket(
                    shopper(1000 + i),
                    Vec2::ZERO,
                    radius,
                    request(4),
                    i,
                    tau,
                    &attract,
                    |_| Some(fake_building(i)),
                )
                .unwrap_or_else(|e| panic!("shop {i} reservation failed: {e:?}"))
                .0
                .seller
        })
        .inspect(|seller| {
            assert!(
                sellers.contains(seller),
                "picked a seller that has no shelf"
            )
        })
        .collect()
}

/// 1. Three shops at 100/300/600 m with τ = 300 m spread beyond the nearest (weights
///    e⁰ : e⁻¹ : e⁻² ≈ 59/30/11 %). Before B1 the nearest won 100 %.
#[test]
fn b1_shop_choice_spreads_beyond_nearest() {
    let distances = [100.0, 300.0, 600.0];
    let (mut test, sellers) = shop_market(&distances);
    let picks = picks(&mut test, &sellers, 200, 700.0, TAU, |_| 256);
    let nearest = picks.iter().filter(|&&s| s == sellers[0]).count();
    let middle = picks.iter().filter(|&&s| s == sellers[1]).count();
    let far = picks.iter().filter(|&&s| s == sellers[2]).count();
    assert!(
        nearest < 140,
        "the nearest shop took {nearest}/200, it must give room to the race"
    );
    assert!(middle >= 1, "the 300 m shop was never picked");
    assert!(far >= 1, "the 600 m shop was never picked");
}

/// 2. Forty stocked shops within ~300 m: the picks must not be confined to the nearest 16.
#[test]
fn b1_dense_core_spreads() {
    let distances: Vec<f32> = (0..40u32)
        .map(|i| {
            let at = vec2((i % 8) as f32 * 35.0, (i / 8) as f32 * 35.0);
            (at.x * at.x + at.y * at.y).sqrt()
        })
        .collect();
    let (mut test, sellers) = shop_market(&distances);
    let mut by_distance: Vec<(f32, SoulID)> = distances
        .iter()
        .copied()
        .zip(sellers.iter().copied())
        .collect();
    by_distance.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let core: Vec<SoulID> = by_distance.iter().take(16).map(|&(_, s)| s).collect();
    let picks = picks(&mut test, &sellers, 200, 400.0, TAU, |_| 256);
    let outside = picks
        .iter()
        .filter(|&&s| !core.contains(&s))
        .count();
    assert!(
        outside >= 1,
        "all 200 picks stayed inside the nearest 16 of 40 shops"
    );
}

/// 3. Class semantics: a full shelf outranks the race key, so the nearer but short shop loses.
#[test]
fn b1_short_stock_prefers_fuller_shelf() {
    let test = TestCtx::new_fast();
    let groceries = groceries();
    let (near, far) = (company_soul(1), company_soul(2));
    let mut market = test.g.write::<Market>();
    market.produce(near, groceries, 1);
    market.sell(near, vec2(100.0, 0.0), groceries, 1, 1);
    market.produce(far, groceries, 4);
    market.sell(far, vec2(300.0, 0.0), groceries, 4, 4);
    let (basket, _) = market
        .reserve_basket(shopper(7), Vec2::ZERO, 600.0, request(4), 0, TAU, |_| 256, |_| {
            Some(fake_building(7))
        })
        .unwrap();
    assert_eq!(
        basket.seller, far,
        "the fuller shelf must win over the nearer short one"
    );
}

/// 4. The zones2 MX gate: a preferred mixed-use store is still first, at any distance.
#[test]
fn b1_preferred_mixed_use_store_still_first() {
    let (mut test, sellers) = shop_market(&[100.0, 600.0]);
    let (near, preferred) = (sellers[0], sellers[1]);
    let mut market = test.g.write::<Market>();
    let (basket, _) = market
        .reserve_basket_preferred(
            shopper(9),
            Vec2::ZERO,
            700.0,
            request(4),
            0,
            TAU,
            |_| 256,
            Some(preferred),
            true,
            |_| Some(fake_building(9)),
        )
        .unwrap();
    assert_eq!(
        basket.seller, preferred,
        "the preferred store must stay first regardless of the race key"
    );
    let _ = near;
}

/// 5. The route preflight keeps its order: an unreachable nearer shop is skipped, the race
///    order does not pre-check routes.
#[test]
fn b1_unreachable_candidate_skipped() {
    let (mut test, sellers) = shop_market(&[100.0, 300.0]);
    let (near, far) = (sellers[0], sellers[1]);
    let mut market = test.g.write::<Market>();
    let (basket, _) = market
        .reserve_basket(shopper(11), Vec2::ZERO, 600.0, request(4), 0, TAU, |_| 256, |seller| {
            (seller == far).then_some(fake_building(11))
        })
        .unwrap();
    assert_eq!(basket.seller, far, "the unreachable near shop was picked");
    let _ = near;
}

/// 6. F22: there is no candidate cap — the 17th nearest reachable store is still found.
#[test]
fn b1_seventeenth_reachable_store_still_found() {
    let distances: Vec<f32> = (1..=20).map(|i| 50.0 * i as f32).collect();
    let (mut test, sellers) = shop_market(&distances);
    let seventeenth = sellers[16];
    let mut market = test.g.write::<Market>();
    let (basket, _) = market
        .reserve_basket(shopper(13), Vec2::ZERO, 1200.0, request(4), 0, TAU, |_| 256, |seller| {
            (seller == seventeenth).then_some(fake_building(13))
        })
        .unwrap();
    assert_eq!(
        basket.seller, seventeenth,
        "the 17th reachable store must still be found"
    );
}

// ---------------------------------------------------------------------------------------------
// Parks.
// ---------------------------------------------------------------------------------------------

/// A fixture street with a house and one staffed park per x, as in the p9b leisure fixture.
fn park_fixture() -> (TestCtx, HumanID, Vec3) {
    let mut ctx = TestCtx::new();
    ctx.build_roads(&[vec3(75., 100., 0.), vec3(450., 100., 0.)]);
    let home = ctx.build_house_near(vec2(110., 120.));
    let human = crate::souls::human::spawn_human(&mut ctx.g, home).unwrap();
    let origin = ctx.g.world.humans[human].trans.pos;
    (ctx, human, origin)
}

fn park_at(ctx: &mut TestCtx, x: f32) -> BuildingID {
    let ProjectKind::Road(road) = ctx
        .g
        .map()
        .project(vec3(x, 100., 0.), 2., ProjectFilter::ROAD)
        .kind
    else {
        panic!("no frontage on the fixture street at x = {x}");
    };
    let proto = GoodsCompanyID::new("park").prototype();
    let kind = BuildingKind::GoodsCompany(proto.id);
    let building = ctx
        .g
        .map_mut()
        .build_special_building(
            &OBB::new(vec2(x, 145.), Vec2::X, 20., 20.),
            kind,
            proto.bgen,
            None,
            Some(road),
        )
        .unwrap();
    crate::souls::growth::on_growable_placed(&ctx.g, building, kind);
    crate::souls::add_souls_to_empty_buildings(&mut ctx.g);
    let Some(SoulID::GoodsCompany(company)) = ctx.g.read::<BuildingInfos>().owner(building) else {
        panic!("the park has no company");
    };
    // A park runs on its staff: fill the roster so its capacity is positive.
    let staff = ctx.g.world.companies[company].comp.max_workers as usize;
    ctx.g.world.companies[company].workers.0 = vec![HumanID::default(); staff];
    building
}

fn claim(
    ctx: &TestCtx,
    origin: Vec3,
    speed: f32,
    seed: u64,
    tau: f32,
) -> Option<BuildingID> {
    let (world, resources) = (ctx.g.world(), &ctx.g.resources);
    let choices = ParkChoices {
        companies: &world.companies,
        map: &resources.read::<Map>(),
        infos: &resources.read::<BuildingInfos>(),
        electricity: &resources.read::<ElectricityFlow>(),
        walk_distances: Default::default(),
    };
    choices.claim(
        &resources.read::<HouseholdClaims>(),
        &mut resources.write::<WalkingReach>(),
        origin,
        speed,
        &Location::Outside,
        seed,
        tau,
    )
}

/// 7. Parks spread inside the catchment: three parks a short walk apart (≈ 30/80/125 m) with
///    τ = 120 m are all picked over 200 seeded claims.
#[test]
fn b1_park_choice_spreads_within_catchment() {
    let (mut ctx, human, origin) = park_fixture();
    let speed = 1.2;
    ctx.g.world.edit_human(human, |h| h.pedestrian.walking_speed = speed);
    let parks: Vec<BuildingID> = [140.0, 185.0, 230.0]
        .iter()
        .map(|&x| park_at(&mut ctx, x))
        .collect();
    let tau = 120.0;
    let mut counts = [0usize; 3];
    for seed in 0..200u64 {
        let picked = claim(&ctx, origin, speed, seed, tau);
        let index = parks
            .iter()
            .position(|&p| p == picked.unwrap_or_else(|| panic!("seed {seed} claimed nothing")));
        counts[index.expect("the claimed park is a fixture park")] += 1;
    }
    assert!(
        counts[0] < 180,
        "the nearest park took {}/200 claims",
        counts[0]
    );
    assert!(counts[1] >= 1, "the middle park was never claimed");
    assert!(counts[2] >= 1, "the far park was never claimed");
}

/// 8. H7: a park beyond the catchment (`reach.min(park_radius)`) is never chosen, however
///    flat the race key is.
#[test]
fn b1_park_beyond_catchment_never_chosen() {
    let (mut ctx, human, origin) = park_fixture();
    let speed = 1.2;
    ctx.g.world.edit_human(human, |h| h.pedestrian.walking_speed = speed);
    let (near, beyond) = (park_at(&mut ctx, 160.0), park_at(&mut ctx, 445.0));
    // A huge τ makes the race nearly uniform: only the catchment filter can keep `beyond` out.
    for seed in 0..100u64 {
        let picked = claim(&ctx, origin, speed, seed, 10_000.0);
        assert_ne!(picked, Some(beyond), "seed {seed} claimed the beyond-catchment park");
        assert_eq!(picked, Some(near), "seed {seed} claimed something else");
    }
    let _ = near;
}

/// 9. The τ floor: an empty extent (r_rms = 0, a new or tiny town) clamps τ to 120 m and the
///    race stays local.
#[test]
fn b1_tau_floor_keeps_small_town_local() {
    let empty = CityExtent::default();
    assert_eq!(mode_choice::tau(&empty, DestKind::Park), 120.0);
    assert_eq!(mode_choice::tau(&empty, DestKind::Shop), 120.0);
    // Shops at 100/300/600 m with the 120 m floor: shares ≈ 83/16/1 %, still mostly local.
    let (mut test, sellers) = shop_market(&[100.0, 300.0, 600.0]);
    let picks = picks(&mut test, &sellers, 200, 700.0, 120.0, |_| 256);
    let nearest = picks.iter().filter(|&&s| s == sellers[0]).count();
    assert!(
        nearest > 120,
        "at the τ floor the nearest shop took only {nearest}/200"
    );
}

/// 10. Determinism and the tie-break: the same seed picks the same shop, and when saturated
///     race keys collide (`d ≥ 16·τ` pins `exp_q16`), the item ID decides.
#[test]
fn b1_same_seed_same_choice() {
    let (mut test, sellers) = shop_market(&[100.0, 300.0]);
    let buyer = shopper(21);
    let first = {
        let mut market = test.g.write::<Market>();
        market
            .reserve_basket(buyer, Vec2::ZERO, 600.0, request(4), 10, TAU, |_| 256, |_| {
                Some(fake_building(21))
            })
            .unwrap()
            .0
            .seller
    };
    // Move the tick on (clearing the per-tick throttle) and come back to the same seed.
    {
        let mut market = test.g.write::<Market>();
        market
            .reserve_basket(buyer, Vec2::ZERO, 600.0, request(4), 11, TAU, |_| 256, |_| {
                Some(fake_building(21))
            })
            .unwrap();
    }
    let again = {
        let mut market = test.g.write::<Market>();
        market
            .reserve_basket(buyer, Vec2::ZERO, 600.0, request(4), 10, TAU, |_| 256, |_| {
                Some(fake_building(21))
            })
            .unwrap()
            .0
            .seller
    };
    assert_eq!(first, again, "the same seed must pick the same shop");
    let _ = sellers;
}

#[test]
fn b1_equal_race_keys_order_by_item_id() {
    // Force the saturation regime (d ≥ 16·τ) and find two sellers whose hashed draws give the
    // same negative log: their race keys collide and the item-ID tie-break must decide.
    let buyer = shopper(31);
    let seed = mode_choice::mixed_hash((buyer, 7u64));
    let tau = 100.0;
    let d = 5000.0;
    let mut seen: BTreeMap<u32, SoulID> = BTreeMap::new();
    let mut pair = None;
    for n in 0..100_000u64 {
        let seller = company_soul(1 + n);
        let item = seller_item_bits(seller);
        let draw = mode_choice::mixed_hash((seed, item)) >> 32;
        let neglog = mode_choice::neglog_q16(draw + 1);
        if let Some(&other) = seen.get(&neglog) {
            pair = Some((other, seller));
            break;
        }
        seen.insert(neglog, seller);
    }
    let (a, b) = pair.expect("no two of 100 000 sellers collide — impossible in practice");
    // A fresh market with exactly these two sellers at the same saturated distance.
    let test = TestCtx::new_fast();
    let groceries = groceries();
    let mut market = test.g.write::<Market>();
    for &seller in &[a, b] {
        market.produce(seller, groceries, 100);
        market.sell(seller, vec2(d, 0.0), groceries, 100, 100);
    }
    let key_a = mode_choice::race_key(seed, seller_item_bits(a), d, tau);
    let key_b = mode_choice::race_key(seed, seller_item_bits(b), d, tau);
    assert_eq!(key_a, key_b, "the fixture must force colliding keys");
    let (basket, _) = market
        .reserve_basket(buyer, Vec2::ZERO, 6000.0, request(4), 7, tau, |_| 256, |_| {
            Some(fake_building(31))
        })
        .unwrap();
    let smaller = if a < b { a } else { b };
    assert_eq!(basket.seller, smaller, "colliding race keys must order by item ID");
}

/// The market's race item for a seller, mirrored from `market.rs` (the SoulID bits).
fn seller_item_bits(seller: SoulID) -> u64 {
    match seller {
        SoulID::Human(id) => id.data().as_ffi(),
        SoulID::GoodsCompany(id) => id.data().as_ffi(),
        SoulID::FreightStation(id) => id.data().as_ffi(),
    }
}

// ---------------------------------------------------------------------------------------------
// MS-B1 addendum: Huff attractiveness weighting (weight A·e^(−d/τ)).
// ---------------------------------------------------------------------------------------------

/// 11. Two shops at the same distance, A=1 vs A=3: the bigger one takes the 3/4 share
///     ([0.65, 0.85] over 400 seeded shoppers). Before the addendum the race was unweighted
///     and the share was 1/2.
#[test]
fn b1_equal_distance_bigger_shop_wins_share() {
    let (mut test, sellers) = shop_market(&[200.0, 200.0]);
    let big = sellers[1];
    let picks = picks(&mut test, &sellers, 400, 400.0, TAU, |seller| {
        if seller == big {
            768
        } else {
            256
        }
    });
    let big_picks = picks.iter().filter(|&&s| s == big).count();
    assert!(
        (260..=340).contains(&big_picks),
        "the A=3 shop took {big_picks}/400, expected the 3/4 share [260, 340]"
    );
}

/// 12. A big shop (A=3) two τ further away still gets a non-trivial share: weights
///     1 : 3e⁻² ≈ 1 : 0.41 give it ≈ 29 %, well above the unweighted 11 %.
#[test]
fn b1_big_shop_two_tau_further_still_shares() {
    let (mut test, sellers) = shop_market(&[0.0, 2.0 * TAU]);
    let (_, big) = (sellers[0], sellers[1]);
    let picks = picks(&mut test, &sellers, 400, 3.0 * TAU, TAU, |seller| {
        if seller == big {
            768
        } else {
            256
        }
    });
    let big_picks = picks.iter().filter(|&&s| s == big).count();
    assert!(
        (60..=180).contains(&big_picks),
        "the A=3 shop at 2τ took {big_picks}/400, expected ≈29 % [60, 180]"
    );
}

/// 14. Park attractiveness (MS-B1 addendum): a half-staffed park — capacity 100 of the
///     reference 200, so A = 0.5 — loses the race to the fully staffed park at x = 140
///     beyond its distance weight alone. Over 400 seeded claims the fully staffed park
///     takes the weighted share of the two door distances (≈ 3/4 here); before the
///     addendum the unweighted race gave it clearly less.
#[test]
fn b1_park_capacity_weights_the_race() {
    let (mut ctx, human, origin) = park_fixture();
    let speed = 1.2;
    ctx.g.world.edit_human(human, |h| h.pedestrian.walking_speed = speed);
    let full = park_at(&mut ctx, 140.0);
    let half = park_at(&mut ctx, 185.0);
    let Some(SoulID::GoodsCompany(company)) = ctx.g.read::<BuildingInfos>().owner(half) else {
        panic!("the park has no company");
    };
    // A park runs on its staff: halve the roster, so its capacity is 100 of 200.
    let staff = ctx.g.world.companies[company].comp.max_workers as usize / 2;
    ctx.g.world.companies[company].workers.0 = vec![HumanID::default(); staff];
    // The expected share from the true door distances (the Q16 kernel tracks them closely).
    let tau = 120.0;
    let door_distance = |b: BuildingID| origin.distance(ctx.g.map().get(b).unwrap().door_pos);
    let w_full = (-door_distance(full) / tau).exp();
    let w_half = 0.5 * (-door_distance(half) / tau).exp();
    let expected = w_full / (w_full + w_half);
    let unweighted = w_full / (w_full + (-door_distance(half) / tau).exp());
    assert!(
        expected - unweighted > 0.10,
        "the fixture must separate the weighted ({expected:.2}) from the unweighted ({unweighted:.2}) share"
    );
    let mut counts = [0usize; 2];
    for seed in 0..400u64 {
        let picked = claim(&ctx, origin, speed, seed, tau);
        let index = [full, half]
            .iter()
            .position(|&p| p == picked.unwrap_or_else(|| panic!("seed {seed} claimed nothing")))
            .expect("the claimed park is a fixture park");
        counts[index] += 1;
    }
    let share = counts[0] as f32 / 400.0;
    assert!(
        (expected as f32 - 0.09..=expected as f32 + 0.09).contains(&share),
        "the fully staffed park took {}/400 claims (share {share:.2}), expected the weighted {expected:.2} ± 0.09; the unweighted race would give {unweighted:.2}",
        counts[0]
    );
}

/// 13. Kernel invariants: the reference attractiveness (Q8 256, A=1) reproduces the plain
///     `race_key` exactly, and a tiny attractiveness saturates the key (saturated keys
///     collide and order by the item-ID tie-break).
#[test]
fn b1_reference_attractiveness_is_unweighted_race() {
    for &(seed, item, d, tau) in &[
        (7u64, 3u64, 150.0, 300.0),
        (0, 0, 0.0, 120.0),
        (99, 12345, 600.0, 120.0),
        (1, 2, 4800.0, 300.0), // d/τ = 16: the exp_q16 clamp
    ] {
        assert_eq!(
            mode_choice::race_key_weighted(seed, item, d, tau, 256),
            mode_choice::race_key(seed, item, d, tau),
            "A=1 must be exactly the unweighted race"
        );
    }
    let saturated = (0..1000u64)
        .any(|seed| mode_choice::race_key_weighted(seed, 3, 4800.0, 300.0, 1) == u64::MAX);
    assert!(
        saturated,
        "no seed of 1000 saturated the weighted key — the u64 saturation path is dead"
    );
}