# TRAM-STREET-f — finish TRAM-STREET: verification, measurement, notes

**Branch:** `tram-street` · base `origin/tram-street` = `ce959ba8` · this run adds `df8068a7`
(refund clamp) + this note. **Role:** developer.

The TRAM-STREET code was already complete (4a8858f3 per-site counters + ce959ba8 tram
conversion). What remained — per the review — was verification, measurement and notes, plus
one narrow code fix (the curb-bay refund). This run does exactly that, in the task's order.

---

## 1. What was verified (step 1)

Everything green on the branch code **before** any change — no compile error, no failing
test, so nothing needed fixing at step 1.

| Check | Command | Result |
|---|---|---|
| workspace check | `make check` (`cargo check --locked --workspace --tests --examples --features multiplayer`) | **green** |
| tram suite | `cargo test -p simulation --lib tram` | **84 passed, 1 ignored** |
| road-edit suite | `cargo test -p simulation --lib road_edit` | **35 passed** |

The 1 ignored tram test is `tram_a0_archived_save_gate` (needs the four external TR0 save
archives). The tram run includes the 10 `tests::tram_street::*` tests. Counts are post-fix;
pre-fix they were 83 / 34 — the +1 in each is the new refund test from step 2.

Evidence: `/var/tmp/egr-keep/tram-street/make-check.log`, `tests/suite-tram*.log`,
`tests/suite-road-edit*.log`.

## 2. Refund fix (step 2) — review finding, road_edit.rs:845-867

**The fix.** When the curb-bay refund exceeds the gross cost of the added lanes, the net cost
is clamped at 0 instead of being allowed to go negative. The rule is extracted into
`Government::net_curb_edit_cost` (`simulation/src/economy/government.rs`) and wired into
`prepare_upgrade` (`simulation/src/map/road_edit.rs`). Commit `df8068a7`.

**What the old code actually did — a correction to the review.** The review predicted the
overflow case would fail with `Rejection::CostOverflow`. Reading the arithmetic: the net was
`gross.inner().checked_sub(refund.inner())`, and `i64::checked_sub` fails only on i64
underflow, **not** on a negative result. So for a refund larger than the gross the old code
produced a **negative** net cost (the city would be billed in reverse), not `CostOverflow`.
The clamp (`saturating_sub(..).max(0)`) makes the intent explicit and removes the
negative-charge edge. The review's "safe failure" was safe, but for a different reason.

**Reachability — honest finding.** The review's literal "6 parking removed / 1 tram added"
case is **not reachable end-to-end** through the validated API:

- `validate_pattern_layout` caps existing curb parking at one lane per side (≤ 2 on a road),
  and a TramEdit's existing road must pass it;
- `validate_tram_options` requires exactly one Tram lane per side (both added, 4 cost units
  each) on top of the 50 $ setup.

So refund ≤ 2·u while gross ≥ 50 + 8·u (u = per-lane cost ≥ 1) for every road length — the
refund can never outgrow the gross on a legal conversion. The clamp is therefore **defensive
hardening**; it is tested at the arithmetic seam with the review's 6-parking / 1-tram numbers
rather than through a full edit.

**Red → green.** Test `a_curb_refund_over_the_gross_clamps_the_net_cost_to_zero`
(`road_edit.rs`). Written against the old `checked_sub` semantics first — it failed with
`Some(-10$)` (the negative-charge behaviour above) — then green after the clamp. Evidence:
`tests/red-refund-clamp.log`, `tests/green-refund-clamp.log`.

## 3. Design — how a built street keeps access (original task step 2)

Per `agent-docs/reviews/pi-tram-design-774e6efa07b5.md`, as implemented by ce959ba8:

- **Driving lanes stay** (keys/offsets unchanged) wherever a side keeps one — `prepare_curb_edit`'s
  keep/Retain logic. Cars reach a door by driving the inboard Driving lane, so access survives
  wherever the road keeps ≥ 1 Driving lane on the building's access side.
- **Walking lanes stay / are re-added** (mandatory in the tram layout), so pedestrians keep their
  existing crossings.
- **Tram lane is added** between Driving and Walking. `LaneKind::Tram` is not `vehicles()`, so
  cars are never routed onto the track.
- **Parking is removed by the pattern** (the tram layout carries none) — the only
  access-relevant loss — with an explicit, refundable effect: `displaced_bays` + `refund` on the
  preview and receipt (design option D2).
- **Driveway/curb crossings yield to trams:** a car enters/exits a driveway across the track only
  when no tram is on it or close enough to arrive first (`TransportGrid::tram_threat`;
  deterministic, order-independent `.any()`). No new mid-block crossings are created.
- **Pedestrians on a moved lane** wait / re-route (`RoadEditTraffic::reconcile` at commit) instead
  of being blocked forever — `verify_curb_handoff` returns early for tram edits.
- **Service routes:** Driving lanes are retained, so `verify_service_routes`' removed-driving set
  is empty for a same-width conversion and the guard no-ops; bus legs are still reported as before.

## 4. Per-site rejection counters + cycles (step 3)

Ran the `#[ignore]`d TRE0 candidate search
(`scenarios/tests/p8_tram.rs::p8_tram_street_candidate_search` → `find_candidates`) on the Lesce
slot at **both pins**. It runs the candidate search only — **no tapes, no scored arms**
(`p8_tram_tre0_record` / `p8_tram_tre0b_record` were **not** run).

Pins, sha256-verified against the TRAM-TRE0b manifest:

- **08:00 pin** — source slot `lesce_town` (clock day 6 08:00), zip `02747fff…`,
  `/var/tmp/egr-keep/tram-tre0/slot`.
- **day 7 03:00 pin** — quiet-hour copy, zip `63c7be28…`,
  `/var/tmp/egr-keep/tram-street/before/day7-0300`.

### Per-site rejection table

Each row is `count  site (Rejection)` — the number of roads whose first refusal landed there.

**08:00 pin** — `roads=234 served=6 convertible=42 cycles=2 candidates=1`

```
SITE  117  prepare_curb_edit:building_overlap (BuildingOverlap)
SITE    1  prepare_curb_edit:prepare_road_replacement (LandDenied(ProtectedGateway))
SITE    1  prepare_curb_edit:prepare_road_replacement (LandDenied(Unowned(LandTileId { x: 4, y: 7 })))
SITE    1  prepare_curb_edit:prepare_road_replacement (TramClearance)
SITE   20  prepare_curb_edit:prepare_road_replacement (TramJunctionPolicy)
SITE    2  prepare_curb_edit:road_overlap (RoadOverlap)
SITE   31  preview_tram_edit:tram_pattern(no outer Walking or <2 lanes a side) (InvalidRoadPattern)
SITE    4  untagged (LandDenied(ProtectedGateway))
SITE    9  verify_direction_handoff:vehicle_on_changed_lane_or_turn (BusyConflict)
```

**day 7 03:00 pin** — `roads=234 served=6 convertible=27 cycles=0 candidates=0`

```
SITE  117  prepare_curb_edit:building_overlap (BuildingOverlap)
SITE    1  prepare_curb_edit:prepare_road_replacement (LandDenied(ProtectedGateway))
SITE    1  prepare_curb_edit:prepare_road_replacement (LandDenied(Unowned(LandTileId { x: 4, y: 7 })))
SITE    1  prepare_curb_edit:prepare_road_replacement (TramClearance)
SITE   20  prepare_curb_edit:prepare_road_replacement (TramJunctionPolicy)
SITE    1  prepare_curb_edit:road_overlap (RoadOverlap)
SITE   31  preview_tram_edit:tram_pattern(no outer Walking or <2 lanes a side) (InvalidRoadPattern)
SITE    4  untagged (LandDenied(ProtectedGateway))
SITE   25  verify_direction_handoff:vehicle_on_changed_lane_or_turn (BusyConflict)
```

The blanket `check_tram_conversion:connected_buildings` refusal that dominated the step-1
baseline (147 roads at 08:00, evidence in `before/table-day1-0800.txt`) is gone; the dominant
remaining refusal is the geometric `building_overlap` (117).

### Cycles found

- **08:00 pin:** 42 convertible roads → 2-core → **2 cycles**, thinned to **1 candidate** (id 0):
  a 6-road loop (RoadID 211, 59, 220, 221, 212, 213), length 1016.0 m, 53 proxy buildings,
  5 stop sites.
- **day 7 03:00 pin:** 27 convertible roads → **0 cycles**, 0 candidates.

Why the pins differ: the quiet-hour copy is *not* quieter in this slot — the manifest records
**96** in-flight vehicles at day 7 03:00 vs **44** at the 08:00 source (the quiet-hour criterion
was not met, `criterion_met=false`). The extra live vehicles raise `vehicle_on_changed_lane_or_turn`
conflicts (25 vs 9), shrinking the convertible set (27 vs 42) so no closed loop remains.

Reproduction check: my runs reproduce the previous executor's `after/` search JSON **exactly**
(both pins, every field) — the refund fix is scenario/search-neutral.

## 5. Kept-refused cases

Conversion is still refused, by design, where access truly cannot be kept or geometry forbids it:

- **`building_overlap` (117, both pins)** — the wider carriageway would run into a building.
  Lot-house streets built up to their lots (curb-line frontage) cannot take the track; this is a
  geometry limit, not an access one. Tested (`tram_street.rs` lot-house refusal); setback houses
  are the accepted case. This is the practical face of design **R1** (no-crossing).
- **`active_service_apron`** — a commissioned fire/service apron reaches the carriageway across
  the strip the track takes and cannot be rerouted automatically. Design **R2**. Tested.
- **`building_without_driving_lane`** — a layout with no Driving lane would cut attached
  buildings off. Tested.
- **`stop_loses_service`** — a stop berthed on the converted road, or within junction reach
  (`TRAM_JUNCTION_REACH`) of an end junction, would lose its berth. (Narrowed from the old
  every-arm-of-both-end-junctions scan.)
- **`tram_pattern` InvalidRoadPattern (31)** — a side with no outer Walking lane or < 2 lanes
  cannot host the tram layout.
- **`TramJunctionPolicy` (20), `LandDenied` (6), `road_overlap` (2/1), `TramClearance` (1)** —
  junction policy, protected-gateway/unowned land, road overlap, tram clearance.
- Untouched correctness refusals still stand: roundabout / rail-arm / walking-path-arm junctions,
  `local_one_way`, parking-lot-protected roads, occupied junctions.

## 6. Gates (step 4)

- **`make determinism`: PASS** — resumed and uninterrupted runs matched; the PathPark city
  (driveways, property parking) resumed identically tick by tick; both runs matched at every
  checkpoint and the final tick.
- **`scenarios all --twice --hashes`: PASS** (EXIT=0) — every scenario matched across both runs
  at every checkpoint and the final tick.
- **Hash diff vs base `488a5a35`: none.** I generated the 488a5a35 baseline in a throwaway
  worktree (`scenarios all --hashes`) and compared run:1 against HEAD run:1: **561 / 561
  scenario-tick entries byte-identical** (projection + every component hash). This matches the
  task's expectation ("none unless a scenario converts a built street"): no `scenarios all`
  scenario runs a tram or applies a TramEdit, and every ce959ba8 change is either TramEdit-gated
  or a pure-read `tram_threat` no-op when no trams are present.
- My HEAD scenario hashes are also **byte-identical** to the previous executor's ce959ba8 run
  (`hashes-head.jsonl`), independently confirming the refund fix changes no scenario.

Evidence: `final/determinism.log`, `final/scenarios-head.{log,jsonl}`,
`final/scenarios-base.{log,jsonl}`.

## 7. Review's open Low items NOT fixed (left for the Codex review)

Deliberately left, per the task:

1. **Junction-reach 22.2 m heuristic boundary** (`road_edit.rs`, `TRAM_JUNCTION_REACH = 15.0 + 2*3.6`):
   the berth-margin (15 m) and carriageway-widening (3.6 m a side) claims are asserted in a
   comment, not derived from `ServiceMode::berth_limits` / pattern width at the call site. Tests
   cover 16 m (refuse) and 70 m (keep) but not the boundary.
2. **Driveway wait without max-wait under continuous trams** (`vehicle.rs`): `tram_threat` is
   checked at the Held→Entering transition and at the exit crossing; under continuous tram traffic
   a driveway car can wait indefinitely (no starvation counter / max-wait) — livelock is possible
   in principle.
3. **`DrivewayBlocker::ReceivingSpace` naming** (`vehicle.rs`): a tram threat is reported as
   `ReceivingSpace` (destination space occupied); a distinct `TramApproaching` blocker would make
   HUD/diagnostics honest.

Also left (diagnostic-only, determinism-safe, not in the task's fix list): the `site()` /
`take_rejection_site()` thread-local misattribution edge (`road_edit.rs:20-36`) and the
`"untagged"` fallback for sites not wrapped in `site()` (`p8_tram.rs:364-368`).

## 8. Evidence index

`/var/tmp/egr-keep/tram-street/`:

- **This run:** `make-check.log`; `tests/suite-tram*.log`, `tests/suite-road-edit*.log`,
  `tests/red-refund-clamp.log`, `tests/green-refund-clamp.log`; `final/determinism.log`,
  `final/scenarios-head.{log,jsonl}`, `final/scenarios-base.{log,jsonl}`,
  `final/search-day{1-0800,7-0300}.json`, `final/test-search-*.log`.
- **Prior runs (context):** `before/` (step-1 baseline tables + search JSON at the blanket-rejection
  state), `after/` (previous executor's ce959ba8 search JSON), `hashes-head.jsonl` +
  `scenarios-head.log` + `determinism.log` (previous executor's ce959ba8 gates).