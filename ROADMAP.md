# Egregoria roadmap

Egregoria is an indie city builder focused on the socio-economy of a city: every resident is a
simulated individual whose choices drive demand, growth, transport and services. This page says
where the game is today and what comes next. For the full history of every release see
[CHANGELOG.md](CHANGELOG.md); for the milestone-by-milestone development history with screenshots
see [docs/MILESTONES.md](docs/MILESTONES.md).

## Where the game is today — v0.16.1 (Done)

- **Corner and terrace buildings.** A lot that faces two streets draws a corner building turned
  toward both frontages, and a medium-density residential lot whose frontage fits exactly by the
  row-house widths draws a terrace of houses. Neighbouring buildings in a block prefer the same
  architectural style. The update adds 184 building models. (Done)
- **Night window lights.** Buildings light up after dark: window panes glow with warm interior
  light, more panes light up as the night deepens, and the same building lights the same way in
  every session. (Done)
- **Fire service improvements.** Fire stations in cities saved before v0.16 are fully staffed when
  the city loads. Fire engines stop at the roadside on the fire's street instead of needing a
  station-sized bay, so fires along fully built streets get a truck, and crews hold coverage past
  the morning shift change until the replacement pair arrives. (Done)
- **Road repair quotes.** The curb quote in the repair window names the proposed parking and
  sidewalk sides and which sides the edit keeps, lane preview stripes follow the road's bends, and
  the parking picker only offers sides that have a driving lane. The quote refreshes when buildings
  or lots beside the road change. (Done)
- **Partial road batches.** A road batch with some invalid links builds and charges the valid part
  instead of failing as a whole. (Done)
- **Multiplayer fixes.** A rejected map import no longer stalls the replay, peer calendar edits stay
  local, and clean disconnects happen on connection close. (Done)
- **Legacy fleet cleanup.** Cities saved with v0.14.x or v0.15.x reconcile legacy garbage fleets and
  ambulances on load. (Done)
- **Rail and transit fixes.** Trains scan the lane right after a switch for occupancy even at the
  edge of the braking distance, and transit trip planning keeps an impossible walk impossible
  instead of treating an unreachable stop as walkable. (Done)
- **Bigger maps.** The Large map preset offers the largest map your GPU can draw — 64 chunks per
  side on most machines, up to 80 where the GPU allows — instead of offering 80 and then refusing
  it. (Done)
- **Stability and usability.** The game starts and stays usable on tiny or minimized windows, finds
  its assets no matter where it was launched from, migrated cities can create saves again, lamp
  lighting resets correctly between cities, ground coverage previews draw at full height, and the
  zoning preview keeps drawing retained strokes while a batch is in flight. (Done)
- **Known limits, stated plainly.** Automatic infill decoration (fences and similar pieces between
  roads and lots) is not drawn in any city yet, and trip planning measures the cost of walking,
  driving and transit but does not yet rank a single trip across all three modes. Both are scheduled
  for v0.17. (Not done in v0.16.1)

## Release plan

Order and rough size are given per release — S is a small set of fixes, M a focused feature set, L
a large one. No calendar dates are promised, and playtesting and feedback may reorder the list.

### v0.17 — Shape neighbourhoods (size M)

The fabric of the city: filling in blocks, giving players district control, and finishing what
v0.16.0/v0.16.1 started.

- **Infill decoration drawn** (In progress). The fences, hedges and other pieces that fill the
  gaps between roads and lots finally appear in generated and hand-built cities alike.
- **Fire dispatch continuation** (In progress). Roadside fire stops save and load cleanly, station
  bays and crew overtime behave, and the follow-up fixes from the v0.16.1 fire work land.
- **Districts** (Planned). Paint and name districts, and apply the first live policies — a
  street-parking ban and a district tax delta — from a district panel.
- **Street trams** (Planned). Trams run on street tracks; they stay an option while they are tuned.
- **Solar farms** (Planned). A power option with no fuel and no pollution.
- **Footpaths and modular fire bays** (Planned). More footpath options and crosswalks, and fire
  stations that grow bay by bay.
- **Shop and park variety** (Planned). More shop types and small parks spread through commercial
  zones, and assorted malls arrive.
- **Mini-roundabouts and wider-street limits** (Planned). Smaller intersections for tight grids,
  and a limit on how much one wide-street batch can change.
- **Fields and log yards** (Planned). Farm fields and fenced log yards appear outside the urban
  area — the first step of a generic area tool.
- **Lot yards, stage 1** (Planned). Buildings grow simple yard plates, lot props and roadside fill
  so blocks stop looking empty.
- **Longer trains** (Planned). Train lengths with matching manifests.
- **Mode choice, started** (Planned). Trip planning begins to rank walking, driving and transit by
  their measured costs; the wiring is completed in v0.18.
- **Police groundwork** (Planned). Early work toward dispatched police patrols.

### v0.18 — Looks and control (size L)

Making the city look right and giving players more levers over it.

- **Interface refresh** (Planned). A cleaner, more readable interface across the game.
- **Water visibility** (Planned). Clearer water rendering, so depth, pumps and outlets read at a
  glance.
- **Road tool backlog** (Planned). Manual overrides, node move and insert, and lane direction
  arrows.
- **More policies** (Planned). Recycling and smoke detectors, free transit and park boosts,
  education, health, high-rise bans, small-business support, parking fees and heavy-traffic bans.
- **Mall tenancy and multi-stop baskets** (Planned). Shops compete for tenants, and shopping trips
  string together several stops.
- **Overlay completion** (Planned). Noise, density and employment views join the traffic, coverage,
  pollution, land value and utility overlays.
- **Mode choice wired** (Planned). Trips are finally ranked across walking, driving and transit by
  measured cost, and hiring follows the same measurements.
- **Larger maps** (Planned). Terrain textures stream, so maps can grow beyond the current limit
  (v0.16.1 already offers up to 64–80 chunks per side on the Large preset).
- **Lot yards, stage 2** (Planned). Bigger shells, per-lot and per-road fill, and paint-versus-plots
  control; editable lots follow once yards are finished.

### v0.19 — Run services (size L)

Services that behave like real organizations instead of coverage circles.

- **Service coverage scoring** (Planned). Coverage is scored from measured response times and crew
  workload, checked against real arrivals before any rewards change.
- **Police patrols** (Planned). Patrols dispatch from stations alongside response calls.
- **Budgets and bonds** (Planned). Service funding levels and city borrowing.
- **Water contamination** (Planned). Intake quality matters, and outlet placement becomes
  consequential.
- **Utility pricing** (Planned). Water and power charges let players trade revenue against
  affordability.
- **Deathcare** (Planned). Deaths are recorded, and hearses and cemetery capacity handle them.
- **Education depth** (Planned). University access and professional jobs, with attendance that
  matters.
- **Land-value levels** (Planned). Building levels extend to upgrades gated by land value.

### v0.20+ — Specialize and connect (size L, ongoing)

The city in a region: specialization, outside connections and bigger geography.

- **Branching unlocks** (Planned). Choose development paths instead of following one fixed
  milestone list.
- **Metro, then ferries** (Planned). Two new transit modes.
- **Procedural lots and buildings** (Planned). Place and edit vegetation, buildings, parking and
  paths, with width, length and height — built on the lot-fill work from v0.17–v0.18.
- **Virtual commuters, students and patients** (Planned). People from outside the city who arrive,
  pay fees and leave, with absence and return times saved.
- **Seasons and disasters** (Planned). Winter power peaks, and disaster recovery beyond fire.
- **Regions and multi-city** (Planned). Exchange flows between cities once outside care is counted
  separately — the start of SimCity-style regions.

## Not planned yet / ideas

- A mod pack manager and trust model: the game loads Lua packs today, a manager comes later.
- More disaster types beyond fire and building collapse.
- Landmark and special buildings.

The list grows with feedback; if something here matters to you, say so in the issues.

## How releases work

Releases are batched rather than piecemeal: features are developed side by side and merged together
into one release candidate per theme. Every release candidate gets a full test pass — determinism
and replay checks, save and load checks, scripted scenarios and performance measurements — before
it ships. The save format changes at most once per release: cities saved in older versions keep
loading, while replays and multiplayer peers need matching versions. Feature branches carry only
targeted tests; the long test suite runs once per release candidate, not per feature.
