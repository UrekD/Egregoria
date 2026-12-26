# Egregoria roadmap

Egregoria is an indie city builder focused on the socio-economy of a city: every resident is a
simulated individual whose choices drive demand, growth, transport and services. This page says
where the game is today and what comes next. For the full history of every release see
[CHANGELOG.md](CHANGELOG.md); for the milestone-by-milestone development history with screenshots
see [docs/MILESTONES.md](docs/MILESTONES.md).

## Where the game is today — v0.16.2 (Done)

- **Corner and terrace buildings.** A lot that faces two streets draws a corner building turned
  toward both frontages, and a medium-density residential lot whose frontage fits exactly by the
  row-house widths can draw a terrace of houses. Neighbouring buildings in a block prefer the same
  architectural style. The update adds 184 building models. (Done)
- **Night window lights.** Buildings light up after dark: window panes glow with warm interior
  light, more panes light up as the night deepens, and the same building lights the same way in
  every session. (Done)
- **Fire service improvements.** Fire stations in cities saved before v0.16 get the new crew
  seats and fill them with reachable workers. Fire engines stop at the roadside on the fire's street instead of needing a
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
  for v0.17. (Not done in v0.16.2)

## Release plan

Order and rough size are given per release — S is a small set of fixes, M a focused feature set, L
a large one. No calendar dates are promised, and playtesting and feedback may reorder the list.

### v0.17 — Shape neighbourhoods (size L)

A safe, playable neighbourhood loop: edit roads and blocks freely, trust the services and the saves,
and see where a district needs help.

- **Safer saves** (In progress). Autosaves never replace a city the game could not load, a city that
  cannot be reopened never replaces a good one, and save messages say exactly what was written.
- **Reliable streets and crews** (In progress). Very busy junctions keep moving, full garbage trucks
  leave the rest for the next truck, and fire engines find a reachable lane and the way back, also
  after saving and reopening.
- **Road and block editing** (In progress). Roads can replace zoned buildings in one confirmed and
  undoable step, zoning shows while placing roads, existing junctions convert to roundabouts, and
  abandoned buildings can be cleared automatically (off by default).
- **Yards and block decorations** (In progress). Zoned lots draw yards that follow the terrain, and
  open block interiors get simple ground decorations. Fences, hedges and yard props come later.
- **Districts and taxes** (In progress). Paint and name districts and set a tax change per district,
  with the receipts shown per district.
- **Service information** (In progress). Service buildings show their crews and estimated fire calls.
- **Window lights and longer trains** (In progress). Lights follow blackouts and staffing, and
  passenger trains can have up to 12 vehicles where the platforms are long enough.
- **Guided repairs** (Planned). Follow a warning to the problem, fix it and see it clear.
- **Scale baseline** (Planned). A busy city of 40,000 residents as a permanent performance test, and
  a recorded result for 100,000.

### v0.17.x — Follow-ups (size M)

- **Solar farms** (Planned). An area-sized power option with no fuel and no pollution.
- **Crossings and footpaths** (Planned). Shortcuts across roads that pedestrians really use.
- **Yard details** (Planned). Fences, hedges and props that respect entrances, roads and slopes.

### v0.18 — Choices and challenge (size L)

Reasons to improve a struggling district, and ways to see the result.

- **Real travel choices** (Planned). Trips are ranked across walking, driving and transit by measured
  cost, hiring follows feasible commutes, and districts can ban street parking.
- **Budget challenge and first unlock** (Planned). A town to rescue, a cash forecast and a choice of
  what to unlock next.
- **District comparison** (Planned). Employment and density views, and an explanation for failed trips.
- **Streamed terrain** (Planned). Terrain textures stream, so large maps no longer depend on the
  largest texture the GPU supports.
- **Shops and parks** (Planned). Visits spread over reachable shops and parks.
- **Street trams** (Planned). After travel choices work, so that riders have a reason to use them.

### v0.19 — Every resident counts (size L)

- **Individual residents** (Planned). Every child is a person too, with their own home, school and
  first job.
- **100,000 active residents** (Planned). A full city stays playable while you edit and save.
- **Measured fire service** (Planned). Coverage is scored from real arrival times and crews.

### v0.20 — Living costs and large maps (size L)

- **Water and household costs** (Planned). Intake quality, treatment, and prices that show up in
  household bills and the city budget.
- **Education and jobs** (Planned). University places and attendance lead to professional jobs.
- **Largest maps** (Planned). Build from edge to edge on maps of 80 × 80 chunks.

### Later

Wanted, but not scheduled before the releases above work well:

- Police patrols, modular fire stations, deathcare and city bonds.
- Mini-roundabouts, more road tools and more district policies.
- Farm fields and log yards, malls with several stops per trip.
- Clearer water rendering and an interface refresh.
- Metro and ferries, procedural lots and buildings.
- Seasons and disasters, outside commuters and regions with several cities.

## Not planned yet / ideas

- A mod pack manager and trust model: the game loads Lua packs today, a manager comes later.
- More disaster types beyond fire and building collapse.
- Landmark and special buildings.

The list grows with feedback; if something here matters to you, say so in the issues.

## How releases work

Releases are batched rather than piecemeal: features are developed side by side and merged together
into one release candidate per theme. Every release candidate gets a full test pass — determinism
and replay checks, save and load checks, scripted scenarios and performance measurements — before
it ships. The save format changes at most once per release. During the current development stage,
cities, replays and multiplayer peers need matching versions: from v0.17 on, a city from an older
version is refused and left untouched. Feature branches carry only
targeted tests; the long test suite runs once per release candidate, not per feature.
