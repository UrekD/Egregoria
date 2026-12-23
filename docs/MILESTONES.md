# Development milestones

Screenshots and notes from each development milestone of Egregoria's Cities: Skylines-style
rebuild. This history is kept for reference; for the current state of the game see
[README.md](../README.md), and for what comes next see [ROADMAP.md](../ROADMAP.md).

This fork is working toward Cities: Skylines-style core gameplay (zoning, demand, growth, budget, services, transit) with placeholder visuals first; models and art come after the gameplay has been playtested.

### Milestone P0 — verification foundation

Headless scenario runner, determinism and save/resume checks, lifecycle cleanup, validated commands and scripted screenshots (Xvfb + software Vulkan).

| Overview | Economy window |
|---|---|
| ![P0 smoke overview](screenshots/p0-smoke-overview.png) | ![P0 smoke economy](screenshots/p0-smoke-economy.png) |

### Milestone P1 — zoning, demand, growth, budget

Residential/commercial/industrial/office zoning (low/high density), RCI demand with driver tooltips, automatic growth and level-ups, households with immigration/emigration, growable companies on the goods market, retail trips, taxes, upkeep and a daily budget ledger.

| Zoning | Grown city | Budget |
|---|---|---|
| ![P1 zoning](screenshots/p1-zoning.png) | ![P1 grown city](screenshots/p1-grown-city.png) | ![P1 budget](screenshots/p1-budget.png) |

### Milestone P2 — services, utilities, environment, happiness

Health, fire, police, school, garbage and park services with road-network coverage and shared capacity; water and sewage on the road network; pollution and land value; per-household happiness feeding demand; L2/L3 upgrades gated by services; fires; service upkeep; map overlays, needs inspector and problem badges.

| Coverage overlay | Needs inspector | Services |
|---|---|---|
| ![P2 school coverage](screenshots/p2-coverage-school.png) | ![P2 needs inspector](screenshots/p2-needs-inspector.png) | ![P2 services](screenshots/p2-services-tab.png) |

### Milestone P3 — public transit (buses)

Bus stops anchored to road geometry, looped lines with fleet and fare controls, buses dispatched on directed berths with dwell and FIFO boarding, citizens choosing walk/car/bus by estimated travel time (headway learned from completed runs), fares and bus upkeep in the budget, trip statistics by mode, transit overlay and line panel. Plus a performance pass: 10,000 commuting citizens run at ~290 simulation ticks/s on the test host.

| Transit overlay | Line panel |
|---|---|
| ![P3 transit overlay](screenshots/p3-transit-overlay.png) | ![P3 transit lines](screenshots/p3-transit-lines.png) |

### Milestone P4 — game shell and UX

Main menu with Continue/New Game/Load, new-game options (terrain preset, seed, map size, starting money), named save slots with atomic writes, Save As, rotating autosaves, Esc pause menu with unsaved-changes prompts, drag-to-bulldoze, tooltips, traffic congestion overlay, an advisor panel with alerts and "go to" links, and "why" diagnostics for buildings and citizens. A second performance pass brings 10,000 commuting citizens to ~440–530 simulation ticks/s on the test host.

| New game | Advisor | Traffic overlay |
|---|---|---|
| ![P4 new game](screenshots/p4-new-game.png) | ![P4 advisor](screenshots/p4-advisor.png) | ![P4 traffic](screenshots/p4-traffic.png) |

### Milestone P5 — playtest feedback

- **Households keep a pantry.** Needs drive multi-unit grocery baskets bought at one reachable bakery or store, carried home and eaten over time. Citizens also go to work daily, visit parks and shop after work.
- **Freight moves on trucks.** Stock is tracked as on hand, reserved and in transit, and trucks leave with full 16-unit loads. The Small depot (64 units) and Large warehouse (256 units) buffer goods under Balanced, Reserve locally or Export surplus policies. Rail imports are physical: trains deliver to the freight station, station trucks carry the goods to the buyer (with a freight surcharge), and without a route there is no import. Zoned industry has its own trucks.
- **Guided mode.** New Game offers Guided or Free build. Guided cities reach milestones at 100, 250 and 500 citizens with one-time grants and closed-day objectives. Locked cards show the population they need, and the Progression window tracks the next milestone.
- **Zoning densities and plots.** All four zones have low, medium and high density in distinct shades. Zoning uses a 16 m stamp with 8 m detail and draws its grid while zoning. Plots are Varied (mixed 20/30/40 m) or Uniform, and lots never overlap.
- **Overlays painted on the land.** Service reach, pollution, estimated land value and utility networks are drawn on the terrain. Each service shows its served area and a max-reach ring, and placing a service turns on its overlay. Service radii are at city scale, for example a 600 m school and a 900 m fire station.
- **Placement and inspectors.** Placement uses real intersection and curb geometry, previews are validated like the command, and a red ghost marks a rejected spot. Services and warehouses are lettered placeholder boxes. The road inspector shows current users, entries in the last 10 game minutes, average speed against the limit (Free/Busy/Jammed) and each truck's cargo and destination.
- **Toolbar and time controls.** The toolbar uses Cities: Skylines-style categories with shelves (Roads holds Straight and Curved) and remembers each category's last mode. Speeds run 8×, 20×, 50× and MAX (key 6). The per-frame simulation budget grows from 25 ms up to 8× to 60 ms at 50× and MAX, and the clock shows the achieved speed when it falls short. Right click cancels the tool or selection.
- **Lesce at real scale.** The Lesce import opens with about 2.9k residents in 1.4k homes. It uses OpenStreetMap forests, priority signage at junctions, traffic lights where OSM maps signals and at arterial crossroads, and yielding roundabouts.
- **Performance.** `perf_10k` (10,000 residents) runs at about 230–245 ticks/s on the 16-thread test host. With the 3× clock each tick covers 0.6 game seconds, so the simulation advances game time about 2× faster than before P5 at the same CPU cost.
- **Faster calendar.** The game clock runs 30 game seconds per real second, so a day takes 48 real minutes at 1×. Vehicles still move at real speed.
- **Traffic fixes.** Cars with no driving route park and walk, cancelled drives park before the driver leaves, and carless errands may ride the bus.

| Zoning densities | School placement | Road inspector |
|---|---|---|
| ![P5 zoning densities](screenshots/p5-zoning-densities.png) | ![P5 school placement](screenshots/p5-school-placement.png) | ![P5 road inspector](screenshots/p5-road-inspector-cargo.png) |

| Guided progression | Roads shelf | Lesce |
|---|---|---|
| ![P5 guided progression](screenshots/p5-guided-progression.png) | ![P5 roads shelf](screenshots/p5-toolbar-roads.png) | ![P5 Lesce overview](screenshots/p5-lesce-overview.png) |

On Linux, `make p5-shots` regenerates the P5 screenshots under Xvfb from freshly generated demo and Lesce slots.

### Milestone P6 — water, zoning and city expansion

- **Water and bridges.** Shape rivers and lakes with the water brush and cross them with road or rail bridges. Pumps draw from river or lake shores, and river sewage outlets go downstream of pumps. Shorelines raise nearby land value.
- **Mixed Use and towers.** Zoning ranges from detached houses to high-rise towers. Paint Medium or High Mixed Use to grow homes above ground-floor shops. Housing can reach level 3 when local needs are met.
- **Buyable land tiles.** Expand a tiled city by buying adjacent 512 m × 512 m tiles from the Land Tiles panel. Guided cities unlock purchases at population milestones.
- **Lesce Town.** The Windows release includes a playable town based on OpenStreetMap with 3,170 residents, local buses, freight rail and two road bridges across the Sava. [Lesce Town guide](citymap.md)
- **Population and performance.** New Game offers Realistic population at one person per agent and Scaled presets that represent several people per agent. The single-player simulation runs on its own thread, reuses routes and encodes saves off that thread.
- **Freight, food and transit.** Freight matching gives priority to inputs that have run out, and better truck haulage and food balancing help keep shops stocked. Bus trip planning accounts for sidewalk access and gaps in service.
- **Saves and replays.** P6 uses save and replay version `0.11.1`. The Windows package includes Starter Town, Showcase City, the Lesce OpenStreetMap import and Lesce Town.

| Lesce Town and the Sava bridges | Mixed Use towers |
|---|---|
| ![Lesce Town and the Sava bridges](screenshots/p6-lesce-town.png) | ![Mixed Use towers](screenshots/p6-zoning-towers.png) |

| Land Tiles panel | New Game population options |
|---|---|
| ![Land Tiles panel](screenshots/p6-land-tiles.png) | ![New Game population options](screenshots/p6-population-options.png) |

### Milestone P7 — released in v0.12.0

- **Traffic repair tools.** Inspect lane queues and curb parking, compare the effects of repairs on trips and freight, and apply quoted edits live. Change speed limits, upgrade roads, reverse traffic or make roads one-way. Experimental junction rules let you set local stop and turn restrictions. Stuck-traffic fixes help pedestrians clear crossings and cars brake for crossing traffic.
- **Windows simulation pacing.** Lesce at MAX went from about 1–3× to about 24× on a Core Ultra 9 275HX laptop with an RTX 5070 Ti. Use the frame profiler and headless `bench-slot` command to measure rendering and simulation separately. [Performance reporting guide](perf-report.md)
- **Ready-to-play cities.** The desktop archives include Starter Town, Showcase City, Lesce OSM and Lesce Town. P7 opens v0.11.1 city saves and uses v0.12.0 for new saves, replays and multiplayer connections. [v0.12.0 release and downloads](https://github.com/UrekD/Egregoria/releases/tag/v0.12.0)

![Lesce Town road inspector showing directed traffic, curb parking and a quoted speed-limit change](screenshots/p7-road-quote.png)

### Released in v0.13.0

- **Freight and vehicle inspection.** P8 wave 1 adds shipment tracing and controls for freight terminals and depots. Vehicle tooltips show destinations, and the inspector shows routes and freight cargo.
- **Service staffing.** Map icons identify services, and clickable staff lists open individual citizen inspectors.
- **Road tools.** Corrected roundabout geometry, a bulldoze preview and finer road snapping while holding Shift.
- **City fixes.** Freight trains can serve Lesce Town's elevated rail terminal again, and Mixed Use residents favor shopping downstairs.

### Milestone P9 — released in v0.14.0

- **Fire service.** Buildings can catch fire, with risk rising with pollution and falling with fire prevention. Staffed fire stations dispatch crews and trucks along the road network to the scene. Fires leave burned-out ruins that are cleared by a paid, timed demolition. The inspector reports fire arrival and loss history, and the fire overlay shows response routes.
- **PathPark.** Footpaths and local streets connect neighbourhoods on foot, and zoned buildings grow driveways, rear lots and integrated garages. Surface parking lots can be placed on the map, shared public parking is used for return trips, and the building inspector shows the entrance, capacity, reservations and occupancy.
- **Faster MAX speed.** The MAX time speed no longer waits on redraws and the view interpolates smoothly between simulation steps, so the camera and the inspectors stay responsive while the city runs flat out.
- **Food and freight fixes.** Freight books dispatch-ready suppliers first, Lesce Town's shops stay better stocked, and pedestrians keep a working walking fallback when no driving route exists.
- **Performance.** About 9% fewer instructions per simulation run than v0.13.1 in the same scenarios.
- **Roundabouts.** Roundabout behaviour is unchanged from v0.13.1 in this release.

### Milestone P8 — released in v0.15.0

- **Passenger transit.** Passengers transfer between bus and rail services, and rail lines can run on a schedule. Suspended bus lines retry and show their status.
- **Road options and construction previews.** Switch parking and sidewalks per side on roads in use, lay pedestrian streets and footpaths that cross a carriageway, and preview what a road or footpath removes before building it.
- **Undo and redo.** Construction can be undone and redone, and garages and service buildings can be moved.
- **Freight.** Freight buildings have curb loading bays, warehouses collect with their own trucks and full producers export.
- **Houses.** Saved houses keep their entrance when they upgrade, and roof generation is bounded.
