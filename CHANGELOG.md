# Changelog

## v0.17.0

Changes since v0.16.2.

### Added
- **Districts.** Paint, erase, name and recolor districts. Undo or redo a whole stroke at once. Set taxes by district and see how much each district paid in the last hour.
- **Road clearance.** See zoning while you place roads, preview which zoned buildings need to go and confirm the full cost. Undo the road and clearance together. Player-placed buildings and services stay protected.
- **Roundabout conversions.** Turn an existing junction into a roundabout. Check the clearance preview and see what needs to change when space is tight.
- **Automatic demolition.** Choose whether to clear abandoned buildings automatically in Settings or the bulldozer toolbar. It starts off.
- **Yards and block interiors.** Yards follow the terrain and leave room for roads, water, entrances and driveways. Turn on Block decorations in Graphics to fill open spaces inside blocks.
- **Lesce Town.** Release downloads include a new v0.17.0 edition with a new layout, staffed garbage depots across town and direct buses from the South and West neighborhoods to the jobs district.

### Changed
- Service inspectors show crew availability and estimated call rates. Police capacity is labeled as an estimate. Clinics count complete crews on working ambulances. Fire stations show Calculating while estimates are pending, and missing estimates no longer appear as zero calls.
- Fire coverage updates when roads or buildings change and reuses measured routes when power returns.
- The train picker shows the platform length your train needs and the 250 m limit. Active passenger lines must fit every stop when you reopen the city.
- Large road clearances run faster. Residents move straight to surviving homes when several houses come down together.
- Moving across a large city frees memory used by yards outside the camera view.
- Release downloads include the roadmap, changelog, milestone history and screenshots linked from the README.

### Fixed
- Diagonal roads spare buildings outside the road. Road crews tell you when demolition must finish first. Undo restores upgrade progress, and toolbar Undo and Redo take priority over automatic demolition.
- Undoing a road split preserves curb parking through a save and reload. Cities with active services can reopen after you redo road clearance.
- Erasing zoning across a boundary clears stale lot outlines and keeps valid zone colors visible. Yards and block decorations stay visible while you edit elsewhere, with fewer gaps on slopes.
- Windows go dark during blackouts and light up when power returns. Business windows follow staffing changes.
- New passenger lines use the train you assembled. An empty selection still gives you the default passenger EMU.
- Busy junctions respect priority and keep traffic moving through crowds. Roundabouts and short roads check for space ahead. Buses and garbage trucks can detour around exits too short to clear safely, and detouring cars wait at the stop line until the junction is clear.
- Full garbage trucks leave unfinished pickups queued for another truck, even after the deadline or a reload. Each request counts once. Fresh waste after a completed pickup gets its own deadline. Trucks can finish planning long detours after a reload without losing their load.
- Fire crews can try another roadside stop when the first has no return route, including after a reload. Dispatchers retry usable stops when a search ends empty or another crew comes on duty. An engine that turns back frees the curb for other stations and can finish its trip after a reload. Road edits that send an engine home put the fire back in the queue. Standby overtime counts from the shift change, across midnight and reloads.
- Residents can switch travel modes after a failed walk and take a slower bus when parking fails. Failed walks release reserved parking, and failed trips keep their explanations after a reload. Shoppers carrying groceries finish a long walk home before they go back to work.
- Hiring takes reachable workplaces into account, including the walk to and from bus stops. Jobs nobody can reach no longer stop other employers or other job levels from hiring. Neighborhood shopping access counts stores reachable on foot.

### Saves and replays

**Older cities and recordings do not load in v0.17.0.** Their files stay untouched. Start a new city or open another v0.17.0 city. For multiplayer, use the same build as the server. Development builds with trams use separate saves and recordings.

The game checks that your city can reopen every time you save, including the first time. If a new save is too large or cannot be reopened, the previous city stays in place. Manual saves protect another city that took the same name. Autosaves skip protected slots, retry temporary failures and keep recovery saves separate when you switch cities.

Save messages distinguish replay and metadata failures from files that were written but may still be lost after a power failure. Save and Exit waits for you to acknowledge warnings. Servers report files blocking a new world and leave refused saves in place.

## v0.16.2

Changes since v0.16.1.

### Fixed
- Windows packaged builds start again: the prototype loader no longer puts the Windows verbatim path prefix (`\\?\...`) into Lua's `package.path`, so `require("items")` finds `base_mod/items.lua` instead of expanding the prefix's `?`.

### Saves and replays
City saves from v0.12.0 through v0.16.1 load unchanged; the save format version and command protocol are unchanged.

## v0.16.1

Changes since v0.16.0.

### Added
- **Corner and terrace buildings.** A lot that faces two streets draws a corner building, turned so its frontages face both streets. A medium-density residential lot whose frontage fits exactly by the row-house widths draws a terrace of houses with the open sides outward, on about every third such lot. Neighbouring buildings in a block prefer the same architectural style. The update adds 184 building models: corner pieces for commercial and residential lots, and row-house middles and ends for terraces. Gameplay and saves are unchanged.
- **Night window lights.** Buildings light up after dark. Window panes glow with warm interior light, more panes light up as the night deepens, and the same building lights the same way in every session.

### Changed
- **Pedestrian streets and curb edits.** The curb quote in the repair window names the proposed parking and sidewalk sides and which sides the edit keeps, the lane preview stripes follow the road's bends at the lanes' real offsets, and the parking picker only offers sides that have a driving lane.
- Trip planning measures the cost of walking, driving and transit and can resume alternative curb-parking searches, but the router does not yet rank a single trip across all three modes by those measured costs. The v0.16.0 note described that ranking as shipped; the mode-choice kernel measures only and no routing decision reads it yet.
- v0.16.0 included block detection and infill recipes, but automatic gap decoration (fences etc.) was not drawn in any city, including generated ones. Decoration is planned for v0.17.

### Fixed
- Fire stations in cities saved before v0.16 are fully staffed when the city loads: existing hires keep their old shifts, available hires fill the new crew seats at once, and the station is ready for calls without waiting for the next roster pass.
- Fire engines no longer need a station-sized bay at the burning property: they stop at the roadside on the fire's street, so fires along fully built streets get a truck; crews hold coverage past the morning shift change until the replacement pair arrives.
- The curb quote refreshes when buildings or lots beside the road change, before you compare or confirm it.
- A road batch with some invalid links replays the partial build it made: the invalid links are refused and the rest are built and charged.
- In multiplayer, a rejected map import no longer stalls the replay; peer calendar edits stay local; clean disconnects on connection close.
- Staff hiring drops only candidates whose building is still orphaned.
- Trains scan the lane right after a switch for occupancy even when the switch sits at the edge of the braking distance; before, that lane could go unchecked.
- Transit trip planning keeps an impossible walk impossible instead of treating an unreachable stop as walkable; the marker for this never reaches saved cities, so v0.16.0 cities load unchanged.
- Ground coverage previews draw at the run's full height; the speed readout shows a rounded shortfall.
- The game starts and stays usable on tiny or minimized windows, finds its assets no matter where it was launched from, and migrated cities can create saves again.
- Lamp lighting resets correctly between cities. The Large map preset offers the largest map your GPU can draw (64 chunks per side on most machines, up to 80 where the GPU allows) instead of offering 80 and then refusing it.
- The zoning preview keeps drawing retained strokes while a command batch is in flight, and never drops an over-budget stroke fill.

### Saves and replays

City saves from v0.12.0 through v0.16.0 load in v0.16.1. The save format version and the command protocol are unchanged, but cities saved by v0.16.1 may not open in v0.16.0 (for example maps larger than 50 chunks, or a save taken while a fire engine is parked at a roadside stop). Multiplayer peers should all run the same version: simulation fixes can make a mixed v0.16.0/v0.16.1 session diverge.

## v0.16.0

Changes since v0.15.1.

### Added
- **Road traffic inspection.** The traffic overlay counts vehicles by lane. The road window shows who is on a road, what passed through, and what trucks carry. Repair previews show what will change, and the repair window reports the result after you apply an edit.
- **Building props.** Bulldoze individual props on placed buildings and restore them from the building inspector. Prop edits support undo and redo. The update adds or refreshes 845 building models and draws street lamps, fire hydrants, midi buses and compact fire engines.
- **Fire station staffing.** Stations can run several crews per shift, dispatch up to four trucks at once and send out patrols. The station inspector shows crews, trucks and open calls. A patrol leaves at least one crew at the station. New stock stations have two truck bays and fourteen jobs, enough to staff two crews per shift and cover shift changes.
- **Households.** In new cities, residents form households and progress through life stages. Hiring takes education into account. Cities also save their districts, income and goals.
- **Infill.** Roads form blocks, and infill adds pieces such as fences to open spaces between roads and lots.

### Changed
- Trip planning uses measured costs to rank walking, driving and transit. It can resume searches for alternative curb parking after loading a city.
- Large cities do less work per tick and can spread more of their simulation work across processor cores.
- Changing a home's capacity no longer restarts a water network's pipe-demand scan. Route searches started after a reload produce the same results as in an uninterrupted city.

### Fixed
- Construction undo and redo restore every fire-station bay and its truck apron. Moving a station preserves its fleet when the new site fits all of its bays.
- Undoing a bulldozer operation that removed a building and individual props restores the recorded prop removals. Redo applies them again.
- Junction geometry uses both sides of a connecting road when it places the point where the two roads meet.
- Clinics with several ambulance bays keep every bay and ambulance after building, commissioning and reloading.
- Residents with severe medical cases can still receive an ambulance when they cannot walk to a clinic. Transit selections survive edits, and transit tools validate changes when released.

### Saves and replays

City saves from v0.12.0 through v0.15.1 remain loadable. They keep the earlier hiring system with households disabled. Stock fire stations in v0.15.0 and v0.15.1 saves keep their assigned crews and gain open jobs for the expanded shifts. The game discards older recordings embedded in a city save. Use the original game version to play a v0.15.x standalone replay. Multiplayer peers must use the current game version.

The bundled Lesce Town city is the v0.15.1 save. It loads with the earlier hiring system and households disabled; a regenerated Lesce Town follows in a later update.

## v0.15.1

Changes since v0.15.0.

### Changed
- Zoning: right-dragging unzones (Ctrl+right-drag rotates), and the zoning panel says so.
- The transit lines window has a fixed size, can be resized and stays on screen, so it no longer flickers.
- The junction rules popup names approaches and turns in player terms and highlights the approach being edited; the camera frames it.
- The bulldozer confirmation can be switched in the tool panel.
- Saves from v0.12.0 through v0.15.0 remain loadable. Recordings from v0.15.0 are discarded when opening a city, and standalone replays and multiplayer peers from earlier releases are refused.

### Fixed
- A footpath that ends at a road end the junction refuses to join attaches at the nearest legal sidewalk.

### Known issues
- A footpath on a plain dead end still attaches about the interface plus the road width from the end; a rule change is planned for v0.16.
- Junction compass names are relative to the map.

## v0.15.0

Changes since v0.14.2.

### Added
- **Passenger transit (P8).** Passengers transfer between bus and rail services, and rail lines can run on a schedule. Journey planning resumes across a save and a load, and rail exits stay protected.
- **Resilient bus lines.** A suspended bus line retries with a backoff and shows its status instead of staying down.
- **Road options.** Parking and sidewalks can be switched per side on a road already in use, with in-place curb upgrades, lane preview stripes, crossing hints and a pedestrian street preset. Footpaths join road junctions and can cross up to three eligible roads through crosswalks.
- **Construction previews.** Roads and footpaths preview the lots, zoned cells and parking entrances they remove, and edits hand traffic and parked cars over instead of dropping them.
- **Undo and redo.** The toolbar can undo and redo construction, and move a garage or a service building to a new site.
- **Freight capacity.** Freight buildings get curb loading bays, and a building can claim an extra bay for a truck that finds every bay busy. Warehouses collect with their own trucks, full producers export, and depots hire commute-aware drivers.
- **Bulldozer confirmation** is optional in the settings.

### Changed
- Saves from v0.12.0 to v0.14.2 load. Replays recorded by v0.14.2 or earlier are discarded on load, and peers on older releases are refused (command protocol `commands.9`).
- Houses keep their saved exterior and entrance when they upgrade; the walls and roof scale between residence levels instead of being regenerated.
- Roof generation is bounded in time and memory. A malformed wavefront returns no roof instead of stalling or unwinding, and the fallback house is a closed, correctly wound shell.
- House placement can generate different exteriors for some lots. To play an older replay, use the version that recorded it.
- Performance: about 1% fewer instructions per agent and tick than v0.14.1 on the Lesce fixture (833 against 841 for each of its 2,903 agents). Fleet staffing reuses its work buffers, parking searches reuse curb geometry, and the transport index and walking route search do less work.

### Fixed
- Passenger saves stay loadable, headings stay finite and transit is not planned from nowhere.
- PathPark bounds edit route checks and sizes surface lot load work by how crowded the lot is.
- Long roads on wet maps and batches of junction policies are no longer refused for the work of checking them; a merge of two straight roads that the work does not cover is left unmade.
- Surface lots of up to 64 blocks can be placed: the work allowed for placing one grows with its blocks.
- Fire trucks whose route is cut by an edit hold where they stand, a company truck an edit left beside the road is replaced at its depot, and a car left beside the road is unparked before its owner drives it to a property.
- Footpaths can cross busy roads and connect to their sidewalks while traffic reroutes through the split. The hover preview resolves larger crossings before clicking, and a raised snap marker identifies junctions, road ends and existing path connections.
- Rail spurs can cross their junction's other rail arms. Crossings shallower than 30° and coincident track are refused. Straight links at the 30° boundary use the drawn alignment to measure the angle.
- Visiting freight trucks try the warehouse-side curb first. This avoids driving around the block and walking back from a bay across the road when there is room on the warehouse side. In the repaired corridor fixture, the directed p95 freight delays are 1,152 ticks east to west and 1,430 ticks west to east.

## v0.14.2

Changes since v0.14.1.

### Changed
- **Roundabout merges.** Drivers on converging entry lanes are ranked by how far their noses are from the hold line, not by where the centres of their bodies are, so a bus no longer loses to the cars of the other lane for being long. The driver that has waited longest goes first among those level with each other, and the clock it waited by is kept, and saved, from the hold line until it has merged. Before, the clock was dropped as the driver entered its turn and the merge fell back to vehicle IDs. On saturated rings of two lanes per arm the longest a queue head waited at its hold line before it drove onto the ring fell from 1,640 to 649 ticks (4 arms), 1,599 to 1,113 (5 arms) and 3,384 to 1,695 (7 arms), the vehicles that stood over 500 ticks from 9 to 0, 61 to 28 and 160 to 111, and the longest stop from 942 to 382, 1,298 to 1,023 and 2,643 to 1,402 (below the 2,000 of a lock).
- The road tool holds every edit that retrims a ring to the ring's minimum radius: a link that joins the junction next to a ring, a batch of links, a road upgrade, the shallow merge of the two straight roads a link leaves at a dead end, and the removal of a road or junction beside a ring. An edit that would leave the ring smaller than the road tool builds one is refused as edits at the ring itself were in v0.14.1, and a merge that would is not made: the junction stays.
- A road split, retrim or merge that would leave a public garage or surface lot, or a driveway with a car in it, without its entrance is refused before the map is written (a merge a batch makes at its end is left unmade). The entrances are rebased on a copy of the map first: one copy for a command, however many links it has, and charged to the command's work budget. Only the entrances on the roads the edit reaches are checked: the roads at the junctions it touches or splits, and at their neighbours, not those of every site.
- Saves from v0.12.0 through v0.14.1 remain loadable. Recordings from v0.14.1 are discarded when opening a city, and standalone replays and multiplayer peers from earlier releases are refused.

### Fixed
- The soak measurement counted two cars queued on one straight lane as overlapping bodies when the line they stand on is not an axis. The 2.00 m overlap reported for the saturated seven-arm ring was that, two vehicles 22 m apart: the deepest overlap on that ring is 0.47 m.
- A clock a driver carries on its ring turn no longer outlives the crossing it stands on when a save is loaded that does not allow the crossing.
- PathPark saves preserve the lane-graph revision even when driveways are idle, so parking and road edits resume deterministically after a reload.

### Known issues
- Roundabouts fed faster than they can take cars, with two lanes on every arm, still wait long on rings of 5 to 7 arms: on a 7-arm ring of the minimum radius 111 of 448 cars stand for over 500 ticks and a queue head waits up to 1,695 ticks (none stands as long as the 2,000 ticks of a lock). The ring is fed four times faster than it takes cars; the lanes next to the platoons of the ring are the ones that wait. Four arms and fewer keep moving.
- Roundabouts under pedestrian crowds: vehicles still queue for over 500 ticks on most ring sizes, and the walkers add to it on some. A bus passing a vehicle that creeps onto the ring sinks up to 0.77 m into it, and under one crowd of the 5-arm ring two bodies cross, as they did on the 5-, 6- and 7-arm rings in v0.14.1. What the rings do is measured over 40 runs (5 ring sizes, 2 radii, 4 crowds of 20 to 36 walkers every 3,300 to 4,300 ticks): the vehicles stopped over 500 ticks fell from 424 to 283 against v0.14.1's merge, and on every ring size are no more than v0.14.1's. A run of one ring and crowd moves by a factor of two either way with any change to the merge, so a single run says little of a ring: on 4 of the 10 single runs v0.14.1 measured (the 5-arm ring at both radii, the 6-arm at 26 m and the 7-arm at 30 m) the ring now stops more vehicles or sinks deeper, and on 3 (the 4-arm ring at 16 m, the 6-arm at 36 m and the 7-arm at 40 m) it stops fewer or sinks less. On the 5- and 7-arm rings one more crowd of the four sinks a body past 0.25 m than in v0.14.1, and on the 6-arm ring two fewer (17 runs of 40 in both). See `CROWD_BASELINE` in `p7_junction.rs` for the rings.
- Road removal and road upgrade near a parking entrance are not staged. The edit guards refuse them beside a public, occupied or protected entrance, and a vacant private one is retired; a removal or an upgrade the guards let through is not checked against the entrances.
- A link whose own shallow merge would leave a public garage or occupied driveway without its entrance is refused with the link; the merge alone is not left unmade for a single link as it is for a batch.

## v0.14.1

Changes since v0.14.0.

### Changed
- **Roundabouts.** Staged merges and crossing gaps, bounded ring checks and reused ring geometry. Drivers stopped on converging entry lanes merge in the order they began to wait. In the soak tests rings of 3 to 7 arms do not lock under random traffic or pedestrian crowds. The road tool refuses a ring, or an arm added to one, that the roads around it would leave smaller than the minimum radius for its arms, so a ring it builds is still a ring after a save and a load. See Known issues for what the crowds still do.
- **Small imported rings.** A ring that the surrounding roads leave smaller than the road tool's minimum for its arm count, such as Lesce Town's only ring (7.9 m round four arms), loads and imports as an ordinary junction instead of locking.
- **PathPark.** Medium-density buildings park on their lot from level 2 (a four-bay garage at levels 2 to 4, eight at level 5). The prototype data is unchanged.
- Drivers try a public garage or surface lot beside their destination before the curb, including on trips that leave the city.
- Saves from v0.12.0 to v0.14.0 load. Replays recorded by v0.14.0 are discarded on load, and peers on older releases are refused.

### Known issues
- Roundabouts under pedestrian crowds: on most ring sizes a few vehicles still queue behind walkers for more than 500 game ticks (none as long as a lock), and a bus passing an entrant that creeps onto a ring of the smaller radii can sink up to 0.65 m into it.
- Roundabouts fed faster than they can take cars, with two lanes on every arm: entries wait for long stretches on rings of 4 to 7 arms (on a 7-arm ring of the minimum radius, some vehicles stand for over 2,500 ticks and bodies overlap by up to 2 m). One lane per arm, and 3-arm rings, keep moving.
- A v0.14.0 save with a ring below the minimum radius loads with ordinary-junction turns but keeps the road ends it had, so it is not byte-identical to a fresh import of the same city, which rebuilds them.

### Fixed
- Footpaths, local streets and public parking work in normal play, and one-way streets accept footpaths.
- Surface lots can be placed beside bending streets and wide lots, name the reason a spot is refused, and follow their street when it is split, merged or extended.
- Cars parked on a street survive a road split: they take the nearest bay on the same curb or are released to drive away.
- Lots, garages and driveways can use the second curb of a one-way street.
- Road commands with coordinates beyond the largest map, or links too long to check, are refused before they are walked, so a crafted command cannot stall the simulation.

## v0.14.0

Changes since v0.13.1.

### Added
- **Fire service (P9).** Buildings can ignite, with risk rising with pollution and falling with fire prevention. Staffed fire stations dispatch crews and trucks along the road network. Fires leave burned-out ruins, cleared by paid, timed demolition. The inspector reports fire arrival and loss history, and the fire overlay shows response routes.
- **PathPark.** Footpaths and local streets, driveways, rear lots and integrated garages on zoned buildings, placeable surface parking lots and shared public parking. The building inspector shows parking entrance, capacity, reservations and occupancy.
- **Faster MAX speed.** MAX simulation is decoupled from redraws, with smooth interpolation between simulation steps; interaction is preserved across MAX redraws.

### Changed
- Base fire ignition risk is calibrated into the soak band: `ignition_hourly_denominator` goes from 10,000 to 20,000 (1.2 ignitions per 1,000 unpolluted, uncovered site-days instead of 2.4).
- Performance: about 9% fewer instructions than v0.13.1.
- Roundabouts are unchanged from v0.13.1. The roundabout overhaul is planned for v0.14.1.

### Fixed
- Freight books dispatch-ready suppliers first.
- Successful walking fallbacks are preserved when routing finds no driving route.
- Lesce Town: food supply, authored pedestrian links, the West bakery footpath connection and the Hraška signal, school bend and collector junctions.
- Current roundabout road clips are preserved when loading saves.
- Release snapshot capture is wired into the native app.
