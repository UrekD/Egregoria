# Changelog

## Unreleased (v0.14.2)

Changes since v0.14.1.

### Changed
- **Roundabout merges.** Drivers on converging entry lanes are ranked by how far their noses are from the hold line, not by where the centres of their bodies are, so a bus no longer loses to the cars of the other lane for being long. The driver that has waited longest goes first among those level with each other, and the clock it waited by is kept, and saved, from the hold line until it has merged. Before, the clock was dropped as the driver entered its turn and the merge fell back to vehicle IDs. On saturated rings of two lanes per arm the longest wait for a lane's turn fell from 1,730 to 712 ticks (4 arms), 1,747 to 1,255 (5 arms) and 3,484 to 2,277 (7 arms), and the vehicles that stood over 500 ticks from 9 to 0, 61 to 28 and 160 to 111.
- The road tool holds every edit that retrims a ring to the ring's minimum radius: a link that joins the junction next to a ring, a batch of links, and a road upgrade are refused if they would leave the ring smaller than the road tool builds one, as edits at the ring itself were in v0.14.1.
- A road split or retrim that would leave a public garage or surface lot, or a driveway with a car in it, without its entrance is refused before the map is written. The entrances are rebased on a copy of the map first.

### Fixed
- The soak measurement counted two cars queued on one straight lane as overlapping bodies when the line they stand on is not an axis. The 2.00 m overlap reported for the saturated seven-arm ring was that, two vehicles 22 m apart: the deepest overlap on that ring is 0.46 m.

### Known issues
- Roundabouts fed faster than they can take cars, with two lanes on every arm, still wait long on rings of 5 to 7 arms: on a 7-arm ring of the minimum radius 111 of 448 cars stand for over 500 ticks and a lane waits up to 2,277 ticks for its turn (none stands as long as the 2,000 ticks of a lock). The ring is fed four times faster than it takes cars; the lanes next to the platoons of the ring are the ones that wait. Four arms and fewer keep moving.
- Roundabouts under pedestrian crowds: vehicles still queue for over 500 ticks on most ring sizes, and the walkers add to it on some (the 7-arm ring of 40 m holds 13 vehicles and the 6-arm ring of 26 m 14, and 0 and 3 without the walkers; the 7-arm ring of 30 m holds 16 with them and 18 without). A bus passing a vehicle that creeps onto the ring sinks up to 0.74 m into it. On a few rings a run holds more vehicles, or sinks deeper, than v0.14.1's did. See `CROWD_ROWS` in `p7_junction.rs` for every ring.
- The shallow merge of two roads that a batch of links makes once its links are made is not checked against a ring or a parking entrance.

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
