# Changelog

## v0.14.1

Changes since v0.14.0.

### Changed
- **Roundabouts.** Staged merges and crossing gaps, bounded ring checks and reused ring geometry. Rings no longer lock or overlap vehicles at any size the road tool builds, including under pedestrian crowds on 3 to 7 arm rings, and the road tool refuses an arm that would outgrow its ring.
- **Small imported rings.** A ring that the surrounding roads leave smaller than the road tool's minimum for its arm count, such as Lesce Town's only ring (7.9 m round four arms), loads and imports as an ordinary junction instead of locking.
- **PathPark.** Medium-density buildings park on their lot from level 2 (a four-bay garage at levels 2 to 4, eight at level 5). The prototype data is unchanged.
- Saves from v0.12.0 to v0.14.0 load. Replays recorded by v0.14.0 are discarded on load, and peers on older releases are refused.

### Fixed
- Footpaths, local streets and public parking work in normal play, and one-way streets accept footpaths.
- Surface lots can be placed beside bending streets and wide lots, name the reason a spot is refused, and follow their street when it is split, merged or extended.
- Cars parked on a street survive a road split: they take the nearest bay on the same curb or are released to drive away.
- Lots, garages and driveways can use the second curb of a one-way street.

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
