# Changelog

## Unreleased

- Added optional household, job-tier, district, income, and goal save resources and reserved the district command shapes for future activation.
- New games now run the household life course and match workers to jobs by education tier. Saves from v0.15.x and earlier supported versions load as cities without households, matched by the earlier job matcher; the save version is 0.16.0 and the command protocol is commands.9.
- Capacity-only residence edits no longer restart a utility network's pipe-demand scan, so a large water network can finish its staffing check while its homes change.
- Reloading a city now restores the route-search revision counters even when no search was pending, so a search started after a reload matches the uninterrupted run.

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
