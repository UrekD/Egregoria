![Screenshot of Egregoria 1](assets/screen2.jpg)
![Screenshot of Egregoria 2](assets/screen3.jpg)
![Screenshot of Egregoria 3](assets/screen5.jpg)
![Screenshot of Egregoria 3](assets/screen1.jpg)

[![Build status](https://github.com/Uriopass/Egregoria/workflows/rust-build/badge.svg)](#)
[![Discord](https://img.shields.io/discord/709730057949544488?label=discord)](https://discord.gg/CAaZhUJ)

# Egregoria

Egregoria is an indie city builder, mostly inspired by Cities:Skylines.  
Each individual has its own thought model, meaning every action has its importance and influences the environment.  
Egregoria is focused on the socio-economical aspect of a city, with a logistics element.
The game is still in early development, but you can already play it and give some feedback through
[issues](https://github.com/Uriopass/Egregoria/issues) or on [discord](https://discord.gg/CAaZhUJ).  

By being open source, the hope is to get more people involved in the development of the game.  
Mod support is wanted but the design has not been found yet.

**v0.17 requires a fresh save.** Start a new city or open a bundled v0.17 city. Keep earlier saves and replays with their original game version.

## Features in v0.16.2 (15 December 2026)

- Zone residential, commercial, industrial, office and mixed-use land at low, medium and high density, and watch demand, households and growth respond.
- Build and repair roads: curbs, sidewalks, pedestrian streets, footpaths and crossings, roundabouts, surface lots and parking garages, with live traffic inspection and quoted edits.
- Run passenger transit — buses and scheduled rail — and freight by truck and rail, with loading bays, warehouses and depots.
- Staff fire stations with multiple crews and patrols, plus clinics, police coverage, schools, garbage collection and parks, with coverage overlays.
- Provide power, water pumping and sewage, shape rivers and cross them with bridges, and watch pollution and land value.
- Expand by buying land tiles, undo and redo construction, save and load named slots, and play multiplayer.
- Play the bundled cities: Starter Town, Showcase City, Lesce Town and the real-scale Lesce, Slovenia OpenStreetMap import.

Where to go next:

- **[ROADMAP.md](ROADMAP.md)** — what is planned for v0.17 through v0.20+, release by release.
- **[CHANGELOG.md](CHANGELOG.md)** — the full history of every release.
- **[docs/MILESTONES.md](docs/MILESTONES.md)** — the milestone-by-milestone development history with screenshots.

Developer commands (see `Makefile`): `make check`, `make test`, `make scenarios`, `make determinism`, `make perf`, `make shots`.

#### PathPark property parking

New zoned houses can grow with driveways, shops with rear lots, and higher-density developments with integrated garages. A building's available space and road approach determine how much parking it can provide. The building inspector shows the entrance, capacity, reservations and occupancy.

Open **Public transport → Parking garages** to build a multi-storey garage or an underground garage with a plaza. Click a curb to select the entrance, then click again to build. The inspector shows daily upkeep and lets you close the garage to new arrivals before demolition.

### Try the demo cities

Run `make demo-cities` from the repository root. The generator writes **Starter Town** and **Showcase City** to `world/`, replacing any saves with the same slot IDs. Saves from an older game version are never overwritten, so move old copies of these two slots out of `world/` first. Open either city from **Load**, or use **Continue** for the most recent one.

- **Starter Town** has a small zoned grid, utilities, and a road to the rail freight terminal. Resume time to watch the first residents move in and staff the town.
- **Showcase City** has grown for over three game days. Try its staffed services, traffic and utility overlays, two bus loops, Budget, and City Stats.

For a separate save directory, run `cargo run --locked --release -p scenarios -- demo-cities --save-root <dir>` and launch with `cargo run --locked --release -p native_app -- --save-dir <dir>`. Camera position and time speed use the game's normal settings when you load. Press **Space** to pause if time is running, and pan toward the freight terminal near map coordinates `(4300, 6300)`. Both cities lie just west of it.

### Try Lesce, Slovenia

Run `make osm-lesce` and open **Lesce, Slovenia** from **Load**. The Free-build slot uses local OpenStreetMap road and rail geometry, occupied houses, and zoning from mapped buildings and land use. The import report identifies supplemental employment, utilities, freight and motorway turnarounds. Bridges and tunnels are rendered flat. Road boundary stubs are cosmetic, and outside trade uses freight rail. Lesce earns high income under the game's default tax rates, so the opening treasury grows quickly during free build.

The pinned extract opens with 2,921 residents in 1,375 homes, $250,000 in the treasury, and full utility service. The opening has two mapped fire stations and a supplemental station between Lesce and Radovljica.

After three game days it has 3,154 residents in 1,373 homes, and every standing building has utilities at each four-hour sample. The treasury gains about $97,000–$109,000 per game day.

The default extract cache is `target/osm-cache/lesce-20261122-signals.overpass.json`. Set `EGR_OSM_CACHE` to choose another cache directory or `EGR_OSM_INPUT` to use a local Overpass response without fetching. The fetch uses `curl` and `jq`, and the generator uses `sha256sum`. Set `EGR_OSM_SAVE_ROOT` to change the default `world/` save root. Use `EGR_OSM_FLAGS=--check` to run the three-game-day growth, utilities, employment and freight checks before publication. The check currently counts rubble from demolished buildings as missing utilities, so it stops at hour 4 on the pinned extract. Use `--replace` in `EGR_OSM_FLAGS` to explicitly replace an existing Lesce slot.

On Linux, run `make osm-lesce-shots EGR_OSM_SAVE_ROOT=<dir>` to capture the opening camera, zoning and traffic under Xvfb. The generated slot, import report and attribution are local artifacts.

Map data © OpenStreetMap contributors, available under the [Open Database License (ODbL)](https://www.openstreetmap.org/copyright).

## How to play

A small tutorial is available on the [github wiki]((https://github.com/Uriopass/Egregoria/wiki/Introduction-Guide)) to get you started.

## Devblog  

I keep a blog about Egregoria's development [here](http://douady.paris/blog/index.html).

## Building the project

### Git LFS

This project uses Git LFS to track assets, therefore if you want to build your own copy you will need to install [Git LFS](https://git-lfs.github.com/).

Once installed, you should be able to clone the repo and fetch the assets:

```bash
git clone https://github.com/Uriopass/Egregoria
cd Egregoria
git lfs pull
```

### Windows/Mac
I personally use Windows 10 and Mac OS 10.11, and it compiles fine once the [rust toolchain is installed](https://www.rust-lang.org/tools/install).
```bash
cargo run --release
```

Don't forget to add the `--release` flag, otherwise the game will be very slow.  
Don't forget to pull the lfs files, otherwise the game will crash with a file not found error.

### Ubuntu/Debian on x11
There are a few libraries to install that some of my dependencies need:

```
sudo apt-get install libasound2-dev libudev-dev pkg-config libx11-dev
cargo run --release
```

Don't forget to add the `--release` flag, otherwise the game will be very slow.  
Don't forget to pull the lfs files, otherwise the game will crash with a file not found error.

A GitHub Action tests the builds on Ubuntu.

## Why Egregoria ?

An Egregor is an autonomous psychic entity made up of, and influencing, the thoughts of a group of people.  
It represents emergence at its purest form, where individuals come together to become a collective force.

## Credits

- [`@dabreegster`](https://github.com/dabreegster): For inspiration on the map model
- PBR Shaders are adapted from [LearnOpenGL](https://learnopengl.com/PBR/Theory)
