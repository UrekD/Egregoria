//! Solar farm (area): drag a rectangle on the 8 m zone grid to place a solar
//! farm whose power output scales with its zone area, and drag a zone corner
//! of an existing facility to resize it.
//!
//! Placement commits a `MapBuildSpecialBuilding` with the rectangle as both
//! footprint and zone, through the normal prepare/commit validation; resizing
//! commits `UpdateZone`. The readout repeats the simulation's power formula
//! (`SiteLoad` in `map_dynamic/utilities.rs`): an unstaffed plant produces
//! `power_production * zone.area / MAX_ZONE_AREA`.

use crate::gui::notifications::command_message;
use crate::gui::{ErrorTooltip, PlacementPreview, PotentialCommands, Tool};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::{vec2, Polygon, Vec2, OBB};
use ordered_float::OrderedFloat;
use prototypes::{try_prototype, GoodsCompanyID, GoodsCompanyPrototype, Power};
use simulation::map::{
    BuildingID, BuildingKind, Map, ProjectFilter, ProjectKind, RoadID, Zone, ZONE_CELL_SIZE,
    MAX_ZONE_AREA, MAX_ZONE_PERIMETER,
};
use simulation::world_command::WorldCommand;
use simulation::Simulation;
use std::borrow::Cow;

/// The goods company this tool places.
pub fn solar_company() -> GoodsCompanyID {
    GoodsCompanyID::new("solar-panel")
}

/// Corner handles grab radius, in metres.
const HANDLE_SNAP_M: f32 = 8.0;
/// Smallest drag rectangle: 2 × 2 grid cells = 16 × 16 m.
const MIN_SIDE_CELLS: f32 = 2.0;
/// How far a road may be from the rectangle for road access.
const ROAD_REACH_M: f32 = 24.0;

#[derive(Debug, Default)]
pub struct SolarFarmState {
    /// In-progress rectangle drag, as the start cell in 8 m grid coordinates.
    drag_start: Option<Vec2>,
    /// In-progress corner resize of an existing zone.
    resize: Option<ResizeDrag>,
}

#[derive(Debug)]
struct ResizeDrag {
    building: BuildingID,
    vertex: usize,
    filldir: Vec2,
    /// The dragged corner, snapped to the 8 m grid.
    moved: Vec2,
}

impl SolarFarmState {
    pub(crate) fn cancel(&mut self) {
        *self = SolarFarmState::default();
    }

    #[cfg(test)]
    pub(crate) fn gesture_is_clear(&self) -> bool {
        self.drag_start.is_none() && self.resize.is_none()
    }
}

impl ResizeDrag {
    /// The dragged corner moves to `moved`; for a rectangular zone the two
    /// adjacent corners slide along their edges so the facility stays an
    /// axis-aligned rectangle on the grid. Any other polygon moves the single
    /// vertex (fine edits stay with the zone edit tool).
    fn polygon(&self, zone: &Zone) -> Polygon {
        let points = zone.poly.as_slice();
        let n = points.len();
        if n == 4 {
            let dragged = points[self.vertex];
            let next = points[(self.vertex + 1) % n];
            let prev = points[(self.vertex + n - 1) % n];
            return Polygon(
                points
                    .iter()
                    .enumerate()
                    .map(|(i, &p)| {
                        if i == self.vertex {
                            self.moved
                        } else if i == (self.vertex + 1) % n {
                            if p.y == dragged.y {
                                vec2(p.x, self.moved.y)
                            } else {
                                vec2(self.moved.x, p.y)
                            }
                        } else if i == (self.vertex + n - 1) % n {
                            if p.x == dragged.x {
                                vec2(self.moved.x, p.y)
                            } else {
                                vec2(p.x, self.moved.y)
                            }
                        } else {
                            p
                        }
                    })
                    .collect(),
            );
        }
        points
            .iter()
            .enumerate()
            .map(|(i, &p)| {
                if i == self.vertex {
                    self.moved
                } else {
                    p
                }
            })
            .collect()
    }

    fn command(&self, zone: &Zone) -> WorldCommand {
        WorldCommand::UpdateZone {
            building: self.building,
            zone: Zone::new(self.polygon(zone), self.filldir),
        }
    }
}

/// The simulation's power formula for an unstaffed zoned plant:
/// `power_production * zone.area / MAX_ZONE_AREA` (`effective_load` in
/// `map_dynamic/utilities.rs`, where `n_workers = 0` keeps staffing at 1).
pub fn expected_power(prototype_power: Option<Power>, area: f32) -> Power {
    prototype_power.map_or(Power::ZERO, |power| {
        Power::new(
            (power.watts() as f64 * f64::from(area) / f64::from(MAX_ZONE_AREA)).round() as i64,
        )
    })
}

fn cell(pointer: Vec2) -> Vec2 {
    (pointer / ZONE_CELL_SIZE).floor()
}

fn snap(pointer: Vec2) -> Vec2 {
    cell(pointer) * ZONE_CELL_SIZE
}

/// Width and height of an axis-aligned OBB.
fn obb_size(rect: &OBB) -> Vec2 {
    let ll = rect
        .corners
        .iter()
        .copied()
        .reduce(|a, b| a.min(b))
        .unwrap_or(Vec2::ZERO);
    let ur = rect
        .corners
        .iter()
        .copied()
        .reduce(|a, b| a.max(b))
        .unwrap_or(Vec2::ZERO);
    ur - ll
}

/// The grid-aligned rectangle spanned by two cells, clipped to the map bounds.
fn drag_rect(start: Vec2, end: Vec2, map: &Map) -> Option<OBB> {
    let bounds = map.environment().bounds();
    let ll = (start.min(end) * ZONE_CELL_SIZE)
        .max((bounds.ll / ZONE_CELL_SIZE).ceil() * ZONE_CELL_SIZE);
    let ur = ((start.max(end) + Vec2::splat(1.0)) * ZONE_CELL_SIZE)
        .min((bounds.ur / ZONE_CELL_SIZE).floor() * ZONE_CELL_SIZE);
    let size = ur - ll;
    (size.x > 0.0 && size.y > 0.0).then(|| OBB::new((ll + ur) * 0.5, Vec2::X, size.x, size.y))
}

fn nearest_driving_road(map: &Map, rect: &OBB) -> Option<RoadID> {
    // Reach scales with the rectangle so big farms can still find a road, the
    // same way the special-building snap uses half the footprint diagonal.
    let reach = obb_size(rect).mag() * 0.5 + ROAD_REACH_M;
    let reach_rect = rect.expand(reach);
    map.spatial_map()
        .query(reach_rect, ProjectFilter::ROAD)
        .filter_map(|project| match project {
            ProjectKind::Road(id) => Some(id),
            _ => None,
        })
        .find(|&id| !map.roads()[id].is_walking_path())
}

/// Zone corners of existing zoned facilities within the handle snap radius.
fn zone_corner_near(map: &Map, pointer: Vec2) -> Option<(BuildingID, usize, Vec2)> {
    let mut best: Option<(OrderedFloat<f32>, BuildingID, usize, Vec2)> = None;
    for building in map.buildings().values() {
        let Some(zone) = building.zone.as_ref() else {
            continue;
        };
        for (i, &corner) in zone.poly.iter().enumerate() {
            let distance = corner.distance2(pointer);
            if distance <= HANDLE_SNAP_M * HANDLE_SNAP_M
                && best
                    .as_ref()
                    .is_none_or(|(best_distance, ..)| distance < best_distance.0)
            {
                best = Some((OrderedFloat(distance), building.id, i, zone.filldir));
            }
        }
    }
    best.map(|(_, id, vertex, filldir)| (id, vertex, filldir))
}

pub fn solarfarm(sim: &Simulation, uiworld: &UiWorld) {
    profiling::scope!("gui::solarfarm");
    let mut state = uiworld.write::<SolarFarmState>();
    if *uiworld.read::<Tool>() != Tool::SolarFarm {
        *state = SolarFarmState::default();
        return;
    }
    // run_ui_systems clears PlacementPreview for every tool but SpecialBuilding,
    // so re-arm the power-plant overlay while this tool is active.
    uiworld.write::<PlacementPreview>().company = Some(solar_company());
    uiworld.write::<PotentialCommands>().0.clear();

    let Some(prototype) = try_prototype(solar_company()) else {
        return;
    };

    let input = uiworld.read::<InputMap>();
    let over_ui = goryak::pointer_over_ui(input.screen.x, input.screen.y)
        || engine::pointer_over_egui(input.screen);
    let pointer = input
        .unprojected
        .filter(|p| p.is_finite())
        .map(|p| p.xy())
        .filter(|_| !over_ui);
    let pressed =
        input.just_act.contains(&InputAction::Select) && !over_ui && uiworld.can_author();
    let held = input.act.contains(&InputAction::Select);
    let map = sim.map();
    let mut draw = uiworld.write::<ImmediateDraw>();

    // Corner resize of an existing facility.
    if let Some(resize) = state.resize.as_mut() {
        let Some(building) = map.get(resize.building) else {
            state.resize = None;
            return;
        };
        let Some(zone) = building.zone.clone() else {
            state.resize = None;
            return;
        };
        if let Some(pointer) = pointer {
            resize.moved = snap(pointer);
        }
        let command = resize.command(&zone);
        let height = map
            .environment()
            .height(building.obb.center())
            .unwrap_or(0.0);
        let poly = resize.polygon(&zone);
        let (message, valid) = resize_feedback(sim, &poly, &command);
        draw_zone(&mut draw, &poly, height, valid);
        if let Some(message) = message {
            *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
        }
        if !held {
            if valid {
                uiworld.commands().push(command);
            }
            state.resize = None;
        }
        return;
    }

    // New rectangle drag.
    if let Some(start) = state.drag_start {
        let Some(pointer) = pointer else {
            state.drag_start = None;
            return;
        };
        let end = cell(pointer);
        let moved = start != end;
        let feedback = match drag_rect(start, end, &map) {
            Some(rect)
                if moved
                    && obb_size(&rect).x >= MIN_SIDE_CELLS * ZONE_CELL_SIZE
                    && obb_size(&rect).y >= MIN_SIDE_CELLS * ZONE_CELL_SIZE =>
            {
                let height = map.environment().height(rect.center()).unwrap_or(0.0);
                let (message, valid, command) = build_feedback(sim, &map, &rect, prototype);
                if let Some(WorldCommand::MapBuildSpecialBuilding { pos, .. }) = &command {
                    draw_rect(&mut draw, *pos, height, valid);
                }
                (message, valid, command)
            }
            Some(_) => (
                Cow::Borrowed("Drag a bigger rectangle: a solar farm needs at least 16 × 16 m"),
                false,
                None,
            ),
            None => (
                Cow::Borrowed("The rectangle is outside the map"),
                false,
                None,
            ),
        };
        let (message, valid, command) = feedback;
        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
        if !held {
            if let Some(command) = command.filter(|_| valid) {
                uiworld.commands().push(command);
            }
            state.drag_start = None;
        }
        return;
    }

    // Idle: offer corner handles on existing zones, then start a new drag.
    let Some(pointer) = pointer else {
        return;
    };
    if let Some((building, vertex, filldir)) = zone_corner_near(&map, pointer) {
        let height = map
            .get(building)
            .and_then(|b| b.zone.as_ref())
            .map_or(0.0, |zone| {
                map.environment()
                    .height(zone.poly.barycenter())
                    .unwrap_or(0.0)
            });
        if let Some(corner) = map
            .get(building)
            .and_then(|b| b.zone.as_ref())
            .and_then(|zone| zone.poly.as_slice().get(vertex).copied())
        {
            draw.circle(corner.z(height + 0.3), 5.0).color(simulation::colors().gui_success);
        }
        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(Cow::Borrowed(
            "Drag this corner to resize the facility (8 m grid)",
        ));
        if pressed {
            state.resize = Some(ResizeDrag {
                building,
                vertex,
                filldir,
                moved: snap(pointer),
            });
        }
        return;
    }
    if pressed {
        state.drag_start = Some(cell(pointer));
    } else {
        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(Cow::Borrowed(
            "Drag a rectangle on the 8 m grid: solar farm output scales with its area",
        ));
    }
}

/// Build the `MapBuildSpecialBuilding` for a dragged rectangle, validate it and
/// produce the readout. Returns `(status, valid, command)`.
fn build_feedback(
    sim: &Simulation,
    map: &Map,
    rect: &OBB,
    prototype: &GoodsCompanyPrototype,
) -> (Cow<'static, str>, bool, Option<WorldCommand>) {
    // The raw command validation only checks buildings; the tool also keeps the
    // rectangle clear of roads and junctions, like the special-building snap.
    if map
        .spatial_map()
        .query(*rect, ProjectFilter::ROAD | ProjectFilter::INTER | ProjectFilter::BUILDING)
        .next()
        .is_some()
    {
        return (
            Cow::Borrowed("Intersecting with a road, junction or building"),
            false,
            None,
        );
    }
    let zone = Zone::new(Polygon::from(rect.corners.as_slice()), Vec2::X);
    let area = zone.area;
    let Some(road) = nearest_driving_road(map, rect) else {
        return (
            Cow::Borrowed("No road nearby — a solar farm needs road access"),
            false,
            None,
        );
    };
    let command = WorldCommand::MapBuildSpecialBuilding {
        pos: *rect,
        kind: BuildingKind::GoodsCompany(solar_company()),
        gen: prototype.bgen,
        zone: Some(zone),
        connected_road: Some(road),
    };
    let output = expected_power(prototype.power_production, area);
    match command.preview(sim) {
        Ok(preview) => (
            Cow::Owned(format!(
                "Solar farm · {area:.0} m² · {output} expected output · costs {}",
                preview.cost
            )),
            true,
            Some(command),
        ),
        Err(reason) => (
            command_message("MapBuildSpecialBuilding", reason),
            false,
            Some(command),
        ),
    }
}

/// Resize feedback: local zone limits first, then the authoritative preview.
fn resize_feedback(
    sim: &Simulation,
    poly: &Polygon,
    command: &WorldCommand,
) -> (Option<Cow<'static, str>>, bool) {
    let area = poly.area();
    let perimeter = poly.perimeter();
    if area > MAX_ZONE_AREA {
        return (
            Some(Cow::Owned(format!(
                "Area too big ({area:.0} > {MAX_ZONE_AREA} m²)"
            ))),
            false,
        );
    }
    if perimeter > MAX_ZONE_PERIMETER {
        return (
            Some(Cow::Owned(format!(
                "Perimeter too big ({perimeter:.0} > {MAX_ZONE_PERIMETER} m)"
            ))),
            false,
        );
    }
    match command.preview(sim) {
        Ok(preview) => (
            Some(Cow::Owned(format!(
                "Resize zone · {area:.0} m² · costs {}",
                preview.cost
            ))),
            true,
        ),
        Err(reason) => match command {
            WorldCommand::UpdateZone { .. } => (
                Some(command_message("UpdateZone", reason)),
                false,
            ),
            _ => (Some(command_message("MapBuildSpecialBuilding", reason)), false),
        },
    }
}

fn draw_zone(draw: &mut ImmediateDraw, poly: &Polygon, height: f32, valid: bool) {
    let color = if valid {
        simulation::colors().gui_primary
    } else {
        simulation::colors().gui_danger
    };
    for (p1, p2) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        draw.line(p1.z(height + 0.15), p2.z(height + 0.15), 2.0)
            .color(color);
    }
}

fn draw_rect(draw: &mut ImmediateDraw, rect: OBB, height: f32, valid: bool) {
    let color = if valid {
        simulation::colors().gui_primary
    } else {
        simulation::colors().gui_danger
    };
    draw.obb(rect, height + 0.1).color(color.a(0.3));
    draw_zone(draw, &Polygon::from(rect.corners.as_slice()), height, valid);
}

#[cfg(test)]
mod tests {
    use crate::gui::Tool;
    use crate::inputmap::{InputAction, InputMap};
    use crate::uiworld::UiWorld;
    use geom::{vec2, vec3};
    use scenarios::builders::grid_city;
    use scenarios::ScenarioCtx;
    use simulation::economy::Government;
    use simulation::SimulationOptions;

    use super::*;

    #[test]
    fn area1_expected_power_follows_the_simulation_formula() {
        // SiteLoad: power_production * staffing * zone.area / MAX_ZONE_AREA, and
        // the solar prototype is unstaffed (n_workers = 0 ⇒ staffing 1).
        let power = Some(Power::new(3_000_000));
        assert_eq!(expected_power(power, MAX_ZONE_AREA), Power::new(3_000_000));
        assert_eq!(
            expected_power(power, MAX_ZONE_AREA / 2.0),
            Power::new(1_500_000)
        );
        assert_eq!(expected_power(power, 10_000.0), Power::new(600_000));
        assert_eq!(expected_power(None, MAX_ZONE_AREA), Power::ZERO);
    }

    #[test]
    fn area1_drag_rect_snaps_to_the_eight_metre_grid() {
        scenarios::ensure_repo_root_cwd();
        let fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        let map = fixture.sim.map();
        let bounds = map.environment().bounds();
        // Cells (0,0) to (2,2): a 3 × 3 cell block on the 8 m grid.
        let rect = drag_rect(Vec2::ZERO, Vec2::splat(2.0), &map).unwrap();
        let [ll, ..] = rect.corners;
        assert_eq!(ll.x % ZONE_CELL_SIZE, 0.0);
        assert_eq!(ll.y % ZONE_CELL_SIZE, 0.0);
        let size = obb_size(&rect);
        assert_eq!(size.x % ZONE_CELL_SIZE, 0.0);
        assert_eq!(size.y % ZONE_CELL_SIZE, 0.0);
        assert!(size.x >= ZONE_CELL_SIZE && size.y >= ZONE_CELL_SIZE);
        assert!(ll.x >= bounds.ll.x && ll.y >= bounds.ll.y);
        let ur = ll + size;
        assert!(ur.x <= bounds.ur.x && ur.y <= bounds.ur.y);
    }

    /// One tool frame with the left button in the given state, at `at`.
    fn frame(uiw: &UiWorld, sim: &Simulation, press: Option<bool>, at: Vec2) {
        let mut input = uiw.write::<InputMap>();
        input.just_act.clear();
        input.act.clear();
        if let Some(pressed) = press {
            input.act.insert(InputAction::Select);
            if pressed {
                input.just_act.insert(InputAction::Select);
            }
        }
        input.screen = vec2(640.0, 360.0);
        input.unprojected = Some(vec3(at.x, at.y, 0.0));
        drop(input);
        solarfarm(sim, uiw);
    }

    fn fixture_with_roads() -> ScenarioCtx {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 2, 2, 160.0);
        fixture.sim.write::<Government>().money = prototypes::Money::new_bucks(1_000_000);
        fixture
    }

    #[test]
    fn area1_tool_drag_places_a_gridded_solar_farm_and_resizes_it() {
        let mut fixture = fixture_with_roads();
        let mut uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::SolarFarm;

        // Drag the 8 × 8 cell block inside the middle road block.
        frame(&mut uiw, &fixture.sim, Some(true), Vec2::splat(740.0));
        frame(&mut uiw, &fixture.sim, Some(false), Vec2::splat(820.0));
        frame(&mut uiw, &fixture.sim, None, Vec2::splat(820.0));
        let commands: Vec<WorldCommand> = uiw.commands().iter().cloned().collect();
        assert_eq!(commands.len(), 1, "the release commits one placement");
        let WorldCommand::MapBuildSpecialBuilding { pos, zone, .. } = &commands[0] else {
            panic!("expected a solar farm placement, got {commands:?}");
        };
        for corner in pos.corners {
            assert_eq!(corner.x % ZONE_CELL_SIZE, 0.0, "{corner:?} off grid");
            assert_eq!(corner.y % ZONE_CELL_SIZE, 0.0, "{corner:?} off grid");
        }
        let zone = zone.as_ref().expect("the farm carries its zone");
        assert_eq!(zone.area, 88.0 * 88.0);
        // 736..824 in both axes: eight cells per side.
        assert_eq!(obb_size(pos), Vec2::splat(88.0));

        fixture.sim.apply_commands(commands.iter());
        let built = fixture
            .sim
            .map()
            .buildings()
            .values()
            .find(|b| b.kind == BuildingKind::GoodsCompany(solar_company()))
            .expect("the farm was placed")
            .zone
            .clone()
            .expect("the placed farm keeps its zone");
        assert_eq!(built.area, zone.area);

        // Drag the far corner of the placed zone outwards: UpdateZone follows.
        *uiw.commands() = Default::default();
        let corner = built
            .poly
            .iter()
            .copied()
            .fold(Vec2::ZERO, |acc, p| acc.max(p));
        frame(&mut uiw, &fixture.sim, Some(true), corner + Vec2::splat(2.0));
        frame(&mut uiw, &fixture.sim, Some(false), corner + Vec2::splat(80.0));
        frame(&mut uiw, &fixture.sim, None, corner + Vec2::splat(80.0));
        let commands: Vec<WorldCommand> = uiw.commands().iter().cloned().collect();
        let WorldCommand::UpdateZone { zone, .. } = commands.first().expect("a resize command")
        else {
            panic!("expected UpdateZone, got {commands:?}");
        };
        let grown = zone.poly.iter().copied().fold(Vec2::ZERO, |acc, p| acc.max(p));
        assert_eq!(grown, corner + Vec2::splat(80.0));
        // The facility stays an axis-aligned rectangle on the 8 m grid: the
        // opposite corner is fixed and the dragged corner defines the bounds.
        assert_eq!(zone.poly.len(), 4);
        for p in zone.poly.iter() {
            assert!(p.x == 736.0 || p.x == 904.0, "{p:?} off the resized rectangle");
            assert!(p.y == 736.0 || p.y == 904.0, "{p:?} off the resized rectangle");
        }
        assert_eq!(zone.area, 168.0 * 168.0);
        assert!(zone.area > built.area);
        assert!(uiw
            .read::<SolarFarmState>()
            .gesture_is_clear());
    }

    #[test]
    fn area1_tool_rejects_overlapping_and_roadless_sites() {
        let fixture = fixture_with_roads();
        let mut uiw = UiWorld::with_defaults();
        *uiw.write::<Tool>() = Tool::SolarFarm;

        // A rectangle across a road cannot be placed.
        frame(&mut uiw, &fixture.sim, Some(true), vec2(760.0, 690.0));
        frame(&mut uiw, &fixture.sim, Some(false), vec2(840.0, 710.0));
        frame(&mut uiw, &fixture.sim, None, vec2(840.0, 710.0));
        assert!(
            uiw.commands().is_empty(),
            "a road overlap must not commit: {:?}",
            uiw.commands().iter().collect::<Vec<_>>()
        );
        let tooltip = uiw.read::<crate::gui::ErrorTooltip>().msg.clone();
        assert!(tooltip.is_some(), "the rejection explains itself");

        // Far from any road the farm has no access.
        *uiw.write::<crate::gui::ErrorTooltip>() = Default::default();
        frame(&mut uiw, &fixture.sim, Some(true), vec2(200.0, 200.0));
        frame(&mut uiw, &fixture.sim, Some(false), vec2(280.0, 280.0));
        frame(&mut uiw, &fixture.sim, None, vec2(280.0, 280.0));
        assert!(uiw.commands().is_empty(), "no road nearby must not commit");
        assert_eq!(
            uiw.read::<crate::gui::ErrorTooltip>().msg.as_deref(),
            Some("No road nearby — a solar farm needs road access")
        );
    }
}