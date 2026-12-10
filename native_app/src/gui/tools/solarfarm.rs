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
use geom::{vec2, Polygon, Vec2, AABB, OBB};
use ordered_float::OrderedFloat;
use prototypes::{try_prototype, GoodsCompanyID, GoodsCompanyPrototype, Power};
use simulation::map::{
    BuildingID, BuildingKind, Map, Zone, MAX_ZONE_AREA, MAX_ZONE_PERIMETER, ZONE_CELL_SIZE,
};
use simulation::world_command::{Rejection, WorldCommand};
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
    original: Zone,
    start_cell: Vec2,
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
    fn polygon(&self, moved: Vec2) -> Polygon {
        let points = self.original.poly.as_slice();
        let corner = points[self.vertex];
        let mut points = points.to_vec();
        for point in &mut points {
            if point.x == corner.x {
                point.x = moved.x;
            }
            if point.y == corner.y {
                point.y = moved.y;
            }
        }
        Polygon(points)
    }

    fn is_current(&self, zone: &Zone) -> bool {
        self.original.poly.as_slice() == zone.poly.as_slice()
            && self.original.filldir == zone.filldir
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
    let ll =
        (start.min(end) * ZONE_CELL_SIZE).max((bounds.ll / ZONE_CELL_SIZE).ceil() * ZONE_CELL_SIZE);
    let ur = ((start.max(end) + Vec2::splat(1.0)) * ZONE_CELL_SIZE)
        .min((bounds.ur / ZONE_CELL_SIZE).floor() * ZONE_CELL_SIZE);
    let size = ur - ll;
    (size.x > 0.0 && size.y > 0.0).then(|| OBB::new((ll + ur) * 0.5, Vec2::X, size.x, size.y))
}

fn axis_aligned_rect(poly: &Polygon) -> bool {
    let [a, b, c, d] = poly.as_slice() else {
        return false;
    };
    (a.x != c.x && a.y != c.y)
        && ((a.x == b.x && b.y == c.y && c.x == d.x && d.y == a.y)
            || (a.y == b.y && b.x == c.x && c.y == d.y && d.x == a.x))
}

fn zone_corner_near(map: &Map, pointer: Vec2) -> Option<(BuildingID, usize, &Zone)> {
    let search = AABB::centered(pointer, Vec2::splat(2.0 * HANDLE_SNAP_M));
    map.spatial_map()
        .building_candidates(search)
        .filter_map(|id| {
            let building = map.get(id)?;
            let zone = building.zone.as_ref()?;
            (building.kind.is_solar_farm() && axis_aligned_rect(&zone.poly)).then_some((id, zone))
        })
        .flat_map(|(id, zone)| {
            zone.poly.iter().enumerate().map(move |(vertex, corner)| {
                (OrderedFloat(corner.distance2(pointer)), id, vertex, zone)
            })
        })
        .filter(|(distance, ..)| distance.0 <= HANDLE_SNAP_M * HANDLE_SNAP_M)
        .min_by_key(|&(distance, id, vertex, _)| (distance, id, vertex))
        .map(|(_, id, vertex, zone)| (id, vertex, zone))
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
    let map = sim.map();
    let over_ui = goryak::pointer_over_ui(input.screen.x, input.screen.y)
        || engine::pointer_over_egui(input.screen);
    let pointer = input
        .unprojected
        .filter(|p| p.is_finite())
        .map(|p| p.xy())
        .filter(|&p| !over_ui && map.environment().bounds().contains(p));
    let pressed = input.just_act.contains(&InputAction::Select) && !over_ui && uiworld.can_author();
    let held = input.act.contains(&InputAction::Select);
    let mut draw = uiworld.write::<ImmediateDraw>();

    if let Some(resize) = state.resize.as_ref() {
        let Some((pointer, building)) = pointer.zip(map.get(resize.building)).filter(|(_, b)| {
            b.kind.is_solar_farm() && b.zone.as_ref().is_some_and(|zone| resize.is_current(zone))
        }) else {
            state.resize = None;
            return;
        };
        let target = snap(pointer);
        if cell(pointer) != resize.start_cell && target != resize.original.poly[resize.vertex] {
            let poly = resize.polygon(target);
            let (message, command) = resize_feedback(
                sim,
                resize.building,
                Zone::new(poly.clone(), resize.original.filldir),
                prototype,
            );
            draw_zone(&mut draw, &poly, building.height, command.is_some());
            *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
            if !held && uiworld.can_author() {
                uiworld.commands().extend(command);
            }
        }
        if !held {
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
        let (message, command) = if let Some(rect) = drag_rect(start, end, &map) {
            let size = obb_size(&rect);
            let (message, command) = if moved
                && size.x >= MIN_SIDE_CELLS * ZONE_CELL_SIZE
                && size.y >= MIN_SIDE_CELLS * ZONE_CELL_SIZE
            {
                build_feedback(sim, &map, &rect, prototype)
            } else {
                (
                    Cow::Borrowed("Drag a bigger rectangle: a solar farm needs at least 16 × 16 m"),
                    None,
                )
            };
            let height = map.environment().height(rect.center()).unwrap_or(0.0);
            draw_rect(&mut draw, rect, height, command.is_some());
            (message, command)
        } else {
            (Cow::Borrowed("The rectangle is outside the map"), None)
        };
        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(message);
        if !held {
            if uiworld.can_author() {
                uiworld.commands().extend(command);
            }
            state.drag_start = None;
        }
        return;
    }

    let Some(pointer) = pointer else {
        return;
    };
    if let Some((building, vertex, zone)) = zone_corner_near(&map, pointer) {
        let height = map.buildings()[building].height;
        draw.circle(zone.poly[vertex].z(height + 0.3), 5.0)
            .color(simulation::colors().gui_success);
        *uiworld.write::<ErrorTooltip>() = ErrorTooltip::new(Cow::Borrowed(
            "Drag this corner to resize the solar farm (8 m grid)",
        ));
        if pressed {
            state.resize = Some(ResizeDrag {
                building,
                vertex,
                original: zone.clone(),
                start_cell: cell(pointer),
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

fn build_feedback(
    sim: &Simulation,
    map: &Map,
    rect: &OBB,
    prototype: &GoodsCompanyPrototype,
) -> (Cow<'static, str>, Option<WorldCommand>) {
    let zone = Zone::new(Polygon::from(rect.corners.as_slice()), Vec2::X);
    let area = zone.area;
    let connected_road = map.solar_access_road(rect, &zone, prototype.bgen);
    let command = WorldCommand::MapBuildSpecialBuilding {
        pos: *rect,
        kind: BuildingKind::GoodsCompany(solar_company()),
        gen: prototype.bgen,
        zone: Some(zone),
        connected_road,
    };
    let output = expected_power(prototype.power_production, area);
    match command.preview(sim) {
        Ok(preview) => (
            Cow::Owned(format!(
                "Solar farm · {area:.0} m² · {output} expected output · costs {}",
                preview.cost
            )),
            Some(command),
        ),
        Err(reason) => (solar_rejection("MapBuildSpecialBuilding", reason), None),
    }
}

fn resize_feedback(
    sim: &Simulation,
    building: BuildingID,
    zone: Zone,
    prototype: &GoodsCompanyPrototype,
) -> (Cow<'static, str>, Option<WorldCommand>) {
    let area = zone.area;
    let perimeter = zone.poly.perimeter();
    if area > MAX_ZONE_AREA {
        return (
            format!("Area too big ({area:.0} > {MAX_ZONE_AREA} m²)").into(),
            None,
        );
    }
    if perimeter > MAX_ZONE_PERIMETER {
        return (
            format!("Perimeter too big ({perimeter:.0} > {MAX_ZONE_PERIMETER} m)").into(),
            None,
        );
    }
    let command = WorldCommand::UpdateZone { building, zone };
    match command.preview(sim) {
        Ok(preview) => {
            let output = expected_power(prototype.power_production, area);
            let (action, amount) = if preview.cost < prototypes::Money::ZERO {
                ("refunds", -preview.cost)
            } else {
                ("costs", preview.cost)
            };
            (
                format!("Resize solar farm · {area:.0} m² · {output} expected output · {action} {amount}").into(),
                Some(command),
            )
        }
        Err(reason) => (solar_rejection("UpdateZone", reason), None),
    }
}

fn solar_rejection(command: &str, reason: Rejection) -> Cow<'static, str> {
    match reason {
        Rejection::InvalidConnection => {
            "A solar farm needs a nearby road with a driving lane".into()
        }
        Rejection::RoadOverlap => "The solar farm overlaps a road or junction".into(),
        Rejection::InvalidZone if command == "UpdateZone" => {
            "The zone must stay within the map and cover the farm's centre".into()
        }
        _ => command_message(command, reason),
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

        // Drag inside the middle road block.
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
        // 736..824 in both axes: eleven cells per side.
        assert_eq!(obb_size(pos), Vec2::splat(88.0));

        fixture.sim.apply_commands(commands.iter());
        let (id, built) = {
            let map = fixture.sim.map();
            let farm = map
                .buildings()
                .values()
                .find(|b| b.kind.is_solar_farm())
                .unwrap();
            (farm.id, farm.zone.clone().unwrap())
        };
        assert_eq!(built.area, zone.area);

        // Drag the far corner of the placed zone outwards: UpdateZone follows.
        *uiw.commands() = Default::default();
        let corner = built
            .poly
            .iter()
            .copied()
            .fold(Vec2::ZERO, |acc, p| acc.max(p));
        let start = corner + Vec2::splat(2.0);
        frame(&mut uiw, &fixture.sim, Some(true), start);
        frame(&mut uiw, &fixture.sim, None, corner + Vec2::splat(80.0));
        assert!(
            uiw.commands().is_empty(),
            "the nearby road blocks expansion"
        );

        let end = corner + Vec2::splat(24.0);
        frame(&mut uiw, &fixture.sim, Some(true), start);
        frame(&mut uiw, &fixture.sim, Some(false), end);
        frame(&mut uiw, &fixture.sim, None, Vec2::splat(-8.0));
        assert!(uiw.commands().is_empty(), "release outside the map cancels");

        let amended = OBB::new(vec2(780.0, 780.0), Vec2::X, 80.0, 80.0);
        let amend = WorldCommand::UpdateZone {
            building: id,
            zone: Zone::new(Polygon::from(amended.corners.as_slice()), Vec2::X),
        };
        frame(&mut uiw, &fixture.sim, Some(true), start);
        fixture.sim.apply_commands([&amend]);
        frame(&mut uiw, &fixture.sim, None, end);
        assert!(uiw.commands().is_empty(), "an intervening edit cancels");
        let restore = WorldCommand::UpdateZone {
            building: id,
            zone: built.clone(),
        };
        fixture.sim.apply_commands([&restore]);

        frame(&mut uiw, &fixture.sim, Some(true), start);
        frame(&mut uiw, &fixture.sim, Some(false), end);
        frame(&mut uiw, &fixture.sim, None, end);
        let commands: Vec<WorldCommand> = uiw.commands().iter().cloned().collect();
        assert_eq!(commands.len(), 1);
        let WorldCommand::UpdateZone { zone, .. } = commands.first().expect("a resize command")
        else {
            panic!("expected UpdateZone, got {commands:?}");
        };
        let grown = zone
            .poly
            .iter()
            .copied()
            .fold(Vec2::ZERO, |acc, p| acc.max(p));
        assert_eq!(grown, end);
        // The facility stays an axis-aligned rectangle on the 8 m grid: the
        // opposite corner is fixed and the dragged corner defines the bounds.
        assert_eq!(zone.poly.len(), 4);
        for p in zone.poly.iter() {
            assert!(
                p.x == 736.0 || p.x == 848.0,
                "{p:?} off the resized rectangle"
            );
            assert!(
                p.y == 736.0 || p.y == 848.0,
                "{p:?} off the resized rectangle"
            );
        }
        assert_eq!(zone.area, 112.0 * 112.0);
        assert!(zone.area > built.area);
        fixture.sim.apply_commands(commands.iter());
        assert_eq!(
            fixture
                .sim
                .map()
                .get(id)
                .unwrap()
                .zone
                .as_ref()
                .unwrap()
                .area,
            zone.area
        );
        assert!(uiw.read::<SolarFarmState>().gesture_is_clear());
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
        assert_eq!(
            tooltip.as_deref(),
            Some("The solar farm overlaps a road or junction")
        );
        let draw = uiw.read::<ImmediateDraw>();
        let danger: [f32; 4] =
            geom::LinearColor::from(simulation::colors().gui_danger.a(0.3)).into();
        assert!(draw.orders.iter().any(|order| {
            matches!(
                order.kind,
                crate::rendering::immediate::OrderKind::OBB { .. }
            ) && <[f32; 4]>::from(order.color) == danger
        }));
        drop(draw);

        // Far from any road the farm has no access.
        *uiw.write::<crate::gui::ErrorTooltip>() = Default::default();
        frame(&mut uiw, &fixture.sim, Some(true), vec2(200.0, 200.0));
        frame(&mut uiw, &fixture.sim, Some(false), vec2(280.0, 280.0));
        frame(&mut uiw, &fixture.sim, None, vec2(280.0, 280.0));
        assert!(uiw.commands().is_empty(), "no road nearby must not commit");
        assert_eq!(
            uiw.read::<crate::gui::ErrorTooltip>().msg.as_deref(),
            Some("A solar farm needs a nearby road with a driving lane")
        );
    }
}
