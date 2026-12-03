use crate::gui::notifications::command_message;
use crate::gui::{ErrorTooltip, GuiState, Tool};
use crate::inputmap::{InputAction, InputMap};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::{vec2, LinearColor, Vec2, OBB};
use goryak::{
    button_secondary, minrow, on_secondary_container, padxy, selectable_label_primary, textc,
};
use prototypes::Money;
use simulation::economy::Government;
use simulation::map::districts::{
    DCell, DistrictID, DistrictMeter, DistrictState, Districts, DISTRICT_CELL_M, PALETTE_LEN,
};
use simulation::map::Environment;
use simulation::world_command::{Rejection, WorldCommand};
use simulation::Simulation;
use yakui::Color;

pub(crate) const PALETTE: [(&str, Color); PALETTE_LEN as usize] = [
    ("Blue", Color::rgb(74, 153, 230)),
    ("Orange", Color::rgb(240, 151, 66)),
    ("Green", Color::rgb(80, 175, 101)),
    ("Purple", Color::rgb(165, 121, 218)),
    ("Red", Color::rgb(226, 89, 92)),
    ("Teal", Color::rgb(54, 185, 171)),
    ("Yellow", Color::rgb(231, 193, 72)),
    ("Rose", Color::rgb(222, 131, 171)),
    ("Indigo", Color::rgb(110, 125, 219)),
    ("Rust", Color::rgb(188, 107, 76)),
    ("Lime", Color::rgb(146, 177, 68)),
    ("Mint", Color::rgb(107, 203, 151)),
    ("Sky", Color::rgb(99, 194, 221)),
    ("Plum", Color::rgb(170, 88, 154)),
    ("Sand", Color::rgb(199, 171, 130)),
    ("Slate", Color::rgb(137, 155, 175)),
];

pub(crate) fn swatch(index: u8) -> Color {
    PALETTE
        .get(usize::from(index))
        .map_or(Color::WHITE, |&(_, color)| color)
}

pub(crate) fn display_name(id: DistrictID, name: &str) -> String {
    if name.trim().is_empty() {
        format!("District {}", id.0)
    } else {
        name.to_owned()
    }
}

pub(crate) fn available() -> bool {
    WorldCommand::district_edits_available()
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Brush {
    Paint,
    Unpaint,
}

#[derive(Default)]
pub(crate) struct DistrictTool {
    pub(crate) selected: Option<DistrictID>,
    brush: Option<Brush>,
    drag_start: Option<Vec2>,
}

impl DistrictTool {
    pub(crate) fn activate(&mut self) {
        self.arm(self.selected.map(|_| Brush::Paint));
    }

    pub(crate) fn cancel(&mut self) {
        self.arm(None);
    }

    pub(crate) fn select(&mut self, id: DistrictID) {
        if self.selected != Some(id) {
            self.selected = Some(id);
            self.arm(Some(Brush::Paint));
        }
    }

    pub(crate) fn revalidate(&mut self, districts: &Districts) -> Result<(), Rejection> {
        let Some(id) = self.selected else {
            return Ok(());
        };
        let reason = match districts.defs.get(&id) {
            Some(district) if district.state == DistrictState::Active => return Ok(()),
            Some(_) => Rejection::DistrictRemoving,
            None => Rejection::UnknownDistrict,
        };
        self.selected = None;
        self.cancel();
        Err(reason)
    }

    fn arm(&mut self, brush: Option<Brush>) {
        self.brush = brush;
        self.drag_start = None;
    }
}

pub(crate) fn properties(uiw: &UiWorld, sim: &Simulation) {
    let districts = sim.read::<Districts>();
    let mut gui = uiw.write::<GuiState>();
    let panel = &mut gui.windows.districts;
    panel.refresh(uiw, &districts);
    let state = &mut panel.tool;
    let selected = state.selected.map(|id| (id, &districts.defs[&id]));
    padxy(12.0, 8.0, || {
        minrow(8.0, || {
            if button_secondary("Manage districts").show().clicked {
                panel.open ^= true;
            }
            if selected.is_some()
                && selectable_label_primary(state.brush == Some(Brush::Paint), "Paint").clicked
            {
                state.arm(Some(Brush::Paint));
            }
            if selectable_label_primary(state.brush == Some(Brush::Unpaint), "Unpaint").clicked {
                state.arm(Some(Brush::Unpaint));
            }
            let hint = match (state.brush, selected) {
                (Some(Brush::Paint), Some((id, district))) => {
                    format!("Drag to paint {}", display_name(id, &district.name))
                }
                (Some(Brush::Unpaint), _) => "Drag to clear district cells".into(),
                (None, Some(_)) => "Choose Paint or Unpaint".into(),
                _ => "Select a district to paint".into(),
            };
            textc(on_secondary_container(), hint);
        });
    });
}

pub(crate) fn update(sim: &Simulation, uiw: &UiWorld) {
    let active = *uiw.read::<Tool>() == Tool::District;
    if !available() {
        if active {
            super::close_tool(uiw);
        }
        return;
    }

    let districts = sim.read::<Districts>();
    let mut gui = uiw.write::<GuiState>();
    let panel = &mut gui.windows.districts;
    panel.refresh(uiw, &districts);
    let state = &mut panel.tool;
    if !active {
        state.cancel();
        return;
    }
    update_brush(sim, uiw, &districts, state);
}

fn update_brush(sim: &Simulation, uiw: &UiWorld, districts: &Districts, state: &mut DistrictTool) {
    let input = uiw.read::<InputMap>();
    let blocked = input.act.contains(&InputAction::CameraRotate)
        || goryak::pointer_over_ui(input.screen.x, input.screen.y)
        || engine::pointer_over_egui(input.screen);
    let Some(pointer) = input.unprojected.filter(|p| p.is_finite() && !blocked) else {
        state.drag_start = None;
        return;
    };

    let target = match state.brush {
        Some(Brush::Paint) => {
            let Some(id) = state.selected else {
                return;
            };
            Some(id)
        }
        Some(Brush::Unpaint) => None,
        None => return,
    };
    let cell = (pointer.xy() / DISTRICT_CELL_M).floor();
    let can_author = uiw.can_author();
    if input.just_act.contains(&InputAction::Select) && can_author {
        state.drag_start = Some(cell);
    }
    let area = paint_area(state.drag_start.unwrap_or(cell), cell);
    let commit = !input.act.contains(&InputAction::Select) && state.drag_start.take().is_some();

    let map = sim.map();
    let treasury = sim.read::<Government>().money;
    let mut draw = uiw.write::<ImmediateDraw>();
    let tooltip = match districts.prepare_paint(&map, &area, target, &mut DistrictMeter::default())
    {
        Ok(prepared) => {
            let refusal = affordability(prepared.cost, treasury).err();
            let brush_color = target.map_or(Color::rgb(237, 230, 215), |id| {
                swatch(districts.defs[&id].color)
            });
            for &cell in &prepared.cells {
                let current = districts.cells.get(&cell).copied();
                let color = if refusal.is_some() {
                    refused_color()
                } else if current == target {
                    LinearColor::gray(0.65)
                } else {
                    linear_color(brush_color)
                };
                draw_cell(&mut draw, map.environment(), cell, color);
            }
            if commit && can_author && refusal.is_none() && !prepared.cells.is_empty() {
                uiw.commands().push(WorldCommand::DistrictPaint {
                    area,
                    district: target,
                });
            }
            let (action, overlap) = if target.is_some() {
                ("Paint", "replaced")
            } else {
                ("Unpaint", "cleared")
            };
            let count = prepared.cells.len();
            let unit = if count == 1 { "cell" } else { "cells" };
            let mut detail = format!("{action} {count} {unit} · {}", prepared.cost);
            if prepared.replaced != 0 {
                detail.push_str(&format!(" · {} {overlap}", prepared.replaced));
            }
            if prepared.freed != 0 {
                detail.push_str(&format!(" · {} free from removal", prepared.freed));
            }
            ErrorTooltip {
                detail: Some(detail),
                msg: refusal.map(|reason| command_message("DistrictPaint", reason)),
                isworld: true,
            }
        }
        Err(reason) => {
            draw_outline(&mut draw, map.environment(), &area, refused_color());
            ErrorTooltip::new(command_message("DistrictPaint", reason))
        }
    };
    *uiw.write::<ErrorTooltip>() = tooltip;
}

/// Each gesture previews one grid-aligned command. P10-5 validates its maximum
/// side before rasterization, so even a drag across the map does bounded work.
fn paint_area(start: Vec2, end: Vec2) -> OBB {
    let ll = start.min(end) * DISTRICT_CELL_M;
    let ur = (start.max(end) + Vec2::splat(1.0)) * DISTRICT_CELL_M;
    let size = ur - ll;
    OBB::new((ll + ur) * 0.5, Vec2::X, size.x, size.y)
}

pub(crate) fn affordability(cost: Money, treasury: Money) -> Result<(), Rejection> {
    if cost > Money::ZERO && cost > treasury {
        Err(Rejection::InsufficientFunds)
    } else {
        Ok(())
    }
}

fn linear_color(color: Color) -> LinearColor {
    let color = color.to_linear();
    LinearColor::new(color.x, color.y, color.z, color.w)
}

fn refused_color() -> LinearColor {
    linear_color(Color::rgb(255, 104, 100))
}

fn draw_cell(draw: &mut ImmediateDraw, env: &Environment, (x, y): DCell, color: LinearColor) {
    let center = vec2(x as f32 + 0.5, y as f32 + 0.5) * DISTRICT_CELL_M;
    let side = DISTRICT_CELL_M - 1.0;
    let area = OBB::new(center, Vec2::X, side, side);
    draw.obb(area, env.height(center).unwrap_or_default() + 0.55)
        .color(color.a(0.38));
    draw_outline(draw, env, &area, color);
}

fn draw_outline(draw: &mut ImmediateDraw, env: &Environment, area: &OBB, color: LinearColor) {
    let points = area
        .corners
        .map(|p| p.z(env.height(p).unwrap_or_default() + 0.8));
    draw.polyline(Vec::from(points), 1.3, true).color(color);
}

#[cfg(test)]
mod tests {
    use super::*;
    use simulation::map::districts::District;

    fn fixture() -> (UiWorld, Simulation) {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        (
            UiWorld::with_defaults(),
            Simulation::new_authored_flat(1, 0).unwrap(),
        )
    }

    fn set_pointer(uiw: &UiWorld, x: f32, held: bool, pressed: bool) {
        let mut input = uiw.write::<InputMap>();
        input.unprojected = Some(vec2(x, 48.0).z0());
        input.act.clear();
        input.just_act.clear();
        if held {
            input.act.insert(InputAction::Select);
        }
        if pressed {
            input.just_act.insert(InputAction::Select);
        }
    }

    fn district(state: DistrictState) -> District {
        District {
            name: "Riverside".into(),
            color: 2,
            policy: Default::default(),
            state,
        }
    }

    #[test]
    fn p10_7a_live_protocol_hides_and_disarms_the_district_tool() {
        let (uiw, sim) = fixture();
        assert!(!available());
        crate::gui::toolbox::select_tool(
            &uiw,
            &sim,
            crate::gui::ToolSelection::parse("districts").unwrap(),
        );
        assert!(*uiw.read::<Tool>() == Tool::Hand);

        *uiw.write::<Tool>() = Tool::District;
        update(&sim, &uiw);
        assert!(*uiw.read::<Tool>() == Tool::Hand);
        assert!(uiw.commands().is_empty());
    }

    #[test]
    fn p10_7a_hover_quotes_overlap_and_emits_only_the_released_area() {
        let (uiw, sim) = fixture();
        let target = DistrictID(0);
        let other = DistrictID(1);
        let removing = DistrictID(2);
        {
            let mut districts = sim.write::<Districts>();
            districts
                .defs
                .insert(target, district(DistrictState::Active));
            districts
                .defs
                .insert(other, district(DistrictState::Active));
            districts
                .defs
                .insert(removing, district(DistrictState::Removing));
            districts.cells.insert((1, 1), other);
            districts.cells.insert((2, 1), removing);
        }
        let districts = sim.read::<Districts>();
        let mut state = DistrictTool::default();
        state.select(target);

        set_pointer(&uiw, 48.0, false, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert_eq!(
            uiw.read::<ErrorTooltip>().detail.as_deref(),
            Some("Paint 1 cell · 1$ · 1 replaced")
        );
        assert!(!uiw.read::<ImmediateDraw>().orders.is_empty());
        assert!(uiw.commands().is_empty());

        set_pointer(&uiw, 48.0, true, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        set_pointer(&uiw, 112.0, true, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert_eq!(
            uiw.read::<ErrorTooltip>().detail.as_deref(),
            Some("Paint 3 cells · 2$ · 1 replaced · 1 free from removal")
        );
        assert!(uiw.commands().is_empty());

        set_pointer(&uiw, 112.0, false, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        let commands = uiw.commands();
        let mut commands = commands.iter();
        let Some(command @ WorldCommand::DistrictPaint { area, district }) = commands.next() else {
            panic!("expected district paint");
        };
        assert_eq!(*district, Some(target));
        assert_eq!(
            area.corners,
            paint_area(Vec2::splat(1.0), vec2(3.0, 1.0)).corners
        );
        assert!(commands.next().is_none());
        assert_eq!(
            Government::quote_district_edit(command, &sim),
            Ok(Money::new_bucks(2))
        );
    }

    #[test]
    fn p10_7a_oversize_drag_and_unaffordable_unpaint_are_refused() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        {
            let mut districts = sim.write::<Districts>();
            districts.defs.insert(id, district(DistrictState::Active));
            districts.cells.insert((1, 1), id);
        }
        let districts = sim.read::<Districts>();
        let map = sim.map();
        let enormous = paint_area(Vec2::ZERO, Vec2::splat(1_000.0));
        let mut meter = DistrictMeter::default();
        assert_eq!(
            districts
                .prepare_paint(&map, &enormous, None, &mut meter)
                .err(),
            Some(Rejection::InvalidZone)
        );
        assert_eq!(meter.spent, 0);
        drop(map);

        sim.write::<Government>().money = Money::ZERO;
        let mut state = DistrictTool::default();
        state.arm(Some(Brush::Unpaint));
        set_pointer(&uiw, 48.0, true, true);
        update_brush(&sim, &uiw, &districts, &mut state);
        set_pointer(&uiw, 48.0, false, false);
        update_brush(&sim, &uiw, &districts, &mut state);
        assert_eq!(
            uiw.read::<ErrorTooltip>().detail.as_deref(),
            Some("Unpaint 1 cell · 1$ · 1 cleared")
        );
        assert_eq!(
            uiw.read::<ErrorTooltip>().msg.as_deref(),
            Some("Not enough money")
        );
        assert!(uiw.commands().is_empty());
    }

    #[test]
    fn p10_7a_escape_and_removal_clear_in_flight_paint() {
        let (uiw, sim) = fixture();
        let id = DistrictID(0);
        sim.write::<Districts>()
            .defs
            .insert(id, district(DistrictState::Active));
        {
            let mut gui = uiw.write::<GuiState>();
            let tool = &mut gui.windows.districts.tool;
            tool.select(id);
            tool.drag_start = Some(Vec2::splat(1.0));
        }
        *uiw.write::<Tool>() = Tool::District;
        assert!(super::super::cancel_interaction(&uiw));
        {
            let mut gui = uiw.write::<GuiState>();
            let tool = &mut gui.windows.districts.tool;
            assert!(tool.brush.is_none());
            assert!(tool.drag_start.is_none());
            tool.activate();
            tool.drag_start = Some(Vec2::splat(1.0));
        }
        sim.write::<Districts>().defs.get_mut(&id).unwrap().state = DistrictState::Removing;
        let mut gui = uiw.write::<GuiState>();
        let panel = &mut gui.windows.districts;
        panel.refresh(&uiw, &sim.read::<Districts>());
        assert!(panel.tool.selected.is_none());
        assert!(panel.tool.brush.is_none());
        assert!(panel.tool.drag_start.is_none());
        let io = uiw.read::<crate::uiworld::SaveLoadState>();
        assert_eq!(
            io.notice.as_ref().map(|(_, text)| text.as_str()),
            Some("The selected district is being removed")
        );
    }
}
