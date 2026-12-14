use crate::gui::selectable::select_radius;
use crate::gui::{InspectedBuilding, InspectedEntity};
use crate::rendering::immediate::ImmediateDraw;
use crate::uiworld::UiWorld;
use geom::Color;
use simulation::transportation::Location;
use simulation::{AnyEntity, Simulation};

/// InspectedAura shows the circle around the inspected entity
pub fn inspected_aura(sim: &Simulation, uiworld: &UiWorld) {
    profiling::scope!("gui::inspected_aura");
    let mut inspected = uiworld.write::<InspectedEntity>();
    let mut inspected_b = uiworld.write::<InspectedBuilding>();
    let map = sim.map();
    let mut draw = uiworld.write::<ImmediateDraw>();

    if let Some(sel) = inspected.e {
        let mut pos = sim.pos_any(sel);

        if let AnyEntity::HumanID(id) = sel {
            match sim.world().get(id) {
                Some(human) => {
                    let loc = &human.location;
                    match *loc {
                        Location::Outside => {}
                        Location::Vehicle(v) | Location::Transit(v) => pos = sim.pos(v),
                        Location::RailTransit(train) => pos = sim.pos(train),
                        Location::TransitHeld => {}
                        Location::Building(b) => pos = map.buildings().get(b).map(|b| b.door_pos),
                    }
                }
                // The resident despawned between frames; drop the stale selection.
                None => inspected.e = None,
            }
        }

        if let Some(pos) = pos {
            let select_radius = select_radius(sel);

            if select_radius > 0.0 {
                draw.stroke_circle(pos.up(0.25), select_radius, (select_radius * 0.01).max(0.1))
                    .color(Color::gray(0.7));
            }
        }
    }

    if let Some(sel) = inspected_b.e {
        let Some(b) = map.buildings().get(sel) else {
            inspected_b.e = None;
            return;
        };

        // already shown by zonedit
        if b.zone.is_some() {
            return;
        }

        draw.obb(b.obb, b.height + 0.01)
            .color(simulation::colors().gui_primary);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn item2_despawned_inspected_resident_is_cleared() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let sim = Simulation::new(false);
        let mut uiw = UiWorld::with_defaults();
        // A resident despawned between frames leaves a selection the world no
        // longer knows; the aura must clear it instead of unwrapping.
        let ghost = simulation::HumanID::from(slotmapd::KeyData::from_ffi(1 << 20));
        assert!(sim.get(ghost).is_none());
        *uiw.write::<crate::gui::InspectedEntity>() = crate::gui::InspectedEntity {
            e: Some(AnyEntity::HumanID(ghost)),
            ..Default::default()
        };
        inspected_aura(&sim, &uiw);
        assert!(uiw.read::<crate::gui::InspectedEntity>().e.is_none());
    }
}
