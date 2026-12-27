use goryak::{
    blur_bg, button_primary, button_secondary, error, on_primary_container, on_secondary_container,
    outline, padxy, secondary_container, textc, tooltip, Window,
};
use simulation::Simulation;
use yakui::widgets::Pad;
use yakui::{reflow, Alignment, Dim2, Pivot};

use super::{self as session, SessionScreen, SessionState, SessionUi, WorldJobKind};
use crate::gui::windows::{load, settings};
use crate::uiworld::{SaveLoadState, UiWorld};

pub(crate) fn main_menu_buttons(uiw: &UiWorld, sim: Option<&Simulation>, settings_open: &mut bool) {
    if let Some(entry) = session::continue_entry(uiw) {
        let label = format!("Continue {}", session::display_name(&entry));
        if tooltip(label, || button_primary("Continue").show()).clicked {
            session::continue_city(uiw, sim, entry);
            return;
        }
    }
    if crate::network::is_singleplayer(uiw) {
        if button_primary("New Game").show().clicked {
            session::set_screen(uiw, SessionScreen::NewGame);
            return;
        }
        if button_primary("Load").show().clicked {
            session::set_screen(uiw, SessionScreen::LoadGame);
            return;
        }
    }
    if button_primary("Settings").show().clicked {
        *settings_open = true;
    }
    if button_secondary("Quit").show().clicked {
        session::finish_departure(uiw, session::Departure::Exit);
    }
}

pub(crate) fn render_session(uiw: &UiWorld, sim: Option<&Simulation>) {
    if render_loading(uiw) {
        return;
    }

    let screen = *uiw.read::<SessionScreen>();
    if uiw.read::<SessionState>().starting_up {
        Window {
            title: "".into(),
            pad: Pad::all(24.0),
            radius: 10.0,
            opened: &mut true,
            child_spacing: 0.0,
        }
        .show(|| {
            textc(on_secondary_container(), "Scanning…");
        });
        return;
    }
    if screen == SessionScreen::MainMenu && render_startup_message(uiw) {
        return;
    }
    let settings_open = uiw.read::<SessionUi>().settings_open;
    if settings_open {
        settings::settings(uiw, &mut uiw.write::<SessionUi>().settings_open);
        crate::gui::keybinds::keybind_modal(uiw);
        return;
    }
    if screen == SessionScreen::LoadGame && load::render_delete(uiw) {
        return;
    }

    let mut opened = true;
    let title = match screen {
        SessionScreen::MainMenu => "",
        SessionScreen::NewGame => "New Game",
        SessionScreen::LoadGame => "Load",
        SessionScreen::Playing => return,
    };

    Window {
        title: title.into(),
        pad: Pad::all(16.0),
        radius: 10.0,
        opened: &mut opened,
        child_spacing: 8.0,
    }
    .show(|| {
        match screen {
            SessionScreen::MainMenu => {
                textc(on_primary_container(), "Egregoria");
                textc(on_secondary_container(), version_text());
                yakui::divider(outline(), 6.0, 1.0);
                let mut settings_open = false;
                main_menu_buttons(uiw, sim, &mut settings_open);
                if settings_open {
                    uiw.write::<SessionUi>().settings_open = true;
                }
                if uiw.read::<SessionState>().scanning_slots() {
                    textc(on_secondary_container(), "Scanning…");
                }
            }
            SessionScreen::NewGame => super::new_game::render(uiw),
            SessionScreen::LoadGame => load::render_slots(uiw),
            SessionScreen::Playing => unreachable!(),
        }
        let io = uiw.read::<SaveLoadState>();
        if let Some(message) = &io.world_error {
            textc(error(), message.clone());
        }
    });

    if !opened && screen != SessionScreen::MainMenu {
        session::back(uiw);
    }
}

/// The version file ends in a line break, which would add an empty line to the menu.
fn version_text() -> String {
    format!("Version {}", crate::game_loop::VERSION.trim())
}

fn render_startup_message(uiw: &UiWorld) -> bool {
    let Some(message) = uiw.read::<SaveLoadState>().startup_message.clone() else {
        return false;
    };
    let mut opened = true;
    let mut dismissed = false;
    Window {
        title: "Save could not be loaded".into(),
        pad: Pad::all(16.0),
        radius: 10.0,
        opened: &mut opened,
        child_spacing: 8.0,
    }
    .show(|| {
        textc(error(), message);
        dismissed = button_primary("Dismiss").show().clicked;
    });
    if dismissed || !opened {
        uiw.write::<SaveLoadState>().startup_message = None;
    }
    true
}

pub(crate) fn render_loading(uiw: &UiWorld) -> bool {
    if !session::world_job_active(uiw) {
        return false;
    }
    let (label, cancellable) = {
        let mut io = uiw.write::<SaveLoadState>();
        let job = io.world_job.as_mut().unwrap();
        job.presented = true;
        (job.kind.label(), matches!(job.kind, WorldJobKind::NewGame))
    };
    let mut opened = true;
    let mut cancel = false;
    Window {
        title: "".into(),
        pad: Pad::all(24.0),
        radius: 10.0,
        opened: &mut opened,
        child_spacing: 8.0,
    }
    .show(|| {
        textc(on_secondary_container(), label);
        if cancellable {
            cancel = button_secondary("Cancel").show().clicked;
        }
    });
    if cancellable && (!opened || cancel) {
        session::cancel_generation(uiw);
    }
    true
}

pub(crate) fn render_status(uiw: &UiWorld) {
    let io = uiw.read::<SaveLoadState>();
    let message = if io.save_result.is_some() {
        Some("Saving…")
    } else {
        io.notice.as_ref().and_then(|(until, message)| {
            (*until > std::time::Instant::now()).then_some(message.as_str())
        })
    };
    if let Some(message) = message {
        let message = message.to_owned();
        reflow(
            Alignment::TOP_CENTER,
            Pivot::TOP_CENTER,
            Dim2::pixels(0.0, 55.0),
            || {
                blur_bg(secondary_container(), 8.0, || {
                    padxy(14.0, 8.0, || {
                        textc(on_secondary_container(), message);
                    });
                });
            },
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use yakui::widgets::{ButtonWidget, TextWidget};
    use yakui::{Rect, Vec2, WidgetId, Yakui};

    const VIEWPORT: Vec2 = Vec2::new(1280.0, 720.0);

    fn show(uiw: &UiWorld) -> Yakui {
        let mut ui = Yakui::new();
        ui.set_surface_size(VIEWPORT);
        ui.set_unscaled_viewport(Rect::from_pos_size(Vec2::ZERO, VIEWPORT));
        ui.start();
        render_session(uiw, None);
        ui.finish();
        ui
    }

    /// Every widget of one type below `root`.
    fn widgets<T: yakui::widget::Widget>(ui: &Yakui, root: WidgetId) -> Vec<WidgetId> {
        let (mut found, mut open) = (Vec::new(), vec![root]);
        while let Some(id) = open.pop() {
            let node = ui.dom().get(id).unwrap();
            if node.widget.downcast_ref::<T>().is_some() {
                found.push(id);
            }
            open.extend(node.children.iter().copied());
        }
        found
    }

    #[test]
    fn polish17_main_menu_shows_the_version() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let uiw = UiWorld::with_defaults();
        *uiw.write::<SessionScreen>() = SessionScreen::MainMenu;
        uiw.write::<SessionState>().starting_up = false;
        let ui = show(&uiw);
        // The closing quote rejects a trailing line break.
        let expected = format!("\"Version {}\"", common::saveload::GAME_VERSION.trim());
        let texts: Vec<_> = widgets::<TextWidget>(&ui, ui.dom().root())
            .into_iter()
            .map(|id| {
                format!(
                    "{:?}",
                    ui.dom()
                        .get(id)
                        .unwrap()
                        .widget
                        .downcast_ref::<TextWidget>()
                )
            })
            .collect();
        assert!(
            texts.iter().any(|text| text.contains(&expected)),
            "{expected}: {texts:?}"
        );
    }

    #[test]
    fn polish17_long_city_names_leave_room_for_the_scrollbar() {
        use common::saveload::{list_slots, Encoder, SlotMeta, JSON};
        use goryak::VertScrollWidget;

        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        let root =
            std::env::temp_dir().join(format!("polish17-slots-{:016x}", session::random_seed()));
        std::fs::create_dir(&root).unwrap();
        for i in 0..8 {
            std::fs::write(root.join(format!("city_{i}.zip")), b"stub").unwrap();
        }
        let mut entries = list_slots(&root).unwrap();
        std::fs::remove_dir_all(&root).unwrap();
        assert_eq!(entries.len(), 8);
        let mut meta: SlotMeta = JSON::decode(
            br#"{"display_name":"","game_tick":8,"population":0,"money_cents":20,"saved_at_unix":42}"#,
        )
        .unwrap();

        // The first name just makes its row the widest one, the second exceeds the window.
        for name in [
            "The Old City of Lower Saint Marys".to_owned(),
            "Long Town ".repeat(20),
        ] {
            meta.display_name = name;
            for compatibility in [
                session::SlotCompatibility::Compatible,
                session::SlotCompatibility::IncompatibleRegistry,
            ] {
                entries[0].meta = Some(meta.clone());
                let uiw = UiWorld::with_defaults();
                *uiw.write::<SessionScreen>() = SessionScreen::LoadGame;
                {
                    let mut state = uiw.write::<SessionState>();
                    state.starting_up = false;
                    state.refresh_slots = false;
                    state.slots = entries
                        .iter()
                        .map(|entry| (entry.clone(), session::SlotCompatibility::Compatible))
                        .collect();
                    state.slots[0].1 = compatibility;
                }
                let ui = show(&uiw);
                let rect = |id| ui.layout_dom().get(id).unwrap().rect;
                let [scroll] = widgets::<VertScrollWidget>(&ui, ui.dom().root())[..] else {
                    panic!("one slot list expected");
                };
                let list = rect(scroll);
                assert!(
                    list.max().x < VIEWPORT.x - 16.0,
                    "{list:?} leaves the window"
                );
                let buttons = widgets::<ButtonWidget>(&ui, scroll);
                assert!(buttons.len() >= 15, "{}", buttons.len());
                for button in buttons.into_iter().map(rect) {
                    // The scrollbar covers the last 10 px while hovered.
                    assert!(
                        button.max().x <= list.max().x - 12.0,
                        "{button:?} touches the scrollbar of {list:?}"
                    );
                }
            }
        }
    }
}
