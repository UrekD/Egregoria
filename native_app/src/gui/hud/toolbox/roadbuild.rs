use yakui::widgets::List;
use yakui::{
    image, reflow, Alignment, Color, CrossAxisAlignment, Dim2, MainAxisAlignment, MainAxisSize,
    Pivot, Vec2,
};

use goryak::{image_button, mincolumn, minrow, on_secondary_container, padxy, primary, textc};
use simulation::map::{LanePatternBuilder, RoadSides};

use crate::gui::hud::toolbox::updown_value;
use crate::gui::road_options::{sides_picker, street_tram_enabled, TramTrack};
use crate::gui::roadbuild::{HeightReference, RoadBuildResource, Snapping};
use crate::gui::textures::UiTextures;
use crate::uiworld::UiWorld;

pub fn roadbuild_properties(uiw: &UiWorld) {
    let mut state = uiw.write::<RoadBuildResource>();

    padxy(0.0, 10.0, || {
        let mut l = List::row();
        l.main_axis_alignment = MainAxisAlignment::Center;
        l.cross_axis_alignment = CrossAxisAlignment::Center;
        l.item_spacing = 10.0;
        l.show(|| {
            let c = primary().lerp(&Color::WHITE, 0.3);
            let active = (c, c.with_alpha(0.7));
            let default = (Color::WHITE.with_alpha(0.3), Color::WHITE.with_alpha(0.5));

            mincolumn(4.0, || {
                minrow(2.0, || {
                    let (snapping_none, snapping_grid, snapping_angel) = match state.snapping {
                        Snapping::None => (active, default, default),
                        Snapping::SnapToGrid => (default, active, default),
                        Snapping::SnapToAngle => (default, default, active),
                    };
                    if image_button(
                        uiw.read::<UiTextures>().get("snap_notting"),
                        Vec2::new(30.0, 30.0),
                        snapping_none.0,
                        snapping_none.1,
                        primary(),
                        "no snapping",
                    )
                    .clicked
                    {
                        state.snapping = Snapping::None;
                    }
                    if image_button(
                        uiw.read::<UiTextures>().get("snap_grid"),
                        Vec2::new(30.0, 30.0),
                        snapping_grid.0,
                        snapping_grid.1,
                        primary(),
                        "snap to grid",
                    )
                    .clicked
                    {
                        state.snapping = Snapping::SnapToGrid;
                    }
                    if image_button(
                        uiw.read::<UiTextures>().get("snap_angle"),
                        Vec2::new(30.0, 30.0),
                        snapping_angel.0,
                        snapping_angel.1,
                        primary(),
                        "snap to angle",
                    )
                    .clicked
                    {
                        state.snapping = Snapping::SnapToAngle;
                    }
                });

                minrow(2.0, || {
                    let (hos_ground, hos_start, hos_incline, hos_decline) =
                        match state.height_reference {
                            HeightReference::Ground => (active, default, default, default),
                            HeightReference::Start => (default, active, default, default),
                            HeightReference::MaxIncline => (default, default, active, default),
                            HeightReference::MaxDecline => (default, default, default, active),
                        };
                    if image_button(
                        uiw.read::<UiTextures>().get("height_reference_ground"),
                        Vec2::new(30.0, 30.0),
                        hos_ground.0,
                        hos_ground.1,
                        primary(),
                        "Relative to ground",
                    )
                    .clicked
                    {
                        state.height_reference = HeightReference::Ground;
                    }
                    if image_button(
                        uiw.read::<UiTextures>().get("height_reference_start"),
                        Vec2::new(30.0, 30.0),
                        hos_start.0,
                        hos_start.1,
                        primary(),
                        "Relative to start",
                    )
                    .clicked
                    {
                        state.height_reference = HeightReference::Start;
                    }
                    if image_button(
                        uiw.read::<UiTextures>().get("height_reference_incline"),
                        Vec2::new(30.0, 30.0),
                        hos_incline.0,
                        hos_incline.1,
                        primary(),
                        "Maximum incline",
                    )
                    .clicked
                    {
                        state.height_reference = HeightReference::MaxIncline;
                    }
                    if image_button(
                        uiw.read::<UiTextures>().get("height_reference_decline"),
                        Vec2::new(30.0, 30.0),
                        hos_decline.0,
                        hos_decline.1,
                        primary(),
                        "Maximum decline",
                    )
                    .clicked
                    {
                        state.height_reference = HeightReference::MaxDecline;
                    }
                });
            });
            // Road elevation
            updown_value(&mut state.height_offset, 2.0, "m");

            // image name, label, builder
            let builders: &[(&str, &str, LanePatternBuilder)] = &[
                ("roadtypes_street", "Street", LanePatternBuilder::new()),
                (
                    "roadtypes_street_1way",
                    "Street one-way",
                    LanePatternBuilder::new().one_way(true),
                ),
                (
                    "roadtypes_avenue",
                    "Avenue",
                    LanePatternBuilder::new().n_lanes(2).speed_limit(13.0),
                ),
                (
                    "roadtypes_avenue_1way",
                    "Avenue one-way",
                    LanePatternBuilder::new()
                        .n_lanes(2)
                        .one_way(true)
                        .speed_limit(13.0),
                ),
                (
                    "roadtypes_drive",
                    "Drive",
                    LanePatternBuilder::new()
                        .parking(false)
                        .sidewalks(false)
                        .speed_limit(13.0),
                ),
                (
                    "roadtypes_drive_1way",
                    "Drive one-way",
                    LanePatternBuilder::new()
                        .parking(false)
                        .sidewalks(false)
                        .one_way(true)
                        .speed_limit(13.0),
                ),
                (
                    "roadtypes_highway",
                    "Highway",
                    LanePatternBuilder::new()
                        .n_lanes(3)
                        .speed_limit(25.0)
                        .parking(false)
                        .sidewalks(false),
                ),
                (
                    "roadtypes_highway_1way",
                    "Highway one-way",
                    LanePatternBuilder::new()
                        .n_lanes(3)
                        .speed_limit(25.0)
                        .parking(false)
                        .sidewalks(false)
                        .one_way(true),
                ),
                (
                    "roadedit_crosswalk",
                    "Pedestrian street",
                    LanePatternBuilder::new().n_lanes(0).speed_limit(4.0),
                ),
                (
                    "roadtypes_rail",
                    "Rail",
                    LanePatternBuilder::new().rail(true),
                ),
                (
                    "roadtypes_rail_1way",
                    "Rail one-way",
                    LanePatternBuilder::new().rail(true).one_way(true),
                ),
            ];

            for (icon, label, builder) in builders {
                let mut l = List::column();
                l.main_axis_size = MainAxisSize::Min;
                l.show(|| {
                    let is_active = state.tram_track.is_none()
                        && same_road_type(&state.pattern_builder, builder);
                    let (default_col, hover_col) = if is_active {
                        let c = Color::WHITE.adjust(0.5);
                        (c, c)
                    } else {
                        (Color::WHITE, Color::WHITE.with_alpha(0.7))
                    };
                    if image_button(
                        uiw.read::<UiTextures>().get(icon),
                        Vec2::new(64.0, 64.0),
                        default_col,
                        hover_col,
                        primary(),
                        *label,
                    )
                    .clicked
                    {
                        state.pattern_builder = *builder;
                        state.set_tram_track(None);
                    }

                    if is_active {
                        reflow(
                            Alignment::CENTER_LEFT,
                            Pivot::TOP_LEFT,
                            Dim2::pixels(0.0, 32.0),
                            || {
                                image(
                                    uiw.read::<UiTextures>().get("select_triangle_under"),
                                    Vec2::new(64.0, 10.0),
                                );
                            },
                        );
                    }
                });
            }
        });
    });
    if simulation::map_dynamic::transit::tram_enabled() {
        padxy(12.0, 4.0, || {
            mincolumn(4.0, || {
                minrow(8.0, || {
                    for track in [TramTrack::Dedicated, TramTrack::Street, TramTrack::Retrofit] {
                        if track != TramTrack::Dedicated && !street_tram_enabled() {
                            continue;
                        }
                        if goryak::selectable_label_primary(
                            state.tram_track == Some(track),
                            track.label(),
                        )
                        .clicked
                        {
                            state.set_tram_track(Some(track));
                        }
                    }
                });
                if let Some((refused, message)) = &state.tram_readout {
                    let color = if *refused {
                        goryak::error()
                    } else {
                        on_secondary_container()
                    };
                    textc(color, message.clone());
                } else if state.tram_track == Some(TramTrack::Retrofit) {
                    textc(
                        on_secondary_container(),
                        "Choose a two-way street with sidewalks.",
                    );
                } else if state.tram_track.is_some() {
                    textc(
                        on_secondary_container(),
                        "Choose two endpoints to lay tracks.",
                    );
                }
            });
        });
    }
    if state.tram_track.is_none() {
        curb_options(&mut state.pattern_builder);
    }
}

/// Whether two builders are the same kind of road, whatever their parking and sidewalks.
fn same_road_type(a: &LanePatternBuilder, b: &LanePatternBuilder) -> bool {
    a.n_lanes == b.n_lanes
        && a.one_way == b.one_way
        && a.rail == b.rail
        && a.speed_limit == b.speed_limit
}

/// Parking and sidewalk sides of the road about to be drawn.
fn curb_options(builder: &mut LanePatternBuilder) {
    // Rail has no curb and a pedestrian street is all sidewalk.
    if builder.rail || builder.n_lanes == 0 {
        return;
    }
    padxy(12.0, 4.0, || {
        minrow(24.0, || {
            let one_way = builder.one_way;
            // A one-way road parks along the side its traffic drives on.
            if let Some(sides) = sides_picker("Parking", builder.parking, |sides| {
                !one_way || matches!(sides, RoadSides::None | RoadSides::Right)
            }) {
                builder.parking = sides;
            }
            if let Some(sides) = sides_picker("Sidewalks", builder.sidewalks, |_| true) {
                builder.sidewalks = sides;
            }
            textc(
                on_secondary_container(),
                "Left and right face the way you draw",
            );
        });
    });
}

pub fn local_properties(uiw: &UiWorld) {
    let mut state = uiw.write::<RoadBuildResource>();
    padxy(12.0, 8.0, || {
        minrow(10.0, || {
            goryak::checkbox_value(
                &mut state.local_curb_parking,
                goryak::on_secondary_container(),
                "Curb parking",
            );
            goryak::textc(
                goryak::on_secondary_container(),
                "1 driving lane · 25 km/h · sidewalks on both sides",
            );
        });
    });
}
