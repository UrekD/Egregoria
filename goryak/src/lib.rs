mod blur_bg;
mod combo_box;
mod constrained_viewport;
mod dragvalue;
mod hovered;
mod icon;
mod imagebutton;
mod interact_box;
mod layout;
mod link;
mod progress_bar;
mod roundrect;
mod scroll;
mod selectable_label;
mod sized_canvas;
mod text;
mod theme;
mod tooltip;
mod util;
mod window;

pub use blur_bg::*;
pub use combo_box::*;
pub use constrained_viewport::*;
pub use dragvalue::*;
pub use hovered::*;
pub use icon::*;
pub use imagebutton::*;
pub use interact_box::*;
pub use layout::*;
pub use link::*;
pub use progress_bar::*;
pub use roundrect::*;
pub use scroll::*;
pub use selectable_label::*;
pub use sized_canvas::*;
pub use text::*;
pub use theme::*;
pub use tooltip::*;
pub use util::*;
pub use window::*;

pub const DEFAULT_FONT_SIZE: f32 = 14.0;

/// Typography scale of the UI refresh (design draft §2). Body stays at
/// `DEFAULT_FONT_SIZE`; captions are smaller, headings larger.
pub const FONT_SIZE_CAPTION: f32 = 11.0;
pub const FONT_SIZE_BODY: f32 = DEFAULT_FONT_SIZE;
pub const FONT_SIZE_SECTION: f32 = 16.0;
pub const FONT_SIZE_TITLE: f32 = 20.0;
pub const FONT_SIZE_DISPLAY: f32 = 24.0;

/// Spacing scale of the UI refresh (design draft §2): 2/4/6/8/10/12/16 px.
pub struct Spacing;

impl Spacing {
    pub const XS: f32 = 2.0;
    pub const S: f32 = 4.0;
    pub const M: f32 = 6.0;
    pub const L: f32 = 8.0;
    pub const XL: f32 = 10.0;
    pub const XXL: f32 = 12.0;
    pub const XXXL: f32 = 16.0;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ui_refresh_type_scale_is_ordered_around_the_body_size() {
        assert_eq!(FONT_SIZE_BODY, DEFAULT_FONT_SIZE);
        assert!(FONT_SIZE_CAPTION < FONT_SIZE_BODY);
        assert!(FONT_SIZE_BODY < FONT_SIZE_SECTION);
        assert!(FONT_SIZE_SECTION < FONT_SIZE_TITLE);
        assert!(FONT_SIZE_TITLE < FONT_SIZE_DISPLAY);
    }

    #[test]
    fn ui_refresh_spacing_scale_matches_the_draft() {
        assert_eq!(Spacing::XS, 2.0);
        assert_eq!(Spacing::S, 4.0);
        assert_eq!(Spacing::M, 6.0);
        assert_eq!(Spacing::L, 8.0);
        assert_eq!(Spacing::XL, 10.0);
        assert_eq!(Spacing::XXL, 12.0);
        assert_eq!(Spacing::XXXL, 16.0);
        let scale = [
            Spacing::XS,
            Spacing::S,
            Spacing::M,
            Spacing::L,
            Spacing::XL,
            Spacing::XXL,
            Spacing::XXXL,
        ];
        assert!(scale.windows(2).all(|pair| pair[0] < pair[1]));
    }
}
