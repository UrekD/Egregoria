//! Infill policy, paint mask and void-cause text (INFILL I3, plan B.4). Types only: nothing here is
//! registered as a resource, command or save entry.
use crate::map::GrowableLotError;
use geom::Vec2;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Placeholder for the P10 district id. P10 (districts) is not merged on this branch, so the type
/// is defined here minimally. When P10 lands this is replaced by `map::DistrictID` and the
/// `InfillPolicies.districts` key follows. Ids are never reused (P10 `next_id` is monotonic).
#[derive(
    Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
pub struct DistrictID(pub u32);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum InfillStyle {
    Off,
    Green,
    Urban,
    #[default]
    Balanced,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum InfillDensity {
    Low,
    #[default]
    Normal,
    High,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct InfillPolicy {
    pub style: InfillStyle,
    pub density: InfillDensity,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct InfillPolicies {
    pub global: InfillPolicy,
    pub districts: BTreeMap<DistrictID, InfillPolicy>,
}

impl InfillPolicies {
    /// District entry if there is one, else the global policy.
    pub fn resolve(&self, district: Option<DistrictID>) -> InfillPolicy {
        district
            .and_then(|d| self.districts.get(&d).copied())
            .unwrap_or(self.global)
    }
}

/// Painted fill mode. No mask entry means Auto.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum InfillMode {
    Off,
    Park,
    Plaza,
    Garden,
}

/// Mask cells are 2 m world cells.
pub const MASK_CELL_M: f32 = 2.0;

/// The 2 m mask cell containing a world point.
pub fn mask_cell(p: Vec2) -> (i32, i32) {
    (
        (p.x / MASK_CELL_M).floor() as i32,
        (p.y / MASK_CELL_M).floor() as i32,
    )
}

/// Sparse paint mask on 2 m world cells. Never blocks growth or lots.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct InfillMask {
    pub cells: BTreeMap<(i32, i32), InfillMode>,
}

impl InfillMask {
    pub fn get(&self, cell: (i32, i32)) -> Option<InfillMode> {
        self.cells.get(&cell).copied()
    }

    /// `None` clears the cell back to Auto.
    pub fn set(&mut self, cell: (i32, i32), mode: Option<InfillMode>) {
        match mode {
            Some(m) => {
                self.cells.insert(cell, m);
            }
            None => {
                self.cells.remove(&cell);
            }
        }
    }
}

/// Which painted modes a vote honours. Yards and verges honour only `Off`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Honour {
    All,
    OffOnly,
}

/// Mode of a void: majority vote of the mask over the void's 1 m cell centres. `None` is Auto.
/// Auto wins ties, then Off; a tie among Park/Plaza/Garden alone is Auto.
pub fn vote_mode(
    mask: &InfillMask,
    cell_centers: impl IntoIterator<Item = Vec2>,
    honour: Honour,
) -> Option<InfillMode> {
    // Tally: Auto, Off, Park, Plaza, Garden.
    let mut counts = [0u32; 5];
    for p in cell_centers {
        let slot = match (mask.get(mask_cell(p)), honour) {
            (Some(InfillMode::Off), _) => 1,
            (Some(InfillMode::Park), Honour::All) => 2,
            (Some(InfillMode::Plaza), Honour::All) => 3,
            (Some(InfillMode::Garden), Honour::All) => 4,
            _ => 0,
        };
        counts[slot] += 1;
    }
    let max = counts.iter().copied().max().unwrap_or(0);
    let tied: Vec<usize> = (0..5).filter(|&i| counts[i] == max).collect();
    if max == 0 || tied.contains(&0) {
        None
    } else if tied.contains(&1) {
        Some(InfillMode::Off)
    } else if let [one] = tied[..] {
        Some(
            [
                InfillMode::Off,
                InfillMode::Off,
                InfillMode::Park,
                InfillMode::Plaza,
                InfillMode::Garden,
            ][one],
        )
    } else {
        None
    }
}

/// Why a stretch of ground is empty.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum VoidCause {
    /// Block centre beyond the lot depth.
    Core,
    /// Too narrow for a lot.
    Sliver,
    MissingFrontage,
    UnsupportedDensity,
    MissingPrototype,
    TooSmall,
    Wet,
    Obstructed,
    InfeasibleGrade,
    MixedUseDisabled,
    LandDenied,
}

impl VoidCause {
    pub const ALL: [VoidCause; 11] = [
        VoidCause::Core,
        VoidCause::Sliver,
        VoidCause::MissingFrontage,
        VoidCause::UnsupportedDensity,
        VoidCause::MissingPrototype,
        VoidCause::TooSmall,
        VoidCause::Wet,
        VoidCause::Obstructed,
        VoidCause::InfeasibleGrade,
        VoidCause::MixedUseDisabled,
        VoidCause::LandDenied,
    ];

    /// Localisation key. No ids ever appear in player text.
    pub fn text_key(self) -> &'static str {
        match self {
            VoidCause::Core => "infill.cause.core",
            VoidCause::Sliver => "infill.cause.sliver",
            VoidCause::MissingFrontage => "infill.cause.missing_frontage",
            VoidCause::UnsupportedDensity => "infill.cause.unsupported_density",
            VoidCause::MissingPrototype => "infill.cause.missing_prototype",
            VoidCause::TooSmall => "infill.cause.too_small",
            VoidCause::Wet => "infill.cause.wet",
            VoidCause::Obstructed => "infill.cause.obstructed",
            VoidCause::InfeasibleGrade => "infill.cause.infeasible_grade",
            VoidCause::MixedUseDisabled => "infill.cause.mixed_use_disabled",
            VoidCause::LandDenied => "infill.cause.land_denied",
        }
    }

    /// Default English text of the key.
    pub fn player_text(self) -> &'static str {
        match self {
            VoidCause::Core => "Block centre beyond lot depth",
            VoidCause::Sliver => "Too narrow for a lot",
            VoidCause::MissingFrontage => "No street access",
            VoidCause::UnsupportedDensity => "This density is not available here",
            VoidCause::MissingPrototype => "Nothing can be built here",
            VoidCause::TooSmall => "Too small to build",
            VoidCause::Wet => "Too wet to build",
            VoidCause::Obstructed => "Something is in the way",
            VoidCause::InfeasibleGrade => "Too steep",
            VoidCause::MixedUseDisabled => "Mixed use is not available here",
            VoidCause::LandDenied => "Land not available",
        }
    }
}

/// Maps a failed growable placement to the cause shown for the void it left. The `match` is
/// exhaustive on purpose: a new `GrowableLotError` variant must get player text to compile.
pub fn cause_of(err: &GrowableLotError) -> VoidCause {
    match err {
        GrowableLotError::MissingLot | GrowableLotError::MissingRoad => VoidCause::MissingFrontage,
        GrowableLotError::UnsupportedDensity => VoidCause::UnsupportedDensity,
        GrowableLotError::MissingPrototype => VoidCause::MissingPrototype,
        GrowableLotError::TooSmall => VoidCause::TooSmall,
        GrowableLotError::Obstructed => VoidCause::Obstructed,
        GrowableLotError::Wet => VoidCause::Wet,
        GrowableLotError::InfeasibleGrade => VoidCause::InfeasibleGrade,
        GrowableLotError::MixedUseDisabled => VoidCause::MixedUseDisabled,
        GrowableLotError::LandDenied(_) => VoidCause::LandDenied,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::LandDenial;
    use geom::vec2;

    /// Every variant of `GrowableLotError`. The `match` below has no wildcard: adding a variant
    /// stops this test (and `cause_of`) compiling until the new variant is handled here.
    fn all_errors() -> Vec<GrowableLotError> {
        let list = vec![
            GrowableLotError::MissingLot,
            GrowableLotError::MissingRoad,
            GrowableLotError::UnsupportedDensity,
            GrowableLotError::MissingPrototype,
            GrowableLotError::TooSmall,
            GrowableLotError::Obstructed,
            GrowableLotError::Wet,
            GrowableLotError::InfeasibleGrade,
            GrowableLotError::MixedUseDisabled,
            GrowableLotError::LandDenied(LandDenial::OutsideMap),
        ];
        for e in &list {
            match e {
                GrowableLotError::MissingLot
                | GrowableLotError::MissingRoad
                | GrowableLotError::UnsupportedDensity
                | GrowableLotError::MissingPrototype
                | GrowableLotError::TooSmall
                | GrowableLotError::Obstructed
                | GrowableLotError::Wet
                | GrowableLotError::InfeasibleGrade
                | GrowableLotError::MixedUseDisabled
                | GrowableLotError::LandDenied(_) => {}
            }
        }
        list
    }

    #[test]
    fn every_growable_lot_error_has_player_text() {
        for e in all_errors() {
            let c = cause_of(&e);
            assert!(c.text_key().starts_with("infill.cause."), "{e:?}");
            assert!(!c.player_text().is_empty(), "{e:?}");
        }
        // The plan's table.
        assert_eq!(
            cause_of(&GrowableLotError::Wet).player_text(),
            "Too wet to build"
        );
        assert_eq!(
            cause_of(&GrowableLotError::Obstructed).player_text(),
            "Something is in the way"
        );
        assert_eq!(
            cause_of(&GrowableLotError::InfeasibleGrade).player_text(),
            "Too steep"
        );
        assert_eq!(
            cause_of(&GrowableLotError::LandDenied(LandDenial::WorkLimit)).player_text(),
            "Land not available"
        );
        assert_eq!(
            VoidCause::Core.player_text(),
            "Block centre beyond lot depth"
        );
        assert_eq!(VoidCause::Sliver.player_text(), "Too narrow for a lot");
    }

    #[test]
    fn cause_keys_and_texts_are_unique_and_cover_all() {
        let mut keys: Vec<_> = VoidCause::ALL.iter().map(|c| c.text_key()).collect();
        let mut texts: Vec<_> = VoidCause::ALL.iter().map(|c| c.player_text()).collect();
        keys.sort_unstable();
        keys.dedup();
        texts.sort_unstable();
        texts.dedup();
        assert_eq!(keys.len(), VoidCause::ALL.len());
        assert_eq!(texts.len(), VoidCause::ALL.len());
        // `ALL` really holds every variant: a wildcard-free match proves the count.
        for c in VoidCause::ALL {
            match c {
                VoidCause::Core
                | VoidCause::Sliver
                | VoidCause::MissingFrontage
                | VoidCause::UnsupportedDensity
                | VoidCause::MissingPrototype
                | VoidCause::TooSmall
                | VoidCause::Wet
                | VoidCause::Obstructed
                | VoidCause::InfeasibleGrade
                | VoidCause::MixedUseDisabled
                | VoidCause::LandDenied => {}
            }
        }
        // And every non-lot cause is reachable from a lot error.
        let reached: std::collections::BTreeSet<_> = all_errors().iter().map(cause_of).collect();
        assert_eq!(reached.len(), VoidCause::ALL.len() - 2);
    }

    fn cells(n: usize) -> Vec<Vec2> {
        // n unit cells inside mask cell (0,0) ... spread over x in [0, 2n).
        (0..n).map(|i| vec2(i as f32 + 0.5, 0.5)).collect()
    }

    #[test]
    fn mask_cells_are_two_metres() {
        assert_eq!(mask_cell(vec2(0.0, 0.0)), (0, 0));
        assert_eq!(mask_cell(vec2(1.99, 3.99)), (0, 1));
        assert_eq!(mask_cell(vec2(-0.01, -2.01)), (-1, -2));
    }

    #[test]
    fn empty_mask_votes_auto() {
        let m = InfillMask::default();
        assert_eq!(vote_mode(&m, cells(10), Honour::All), None);
        assert_eq!(vote_mode(&m, Vec::new(), Honour::All), None);
    }

    #[test]
    fn mode_vote_is_a_majority_of_cells() {
        let mut m = InfillMask::default();
        // Cells x in [0,8) -> mask cells 0..4. Paint mask cells 0,1,2 (6 of 8 unit cells) Park.
        for c in 0..3 {
            m.set((c, 0), Some(InfillMode::Park));
        }
        assert_eq!(vote_mode(&m, cells(8), Honour::All), Some(InfillMode::Park));
        // 2 of 8 painted: Auto stays the majority.
        let mut m = InfillMask::default();
        m.set((0, 0), Some(InfillMode::Plaza));
        assert_eq!(vote_mode(&m, cells(8), Honour::All), None);
    }

    #[test]
    fn ties_go_to_auto_then_off() {
        // 4 painted, 4 auto -> Auto wins the tie.
        let mut m = InfillMask::default();
        m.set((0, 0), Some(InfillMode::Garden));
        m.set((1, 0), Some(InfillMode::Garden));
        assert_eq!(vote_mode(&m, cells(8), Honour::All), None);
        // 4 Off vs 4 Park, nothing auto -> Off wins.
        let mut m = InfillMask::default();
        for c in 0..2 {
            m.set((c, 0), Some(InfillMode::Off));
        }
        for c in 2..4 {
            m.set((c, 0), Some(InfillMode::Park));
        }
        assert_eq!(vote_mode(&m, cells(8), Honour::All), Some(InfillMode::Off));
        // Park vs Plaza tied, no Auto and no Off -> Auto.
        let mut m = InfillMask::default();
        for c in 0..2 {
            m.set((c, 0), Some(InfillMode::Park));
        }
        for c in 2..4 {
            m.set((c, 0), Some(InfillMode::Plaza));
        }
        assert_eq!(vote_mode(&m, cells(8), Honour::All), None);
    }

    #[test]
    fn yards_and_verges_honour_only_off() {
        let mut m = InfillMask::default();
        for c in 0..4 {
            m.set((c, 0), Some(InfillMode::Plaza));
        }
        assert_eq!(
            vote_mode(&m, cells(8), Honour::All),
            Some(InfillMode::Plaza)
        );
        assert_eq!(vote_mode(&m, cells(8), Honour::OffOnly), None);
        let mut m = InfillMask::default();
        for c in 0..4 {
            m.set((c, 0), Some(InfillMode::Off));
        }
        assert_eq!(
            vote_mode(&m, cells(8), Honour::OffOnly),
            Some(InfillMode::Off)
        );
    }

    #[test]
    fn mask_set_none_clears_back_to_auto() {
        let mut m = InfillMask::default();
        m.set((1, 2), Some(InfillMode::Off));
        assert_eq!(m.get((1, 2)), Some(InfillMode::Off));
        m.set((1, 2), None);
        assert!(m.cells.is_empty());
    }

    #[test]
    fn policies_resolve_district_then_global() {
        let mut p = InfillPolicies::default();
        assert_eq!(p.global.style, InfillStyle::Balanced);
        let green = InfillPolicy {
            style: InfillStyle::Green,
            density: InfillDensity::High,
        };
        p.districts.insert(DistrictID(7), green);
        assert_eq!(p.resolve(Some(DistrictID(7))), green);
        assert_eq!(p.resolve(Some(DistrictID(8))), p.global);
        assert_eq!(p.resolve(None), p.global);
    }
}
