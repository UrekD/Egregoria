//! The props kit: prop kinds with their manifest size and facing (INFILL I3, plan B.2).
//!
//! The table is baked from `/home/durek/blender/out/egregoria/manifest.json` (`size_m`, `front`).
//! A test compares it against the manifest whenever that file exists.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum PropKind {
    AcUnit,
    Bench,
    BikeRack,
    Bollard,
    Dumpster,
    FenceSegment,
    HedgeSegment,
    LitterBin,
    Planter,
    SignPost,
    SmallTree,
}

/// Which local axis of the model is its front. Every kit prop faces `-y`: a prop with direction
/// `dir` is yawed so that its `-y` axis points along `dir`. Segment props run along local `x`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Front {
    NegY,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KitEntry {
    pub kind: PropKind,
    /// Manifest asset name (`props/<name>/<name>.glb`).
    pub name: &'static str,
    /// Bounding size in metres: x, y, z.
    pub size_m: [f32; 3],
    pub front: Front,
}

const fn entry(kind: PropKind, name: &'static str, size_m: [f32; 3]) -> KitEntry {
    KitEntry {
        kind,
        name,
        size_m,
        front: Front::NegY,
    }
}

/// Indexed by `PropKind as usize`.
pub const KIT: [KitEntry; 11] = [
    entry(PropKind::AcUnit, "ac_unit", [1.2, 0.9, 0.75]),
    entry(PropKind::Bench, "bench", [1.8, 0.53, 0.925]),
    entry(PropKind::BikeRack, "bike_rack", [2.0, 0.6, 0.9]),
    entry(PropKind::Bollard, "bollard", [0.2, 0.2, 0.9]),
    entry(PropKind::Dumpster, "dumpster", [2.08, 1.242, 1.312]),
    entry(PropKind::FenceSegment, "fence_segment", [2.08, 0.08, 1.2]),
    entry(PropKind::HedgeSegment, "hedge_segment", [2.0, 0.7, 0.9]),
    entry(PropKind::LitterBin, "litter_bin", [0.62, 0.62, 0.95]),
    entry(PropKind::Planter, "planter", [1.2, 1.2, 1.06]),
    entry(PropKind::SignPost, "sign_post", [0.7, 0.1, 2.4]),
    entry(PropKind::SmallTree, "small_tree", [2.7, 2.6, 4.8]),
];

impl PropKind {
    pub const ALL: [PropKind; 11] = [
        PropKind::AcUnit,
        PropKind::Bench,
        PropKind::BikeRack,
        PropKind::Bollard,
        PropKind::Dumpster,
        PropKind::FenceSegment,
        PropKind::HedgeSegment,
        PropKind::LitterBin,
        PropKind::Planter,
        PropKind::SignPost,
        PropKind::SmallTree,
    ];

    #[inline]
    pub fn entry(self) -> &'static KitEntry {
        &KIT[self as usize]
    }

    pub fn name(self) -> &'static str {
        self.entry().name
    }

    /// Clearance disc radius: `max(size.x, size.y) / 2`.
    #[inline]
    pub fn clearance_radius(self) -> f32 {
        let [x, y, _] = self.entry().size_m;
        x.max(y) * 0.5
    }

    /// Fence and hedge pieces are laid end to end along a line.
    pub fn is_segment(self) -> bool {
        matches!(self, PropKind::FenceSegment | PropKind::HedgeSegment)
    }

    /// Furniture dropped last by budget thinning.
    pub fn is_optional_furniture(self) -> bool {
        matches!(
            self,
            PropKind::LitterBin | PropKind::Planter | PropKind::BikeRack | PropKind::SignPost
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_indexed_by_kind() {
        for (i, k) in PropKind::ALL.iter().enumerate() {
            assert_eq!(*k as usize, i);
            assert_eq!(KIT[i].kind, *k);
            assert_eq!(k.entry().kind, *k);
        }
    }

    #[test]
    fn clearance_uses_the_larger_of_x_and_y() {
        assert_eq!(PropKind::Bench.clearance_radius(), 0.9);
        assert_eq!(PropKind::Bollard.clearance_radius(), 0.1);
        assert!((PropKind::SmallTree.clearance_radius() - 1.35).abs() < 1e-6);
        // z is never part of the clearance.
        assert_eq!(PropKind::SignPost.clearance_radius(), 0.35);
    }

    /// Text of the manifest object of `name`, up to the next `"category"` key after its `front`.
    fn field<'a>(text: &'a str, name: &str, key: &str) -> &'a str {
        let at = text
            .find(&format!("\"{name}\": {{"))
            .expect("asset in manifest");
        let rest = &text[at..];
        let k = rest.find(&format!("\"{key}\"")).expect("key in asset");
        let after = &rest[k + key.len() + 2..];
        &after[after.find(':').unwrap() + 1..]
    }

    #[test]
    fn table_matches_the_manifest_when_present() {
        let path = "/home/durek/blender/out/egregoria/manifest.json";
        let Ok(text) = std::fs::read_to_string(path) else {
            eprintln!("manifest not present, skipping");
            return;
        };
        for e in KIT {
            let front = field(&text, e.name, "front");
            assert!(
                front.trim_start().starts_with("\"-y\""),
                "{}: {front:.20}",
                e.name
            );
            let size = field(&text, e.name, "size_m");
            let open = size.find('[').unwrap();
            let close = size.find(']').unwrap();
            let v: Vec<f32> = size[open + 1..close]
                .split(',')
                .map(|s| s.trim().parse().unwrap())
                .collect();
            assert_eq!(v, e.size_m.to_vec(), "{}", e.name);
            let cat = field(&text, e.name, "category");
            assert!(cat.trim_start().starts_with("\"props\""), "{}", e.name);
        }
    }
}
