//! The props kit: prop kinds with their manifest size and facing (INFILL I3, plan B.2).
//!
//! The table is baked from the asset manifest (`size_m`, `front`). A test compares it against the
//! manifest named by `EGR_ASSET_MANIFEST` and prints a note when the variable is not set.
use serde::{Deserialize, Serialize};

/// The discriminants are explicit and never reused: they feed placement seeds (`thin_rank`) and
/// index `KIT`. Add new kinds at the end.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum PropKind {
    AcUnit = 0,
    Bench = 1,
    BikeRack = 2,
    Bollard = 3,
    Dumpster = 4,
    FenceSegment = 5,
    HedgeSegment = 6,
    LitterBin = 7,
    Planter = 8,
    SignPost = 9,
    SmallTree = 10,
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

    /// Manifests larger than this are not read (the real one is a few tens of KiB).
    const MAX_MANIFEST_BYTES: u64 = 4 << 20;

    /// The text of the manifest object of asset `name`: from its `{` to the matching `}`, so a
    /// lookup can never read a key that belongs to the next asset. Any whitespace is tolerated
    /// around the `:`, so a minified or re-indented manifest parses the same as a pretty one.
    fn asset<'a>(text: &'a str, name: &str) -> Option<&'a str> {
        let key = format!("\"{name}\"");
        let mut from = 0usize;
        while let Some(rel) = text[from..].find(&key) {
            let after_key = from + rel + key.len();
            if let Some(rest) = text[after_key..].trim_start().strip_prefix(':') {
                if let Some(open_rest) = rest.trim_start().strip_prefix('{') {
                    let open = text.len() - open_rest.len() - 1;
                    let mut depth = 0usize;
                    let mut in_string = false;
                    let mut escaped = false;
                    for (i, ch) in text[open..].char_indices() {
                        if in_string {
                            match (escaped, ch) {
                                (true, _) => escaped = false,
                                (false, '\\') => escaped = true,
                                (false, '"') => in_string = false,
                                _ => {}
                            }
                            continue;
                        }
                        match ch {
                            '"' => in_string = true,
                            '{' => depth += 1,
                            '}' => {
                                depth -= 1;
                                if depth == 0 {
                                    return Some(&text[open..open + i + 1]);
                                }
                            }
                            _ => {}
                        }
                    }
                    return None;
                }
            }
            from = after_key;
        }
        None
    }

    /// The raw text after `"key":` inside one asset object.
    fn field<'a>(text: &'a str, name: &str, key: &str) -> Option<&'a str> {
        let obj = asset(text, name)?;
        let at = obj.find(&format!("\"{key}\""))?;
        let rest = &obj[at + key.len() + 2..];
        Some(&rest[rest.find(':')? + 1..])
    }

    #[test]
    fn manifest_lookup_stays_inside_one_asset() {
        let text = r#"{"assets": {
            "a": {"category": "props", "front": "-y"},
            "b": {"category": "props", "size_m": [1.0, 2.0, 3.0], "front": "+x", "note": "}"}
        }}"#;
        assert!(
            field(text, "a", "size_m").is_none(),
            "must not read b's size_m"
        );
        assert!(field(text, "b", "size_m")
            .unwrap()
            .trim_start()
            .starts_with('['));
        assert!(field(text, "b", "front")
            .unwrap()
            .trim_start()
            .starts_with("\"+x\""));
        assert!(field(text, "c", "front").is_none());
        assert!(field(text, "a", "front")
            .unwrap()
            .trim_start()
            .starts_with("\"-y\""));
        // Arbitrary whitespace around the colon and brace is tolerated: a minified manifest and a
        // re-indented one give the same fields as the pretty one above.
        let minified = r#"{"assets": {"a": {"category": "props", "front": "-y"}, "b": {"size_m": [1.0, 2.0, 3.0]}}}"#;
        assert!(field(minified, "a", "front")
            .unwrap()
            .trim_start()
            .starts_with("\"-y\""));
        assert!(field(minified, "b", "size_m")
            .unwrap()
            .trim_start()
            .starts_with('['));
        let reindented = "{\n  \"assets\"\n    : {\n    \"a\"\n      :\n      {\n      \"front\"\n        :\n        \"-y\"\n      }\n    }\n}";
        assert!(field(reindented, "a", "front")
            .unwrap()
            .trim_start()
            .starts_with("\"-y\""));
        assert!(field(reindented, "b", "front").is_none());
    }

    #[test]
    fn table_matches_the_manifest_when_given() {
        let Some(path) = std::env::var_os("EGR_ASSET_MANIFEST") else {
            eprintln!("EGR_ASSET_MANIFEST is not set: skipping the kit manifest check");
            return;
        };
        let len = std::fs::metadata(&path)
            .map(|m| m.len())
            .unwrap_or(u64::MAX);
        assert!(len <= MAX_MANIFEST_BYTES, "manifest is {len} bytes");
        let text = std::fs::read_to_string(&path).expect("EGR_ASSET_MANIFEST is readable");
        for e in KIT {
            let front = field(&text, e.name, "front").expect("front in asset");
            assert!(
                front.trim_start().starts_with("\"-y\""),
                "{}: {front:.20}",
                e.name
            );
            let size = field(&text, e.name, "size_m").expect("size_m in asset");
            let open = size.find('[').unwrap();
            let close = size.find(']').unwrap();
            let v: Vec<f32> = size[open + 1..close]
                .split(',')
                .map(|s| s.trim().parse().unwrap())
                .collect();
            assert_eq!(v, e.size_m.to_vec(), "{}", e.name);
            let cat = field(&text, e.name, "category").expect("category in asset");
            assert!(cat.trim_start().starts_with("\"props\""), "{}", e.name);
        }
    }
}
