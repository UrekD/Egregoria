//! The generated building models (`assets/models/buildings`) that stand in for zoned lots.
//!
//! The choice is render-side only: the simulation keeps its lot, shell, door and grade, and a
//! model is drawn inside the footprint the simulation already reserved. The index is built once
//! from `manifest.tsv`, which lists each model's zone, density and footprint.
use crate::rendering::service_mesh::instance_dir;
use geom::{LinearColor, Vec2, Vec3, OBB};
use prototypes::{try_prototype, GrowableCompanyID, GrowableZoneKind};
use simulation::map::{Building, BuildingKind, Density, ZoneKind};
use slotmapd::Key;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;

const MANIFEST: &str = include_str!("../../../assets/models/buildings/manifest.tsv");

/// A model fits a footprint it matches to this much, in meters.
const FIT_EPSILON_M: f32 = 0.01;

/// How far a model may be shrunk to fit the ground the simulation graded for it. The shell is
/// inset from the lot by the terrain, so the largest models only fit by a few percent.
pub const PROFILED_MIN_SCALE: f32 = 0.85;

/// Walls are darkened like the shell's own when the site is abandoned.
const ABANDONED_TINT: f32 = 0.34;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BuildingModel {
    /// Under `assets/models`: the `.noprops.glb` when the model has one.
    pub file: String,
    /// Along the frontage, then away from the street, in meters.
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    /// The procedural style tag (`style` column: brick / industrial / modern / postwar /
    /// traditional), `None` for a hand-made model or a row without the column. The picker does
    /// not use it yet; the style-coherent block pick of MODELS-10b will.
    pub style: Option<String>,
    /// The `row` column: `mid` or `end` for the pieces of a row house, `None` otherwise.
    pub row: Option<String>,
    /// The `open_side` column (`-x` / `+x`) of a row end: which side has no neighbour.
    pub open_side: Option<String>,
    /// The `frontages` column: the street sides a corner model faces (`-y`, `+x`), empty for a
    /// model with one frontage.
    pub frontages: Vec<String>,
}

impl BuildingModel {
    /// The manifest name, which a re-sync keeps: `office_high` for
    /// `buildings/office_high.noprops.glb`.
    pub fn name(&self) -> &str {
        let file = self.file.strip_prefix("buildings/").unwrap_or(&self.file);
        file.strip_suffix(".noprops.glb")
            .or_else(|| file.strip_suffix(".glb"))
            .unwrap_or(file)
    }

    /// The file with the props baked in, which is `file` itself for a model without a
    /// `.noprops.glb`.
    pub fn baked_file(&self) -> String {
        format!("buildings/{}.glb", self.name())
    }

    /// True for a model a single lot may take. A row piece or a corner model fronts several
    /// lots or two streets: only the corner and row detection of MODELS-10b may place one, and
    /// the generic single-lot pick stays out of their way until it exists.
    pub fn is_single_lot(&self) -> bool {
        self.row.is_none() && self.frontages.is_empty()
    }
}

#[derive(Debug, Default)]
pub struct BuildingModels {
    models: Vec<BuildingModel>,
    cells: BTreeMap<(ZoneKind, u8), Vec<usize>>,
    /// Models whose file did not load: their lots keep the simulation's massing.
    failed: Vec<AtomicBool>,
}

fn zone_kind(name: &str) -> Option<ZoneKind> {
    Some(match name {
        "residential" => ZoneKind::Residential,
        "commercial" => ZoneKind::Commercial,
        "industrial" => ZoneKind::Industrial,
        "office" => ZoneKind::Office,
        "mixed_use" => ZoneKind::MixedUse,
        _ => return None,
    })
}

fn density(name: &str) -> Option<Density> {
    Some(match name {
        "low" => Density::Low,
        "medium" => Density::Medium,
        "high" => Density::High,
        _ => return None,
    })
}

/// SplitMix64's finalizer: the same lot gets the same model in every session and every build.
pub(crate) fn mix(key: u64) -> u64 {
    let mut bits = key.wrapping_add(0x9e37_79b9_7f4a_7c15);
    bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    bits ^ (bits >> 31)
}

impl BuildingModels {
    /// The models of the repository's manifest, indexed on first use.
    pub fn get() -> &'static Self {
        static MODELS: OnceLock<BuildingModels> = OnceLock::new();
        MODELS.get_or_init(|| {
            Self::parse(MANIFEST).unwrap_or_else(|error| {
                log::error!("building model manifest: {error}");
                Self::default()
            })
        })
    }

    /// Tab separated `name zone density width depth height sha256 noprops_sha256` lines, with
    /// the optional trailing columns `style row open_side frontages` of the MODELS-10 assets;
    /// `#` starts a comment. The checksums belong to `scripts/sync_building_models.py`, which
    /// keeps the files in sync with the Blender output; they are only checked for being present.
    /// The noprops one is `-` for a model without a `.noprops.glb`, whose props are baked into
    /// it: the unbaked variant is the one drawn, its props instanced by `building_props`. An
    /// optional column is `-` when the model has no value for it, and a line stops at the last
    /// column it has: the old 8-field lines still parse.
    pub fn parse(manifest: &str) -> Result<Self, String> {
        let mut index = Self::default();
        for (number, line) in manifest.lines().enumerate() {
            if line.trim().is_empty() || line.starts_with('#') {
                continue;
            }
            let at = |what: &str| format!("line {}: {what}", number + 1);
            let fields: Vec<_> = line.split('\t').collect();
            if !(8..=12).contains(&fields.len()) {
                return Err(at("expected 8 to 12 fields"));
            }
            let [name, zone, dens, width, depth, height, sha, noprops] = fields[..8] else {
                unreachable!("the field count was just checked")
            };
            // The optional trailing columns, in order, `-` or absent for no value.
            let rest = &fields[8..];
            let column = |at: usize| {
                rest.get(at)
                    .copied()
                    .map(str::to_owned)
                    .filter(|value| !value.is_empty() && value != "-")
            };
            let is_sha =
                |sha: &str| sha.len() == 64 && sha.bytes().all(|byte| byte.is_ascii_hexdigit());
            if !is_sha(sha) {
                return Err(at("sha256 is not 64 hex digits"));
            }
            if noprops != "-" && !is_sha(noprops) {
                return Err(at("noprops sha256 is neither 64 hex digits nor -"));
            }
            let zone = zone_kind(zone).ok_or_else(|| at("unknown zone"))?;
            let dens = density(dens).ok_or_else(|| at("unknown density"))?;
            let size = |value: &str| {
                value
                    .parse::<f32>()
                    .ok()
                    .filter(|size| size.is_finite() && *size > 0.0)
                    .ok_or_else(|| at("size is not a positive number"))
            };
            let style = column(0);
            let row = column(1);
            if let Some(row) = &row {
                if row != "mid" && row != "end" {
                    return Err(at("row is neither mid nor end"));
                }
            }
            let open_side = column(2);
            if open_side.is_some() && row.is_none() {
                return Err(at("open_side without a row"));
            }
            if let Some(side) = &open_side {
                if side != "-x" && side != "+x" {
                    return Err(at("open_side is neither -x nor +x"));
                }
            }
            let frontages: Vec<String> = column(3)
                .map(|list| list.split(',').map(str::to_owned).collect())
                .unwrap_or_default();
            for side in &frontages {
                if !matches!(side.as_str(), "-x" | "+x" | "-y" | "+y") {
                    return Err(at("frontage is not a side (-x, +x, -y, +y)"));
                }
            }
            index
                .cells
                .entry((zone, dens.ordinal()))
                .or_default()
                .push(index.models.len());
            index.failed.push(AtomicBool::new(false));
            index.models.push(BuildingModel {
                file: if noprops == "-" {
                    format!("buildings/{name}.glb")
                } else {
                    format!("buildings/{name}.noprops.glb")
                },
                width: size(width)?,
                depth: size(depth)?,
                height: size(height)?,
                style,
                row,
                open_side,
                frontages,
            });
        }
        Ok(index)
    }

    pub fn model(&self, index: usize) -> &BuildingModel {
        &self.models[index]
    }

    pub fn models(&self) -> &[BuildingModel] {
        &self.models
    }

    /// Records that a model's file did not load. True the first time, so the caller logs once.
    pub fn mark_failed(&self, index: usize) -> bool {
        self.failed
            .get(index)
            .is_some_and(|failed| !failed.swap(true, Ordering::Relaxed))
    }

    pub fn is_failed(&self, index: usize) -> bool {
        self.failed
            .get(index)
            .is_some_and(|failed| failed.load(Ordering::Relaxed))
    }

    /// The model for a `width` (frontage) by `depth` footprint of this zone. A model fits when
    /// it is no larger than the footprint, or shrinks uniformly to it by no more than
    /// `min_scale` (1 for no shrinking). Of the models that fit, the one covering the most
    /// ground wins, then the one closest to the footprint's proportions; models of that same
    /// footprint are told apart by `key`.
    pub fn select(
        &self,
        zone: ZoneKind,
        density: Density,
        width: f32,
        depth: f32,
        min_scale: f32,
        key: u64,
    ) -> Option<Choice> {
        // Row pieces and corner models stay out: they need the corner and row detection of
        // MODELS-10b, and a plain lot must keep drawing the plain models.
        let candidates: Vec<usize> = self
            .cells
            .get(&(zone, density.ordinal()))?
            .iter()
            .copied()
            .filter(|&index| self.models[index].is_single_lot())
            .collect();
        let candidates = candidates.as_slice();
        let scale_of = |model: &BuildingModel| {
            let fit = |room: f32, size: f32| {
                if size <= room + FIT_EPSILON_M {
                    1.0
                } else {
                    room / size
                }
            };
            fit(width, model.width).min(fit(depth, model.depth))
        };
        let proportion = (width / depth).ln();
        let rank = |model: &BuildingModel| {
            let scale = scale_of(model);
            (
                model.width * model.depth * scale * scale,
                -((model.width / model.depth).ln() - proportion).abs(),
            )
        };
        let best = candidates
            .iter()
            .map(|&index| &self.models[index])
            .filter(|model| scale_of(model) >= min_scale)
            .max_by(|a, b| {
                let (a, b) = (rank(a), rank(b));
                a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1))
            })?;
        let same: Vec<_> = candidates
            .iter()
            .copied()
            .filter(|&index| {
                let model = &self.models[index];
                model.width == best.width && model.depth == best.depth
            })
            .collect();
        Some(Choice {
            index: same[(mix(key) % same.len() as u64) as usize],
            scale: scale_of(best),
        })
    }
}

/// A model chosen for a footprint, and how much it is shrunk to fit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Choice {
    pub index: usize,
    pub scale: f32,
}

/// Where and how to draw a model for a building.
#[derive(Debug, Clone, Copy)]
pub struct Placement {
    pub model: usize,
    pub pos: Vec3,
    /// The model's +X along the frontage; its length is the uniform scale the model is drawn at.
    pub dir: Vec3,
    pub tint: LinearColor,
    /// The simulation's own shell stays under the model: its walkway and retaining skirts.
    pub keeps_ground: bool,
}

/// The direction that turns a model's +X along `footprint`'s first axis with its street side
/// (-Y) towards `door`. Without a door, the footprint's first axis alone.
pub fn dir_towards(footprint: &OBB, door: Vec2) -> Option<Vec3> {
    let across = footprint.axis()[0].try_normalize()?;
    let outward = door - footprint.center();
    let street_side = Vec2::new(0.0, -1.0).rotated_by(across);
    let across = if street_side.dot(outward) < 0.0 {
        -across
    } else {
        across
    };
    Some(across.z0())
}

/// Where a model smaller than `ground` stands on it: on the street edge, as near the door as
/// the ground's width allows, so its entrance meets the simulation's walkway.
fn seated(ground: &OBB, dir: Vec3, door: Vec2, model: &BuildingModel, scale: f32) -> Vec2 {
    let [width, depth] = ground.axis().map(Vec2::mag);
    let along = dir.xy();
    let street = Vec2::new(0.0, -1.0).rotated_by(along);
    let slack = ((width - model.width * scale) * 0.5).max(0.0);
    let lateral = (door - ground.center()).dot(along).clamp(-slack, slack);
    let forward = ((depth - model.depth * scale) * 0.5).max(0.0);
    ground.center() + street * forward + along * lateral
}

/// A building's model. A lot the simulation reserves as a plain rectangle takes the model of
/// the largest footprint that fits it, facing the street like the services do. A grown, profiled
/// site takes the model that fits the ground its shell was graded for: the lot is larger, and
/// the shell, door and walkway stay the simulation's.
pub fn placement(models: &BuildingModels, building: &Building) -> Option<Placement> {
    place(models, building).filter(|placed| {
        !models.is_failed(placed.model) && placed.pos.is_finite() && placed.dir.is_finite()
    })
}

fn place(models: &BuildingModels, building: &Building) -> Option<Placement> {
    let key = building.id.data().as_ffi();
    if let Some(site) = building.development() {
        let fit = site.frozen_shell.as_ref()?.fit();
        let ground = fit.footprint();
        // A save can carry anything: `seated` would panic on a NaN and the instance would
        // vanish into one.
        if !(fit.door().is_finite()
            && fit.base_z().is_finite()
            && ground.corners.iter().all(|corner| corner.is_finite()))
        {
            return None;
        }
        let [width, depth] = ground.axis().map(Vec2::mag);
        let chosen = models.select(
            site.zone.kind,
            site.zone.density,
            width,
            depth,
            PROFILED_MIN_SCALE,
            key,
        )?;
        let abandoned = matches!(
            site.site,
            simulation::map::GrowableSiteState::Abandoned { .. }
        );
        let tint = if abandoned {
            LinearColor::new(ABANDONED_TINT, ABANDONED_TINT, ABANDONED_TINT, 1.0)
        } else {
            LinearColor::WHITE
        };
        let dir = dir_towards(&ground, fit.door().xy())?;
        let pos = seated(
            &ground,
            dir,
            fit.door().xy(),
            models.model(chosen.index),
            chosen.scale,
        );
        return Some(Placement {
            model: chosen.index,
            pos: pos.z(fit.base_z()),
            dir: dir * chosen.scale,
            tint,
            keeps_ground: true,
        });
    }
    let (zone, density) = match building.kind {
        BuildingKind::House => (ZoneKind::Residential, Density::Low),
        BuildingKind::GoodsCompany(id) => {
            let growable = try_prototype(GrowableCompanyID::from(id)).filter(|p| p.growable)?;
            let zone = match growable.chain_key().zone_kind {
                GrowableZoneKind::Pure(kind) => kind,
                GrowableZoneKind::MixedUse => ZoneKind::MixedUse,
            };
            (zone, growable.density)
        }
        _ => return None,
    };
    if !(building.height.is_finite()
        && building.obb.corners.iter().all(|corner| corner.is_finite()))
    {
        return None;
    }
    let [width, depth] = building.obb.axis().map(Vec2::mag);
    let model = models.select(zone, density, width, depth, 1.0, key)?.index;
    Some(Placement {
        model,
        pos: building.obb.center().z(building.height),
        dir: instance_dir(&building.obb)?,
        tint: LinearColor::WHITE,
        keeps_ground: false,
    })
}

#[cfg(test)]
pub(crate) mod tests {
    #[test]
    fn a_model_knows_its_manifest_name_and_its_baked_file() {
        let unbaked = BuildingModel {
            file: "buildings/office_high.noprops.glb".into(),
            width: 1.0,
            depth: 1.0,
            height: 1.0,
            ..Default::default()
        };
        assert_eq!(unbaked.name(), "office_high");
        assert_eq!(unbaked.baked_file(), "buildings/office_high.glb");
        let baked = BuildingModel {
            file: "buildings/park_small.glb".into(),
            ..unbaked
        };
        assert_eq!(baked.name(), "park_small");
        assert_eq!(baked.baked_file(), baked.file);
    }

    use super::*;
    use geom::{vec2, vec3};
    use std::collections::BTreeMap;

    const FIXTURE: &str = "\
# name\tzone\tdensity\twidth_m\tdepth_m\theight_m\tsha256
low_12\tresidential\tlow\t12\t12\t8
low_16\tresidential\tlow\t16\t16\t9
low_20_a\tresidential\tlow\t20\t20\t10
low_20_b\tresidential\tlow\t20\t20\t11
low_20_c\tresidential\tlow\t20\t20\t12
low_16x24\tresidential\tlow\t16\t24\t10
low_24x16\tresidential\tlow\t24\t16\t10
shop\tcommercial\tlow\t20\t20\t7
tower\toffice\thigh\t30\t30\t40
";

    const SHA: &str = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    /// `FIXTURE` rows end in the checksum column.
    fn with_sha(rows: &str) -> String {
        rows.lines()
            .map(|row| {
                if row.starts_with('#') || row.is_empty() {
                    format!("{row}\n")
                } else {
                    format!("{row}\t{SHA}\t-\n")
                }
            })
            .collect()
    }

    fn fixture() -> BuildingModels {
        BuildingModels::parse(&with_sha(FIXTURE)).unwrap()
    }

    fn pick(models: &BuildingModels, w: f32, d: f32, key: u64) -> Option<&str> {
        models
            .select(ZoneKind::Residential, Density::Low, w, d, 1.0, key)
            .map(|choice| models.model(choice.index).file.as_str())
    }

    #[test]
    fn the_repository_manifest_indexes_every_model_file() {
        let models = BuildingModels::parse(MANIFEST).unwrap();
        // Every row of the manifest `scripts/sync_building_models.py` writes is a model.
        let rows = MANIFEST
            .lines()
            .filter(|row| !row.is_empty() && !row.starts_with('#'))
            .count();
        assert_eq!(models.models().len(), rows);
        assert!(rows > 0);
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/models");
        for model in models.models() {
            assert!(assets.join(&model.file).is_file(), "{}", model.file);
        }
    }

    #[test]
    fn a_model_with_an_unbaked_variant_is_drawn_from_it() {
        let models = BuildingModels::parse(&format!(
            "baked\tresidential\tlow\t12\t12\t8\t{SHA}\t-\nyard\tresidential\tlow\t12\t12\t8\t{SHA}\t{SHA}\n"
        ))
        .unwrap();
        let files: Vec<_> = models.models().iter().map(|m| m.file.as_str()).collect();
        assert_eq!(files, ["buildings/baked.glb", "buildings/yard.noprops.glb"]);
    }

    #[test]
    fn a_malformed_manifest_names_the_line() {
        for (text, error) in [
            (
                "a\tresidential\tlow\t1\t1\t1",
                "line 1: expected 8 to 12 fields",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tSHA",
                "line 1: expected 8 to 12 fields",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tSHA\t-\tm\tmid\t-x\t-y\t+\textra",
                "line 1: expected 8 to 12 fields",
            ),
            ("\na\tgarden\tlow\t1\t1\t1\tSHA\t-", "line 2: unknown zone"),
            (
                "a\toffice\tdense\t1\t1\t1\tSHA\t-",
                "line 1: unknown density",
            ),
            (
                "a\toffice\thigh\t0\t1\t1\tSHA\t-",
                "line 1: size is not a positive number",
            ),
            (
                "a\toffice\thigh\tx\t1\t1\tSHA\t-",
                "line 1: size is not a positive number",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tSHA\tabc",
                "line 1: noprops sha256 is neither 64 hex digits nor -",
            ),
            (
                "a\toffice\thigh\t1\t1\t1\tabc\t-",
                "line 1: sha256 is not 64 hex digits",
            ),
        ] {
            let text = text.replace("SHA", SHA);
            assert_eq!(BuildingModels::parse(&text).unwrap_err(), error);
        }
    }

    /// The optional `style row open_side frontages` columns of the MODELS-10 assets: a line
    /// carries them up to the last one it has a value for, `-` for a gap, and the old 8-field
    /// lines still parse.
    #[test]
    fn the_optional_columns_parse() {
        let models = BuildingModels::parse(&format!(
            "plain\tresidential\tlow\t12\t12\t8\t{SHA}\t-\n\
             styled\tresidential\tlow\t12\t12\t8\t{SHA}\t-\tmodern\n\
             mid\tresidential\tmedium\t6\t20\t9\t{SHA}\t-\ttraditional\tmid\n\
             end\tresidential\tmedium\t6\t20\t9\t{SHA}\t-\tbrick\tend\t-x\n\
             corner\tcommercial\tlow\t20\t20\t9\t{SHA}\t-\tpostwar\t-\t-\t-y,+x\n"
        ))
        .unwrap();
        let none = (None, None, None, Vec::<String>::new());
        let [plain, styled, mid, end, corner] = &models.models()[..5] else {
            unreachable!("the manifest above has five rows")
        };
        let columns = |model: &BuildingModel| {
            (
                model.style.clone(),
                model.row.clone(),
                model.open_side.clone(),
                model.frontages.clone(),
            )
        };
        assert_eq!(columns(plain), none);
        assert!(plain.is_single_lot());
        assert_eq!(
            columns(styled),
            (Some("modern".to_owned()), None, None, vec![])
        );
        assert!(styled.is_single_lot());
        assert_eq!(
            columns(mid),
            (
                Some("traditional".to_owned()),
                Some("mid".to_owned()),
                None,
                vec![]
            )
        );
        assert!(!mid.is_single_lot());
        assert_eq!(
            columns(end),
            (
                Some("brick".to_owned()),
                Some("end".to_owned()),
                Some("-x".to_owned()),
                vec![]
            )
        );
        assert!(!end.is_single_lot());
        assert_eq!(
            columns(corner),
            (
                Some("postwar".to_owned()),
                None,
                None,
                vec!["-y".to_owned(), "+x".to_owned()]
            )
        );
        assert!(!corner.is_single_lot());
    }

    #[test]
    fn the_optional_columns_are_checked() {
        for (text, error) in [
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\tmodern\tside",
                "line 1: row is neither mid nor end",
            ),
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\t-\t-\t-x",
                "line 1: open_side without a row",
            ),
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\t-\tend\t+z",
                "line 1: open_side is neither -x nor +x",
            ),
            (
                "a\tresidential\tlow\t1\t1\t1\tSHA\t-\t-\t-\t-\t-y,+z",
                "line 1: frontage is not a side (-x, +x, -y, +y)",
            ),
        ] {
            let text = text.replace("SHA", SHA);
            assert_eq!(BuildingModels::parse(&text).unwrap_err(), error);
        }
    }

    /// Row pieces and corner models are indexed, but the generic single-lot pick must not draw
    /// them: they need the corner and row detection of MODELS-10b.
    #[test]
    fn row_and_corner_models_stay_out_of_the_single_lot_pick() {
        let models = BuildingModels::parse(&format!(
            "plain\tresidential\tlow\t16\t16\t9\t{SHA}\t-\n\
             mid\tresidential\tlow\t8\t20\t9\t{SHA}\t-\ttraditional\tmid\n\
             end\tresidential\tlow\t8\t20\t9\t{SHA}\t-\ttraditional\tend\t-x\n\
             corner\tresidential\tlow\t20\t20\t9\t{SHA}\t-\ttraditional\t-\t-\t-y,+x\n"
        ))
        .unwrap();
        assert_eq!(models.models().len(), 4);
        let pick = |w: f32, d: f32| {
            models
                .select(ZoneKind::Residential, Density::Low, w, d, 1.0, 0)
                .map(|choice| models.model(choice.index).name().to_owned())
        };
        // The 16 m lot takes the plain model, not the bigger corner one.
        assert_eq!(pick(16.0, 16.0).as_deref(), Some("plain"));
        // A narrow lot that only the row pieces would fit stays undrawn until MODELS-10b.
        assert_eq!(pick(8.0, 20.0), None);
        // A cell of nothing but corner models picks nothing.
        let corners = BuildingModels::parse(&format!(
            "corner\tresidential\tlow\t20\t20\t9\t{SHA}\t-\ttraditional\t-\t-\t-y,+x\n"
        ))
        .unwrap();
        assert!(corners
            .select(ZoneKind::Residential, Density::Low, 20.0, 20.0, 1.0, 0)
            .is_none());
    }

    /// Pinned before the MODELS-10a sync brought in the row, row-end and corner models: the
    /// generic single-lot pick draws exactly the models it drew before the sync, for the same
    /// building id. A change here is a change of every city's skyline.
    #[test]
    fn the_row_and_corner_sync_leaves_the_single_lot_picks_alike() {
        let models = BuildingModels::get();
        let pick = |zone, density, width, depth, min_scale, key| {
            models
                .select(zone, density, width, depth, min_scale, key)
                .map(|choice| models.model(choice.index).name().to_owned())
        };
        let (r, c, o, i, m) = (
            ZoneKind::Residential,
            ZoneKind::Commercial,
            ZoneKind::Office,
            ZoneKind::Industrial,
            ZoneKind::MixedUse,
        );
        assert_eq!(
            [0, 1, 2, 3].map(|key| pick(r, Density::Low, 16.0, 16.0, 1.0, key)),
            [
                Some("residential_low_16x16_s015".to_owned()),
                Some("residential_low_16x16_s001".to_owned()),
                Some("residential_low_16x16_s014".to_owned()),
                Some("residential_low_16x16_s013".to_owned()),
            ]
        );
        assert_eq!(
            [0, 1, 2, 5].map(|key| pick(r, Density::Low, 20.0, 20.0, 1.0, key)),
            [
                Some("residential_low_20x20_s015".to_owned()),
                Some("residential_low_20x20_s008".to_owned()),
                Some("residential_low_20x20_s001".to_owned()),
                Some("residential_low_20x20_s004".to_owned()),
            ]
        );
        assert_eq!(
            [4, 9].map(|key| pick(r, Density::Low, 30.0, 30.0, 1.0, key)),
            [
                Some("residential_low_20x20_s010".to_owned()),
                Some("residential_low_20x20_s007".to_owned()),
            ]
        );
        assert_eq!(
            [3, 7].map(|key| pick(r, Density::Medium, 20.0, 20.0, PROFILED_MIN_SCALE, key)),
            [
                Some("residential_medium_20x20_s008".to_owned()),
                Some("residential_medium_20x20_s008".to_owned()),
            ]
        );
        assert_eq!(
            [0, 2, 6].map(|key| pick(c, Density::Low, 20.0, 20.0, 1.0, key)),
            [
                Some("commercial_low_20x20_s004".to_owned()),
                Some("commercial_low".to_owned()),
                Some("commercial_low_20x20_s001".to_owned()),
            ]
        );
        assert_eq!(
            [1, 8].map(|key| pick(c, Density::High, 30.0, 30.0, 1.0, key)),
            [
                Some("commercial_high_v2".to_owned()),
                Some("commercial_high".to_owned()),
            ]
        );
        assert_eq!(
            [2, 11].map(|key| pick(o, Density::High, 30.0, 30.0, 1.0, key)),
            [
                Some("office_high".to_owned()),
                Some("office_high_v2".to_owned()),
            ]
        );
        assert_eq!(
            [0, 3].map(|key| pick(i, Density::Low, 20.0, 20.0, 1.0, key)),
            [
                Some("industrial_low_v2".to_owned()),
                Some("industrial_low_v2".to_owned()),
            ]
        );
        assert_eq!(
            [1, 4].map(|key| pick(m, Density::Medium, 20.0, 20.0, 1.0, key)),
            [
                Some("mixed_use_v2".to_owned()),
                Some("mixed_use".to_owned()),
            ]
        );
        assert_eq!(
            [5, 13].map(|key| pick(r, Density::High, 18.0, 18.0, PROFILED_MIN_SCALE, key)),
            [
                Some("residential_high_20x18_s002".to_owned()),
                Some("residential_high_20x18_s007".to_owned()),
            ]
        );
        // The new 6-8 m wide row pieces would fit a narrow lot; they must not leak into it.
        for key in 0..3u64 {
            assert_eq!(pick(r, Density::Medium, 8.0, 20.0, 1.0, key), None);
        }
    }

    #[test]
    fn the_largest_footprint_that_fits_wins() {
        let models = fixture();
        assert_eq!(pick(&models, 17.0, 17.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 12.0, 12.0, 0), Some("buildings/low_12.glb"));
        assert_eq!(
            pick(&models, 100.0, 100.0, 0).map(|f| f.contains("low_20")),
            Some(true)
        );
        // A hair under the footprint is the same lot, a visible amount is not.
        assert_eq!(pick(&models, 15.995, 16.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 15.9, 16.0, 0), Some("buildings/low_12.glb"));
    }

    #[test]
    fn a_footprint_never_exceeds_the_lot_in_either_axis() {
        let models = fixture();
        // 16x24 has the larger area than 16x16 but the lot is only 20 deep.
        assert_eq!(pick(&models, 16.0, 20.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(
            pick(&models, 16.0, 24.0, 0),
            Some("buildings/low_16x24.glb")
        );
        assert_eq!(
            pick(&models, 24.0, 16.0, 0),
            Some("buildings/low_24x16.glb")
        );
        assert_eq!(pick(&models, 11.9, 40.0, 0), None);
        assert_eq!(pick(&models, 40.0, 11.9, 0), None);
    }

    #[test]
    fn a_model_shrinks_to_fit_by_no_more_than_the_minimum_scale() {
        let models = fixture();
        let scaled = |w: f32, d: f32, min: f32| {
            models
                .select(ZoneKind::Residential, Density::Low, w, d, min, 0)
                .map(|choice| (models.model(choice.index).width, choice.scale))
        };
        // The 20 m models shrink to 0.9 for an 18 m footprint, when that is allowed...
        let (width, scale) = scaled(18.0, 18.0, 0.85).unwrap();
        assert_eq!(width, 20.0);
        assert!((scale - 0.9).abs() < 1e-6);
        // ...and the 16 m model at full size otherwise.
        assert_eq!(scaled(18.0, 18.0, 1.0), Some((16.0, 1.0)));
        // 0.85 of 20 m is 17 m: 17.1 shrinks, 16.9 does not.
        assert!(scaled(17.1, 17.1, 0.85).unwrap().0 == 20.0);
        assert_eq!(scaled(16.9, 16.9, 0.85), Some((16.0, 1.0)));
        // The tighter axis sets the scale of both.
        let (width, scale) = scaled(20.0, 18.0, 0.85).unwrap();
        assert_eq!(width, 20.0);
        assert!((scale - 0.9).abs() < 1e-6);
        // A model that fits is never scaled up.
        assert_eq!(
            scaled(100.0, 100.0, 0.85).map(|(_, scale)| scale),
            Some(1.0)
        );
    }

    #[test]
    fn equal_areas_prefer_the_lot_proportions() {
        let models = BuildingModels::parse(&with_sha(
            "wide\tresidential\tlow\t24\t16\t10\ntall\tresidential\tlow\t16\t24\t10\n",
        ))
        .unwrap();
        // Same area: the footprint closer to the lot's proportions wins, whatever the order.
        assert_eq!(pick(&models, 30.0, 26.0, 0), Some("buildings/wide.glb"));
        assert_eq!(pick(&models, 26.0, 30.0, 0), Some("buildings/tall.glb"));
        assert_eq!(pick(&models, 24.0, 24.0, 0).is_some(), true);
    }

    #[test]
    fn zone_and_density_select_the_set() {
        let models = fixture();
        let office = |zone, density| {
            models
                .select(zone, density, 50.0, 50.0, 1.0, 0)
                .map(|choice| choice.index)
        };
        assert!(office(ZoneKind::Office, Density::High).is_some());
        assert!(office(ZoneKind::Office, Density::Low).is_none());
        assert!(office(ZoneKind::Industrial, Density::Low).is_none());
        assert_eq!(
            models
                .model(office(ZoneKind::Commercial, Density::Low).unwrap())
                .file,
            "buildings/shop.glb"
        );
        assert!(models
            .select(ZoneKind::Office, Density::High, 29.9, 30.0, 1.0, 0)
            .is_none());
    }

    #[test]
    fn the_key_picks_the_variant_deterministically() {
        let models = fixture();
        let chosen: Vec<_> = (0..64)
            .map(|key| pick(&models, 20.0, 20.0, key).unwrap().to_string())
            .collect();
        let again: Vec<_> = (0..64)
            .map(|key| pick(&models, 20.0, 20.0, key).unwrap().to_string())
            .collect();
        assert_eq!(chosen, again);
        // Every variant of the footprint is used, and nothing else.
        let mut used: Vec<_> = chosen.clone();
        used.sort();
        used.dedup();
        assert_eq!(
            used,
            [
                "buildings/low_20_a.glb",
                "buildings/low_20_b.glb",
                "buildings/low_20_c.glb"
            ]
        );
        // A different index built from the same text agrees.
        let other = fixture();
        assert_eq!(pick(&other, 20.0, 20.0, 7), pick(&models, 20.0, 20.0, 7));
        // Pinned, so a change of the hash (and every city's skyline) is a decision.
        assert_eq!(
            [0, 1, 2, 3, 4, 5].map(|key| pick(&models, 20.0, 20.0, key).unwrap().to_string()),
            [
                "buildings/low_20_b.glb",
                "buildings/low_20_c.glb",
                "buildings/low_20_b.glb",
                "buildings/low_20_a.glb",
                "buildings/low_20_b.glb",
                "buildings/low_20_c.glb",
            ]
        );
    }

    #[test]
    fn neighbouring_keys_do_not_all_pick_alike() {
        let models = BuildingModels::parse(MANIFEST).unwrap();
        let picks: std::collections::BTreeSet<_> = (0..200u64)
            .filter_map(|id| {
                models
                    .select(
                        ZoneKind::Residential,
                        Density::Low,
                        16.0,
                        16.0,
                        1.0,
                        id << 32 | 1,
                    )
                    .map(|choice| choice.index)
            })
            .collect();
        assert!(picks.len() >= 8, "{} variants of 16", picks.len());
    }

    #[test]
    fn the_street_side_faces_the_door() {
        // The footprint's first axis runs along the frontage, but which way is the street
        // is the door's: the model turns by half a turn when the door is on the other side.
        for turn in [0.0_f32, 0.7, 2.0, -1.3, 3.0] {
            let facing = Vec2::new(turn.cos(), turn.sin());
            for side in [-1.0, 1.0] {
                let centre = vec2(40.0, -10.0);
                // 14 m deep along `facing`, 18 m of frontage across it.
                let lot = OBB::new(centre, facing, 14.0, 18.0);
                let door = centre + facing * side * 7.0;
                let dir = dir_towards(&lot, door).unwrap();
                let street_side = Vec2::new(0.0, -1.0).rotated_by(dir.xy());
                assert!(
                    street_side.distance(facing * side) < 1e-4,
                    "turn {turn} side {side}: -Y maps to {street_side:?}"
                );
                assert_eq!(dir.z, 0.0);
                // +X stays along the frontage.
                assert!(dir.xy().dot(facing.perpendicular()).abs() > 0.999);
            }
        }
    }

    fn init() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
    }

    #[test]
    fn a_legacy_house_takes_the_model_of_its_lot() {
        use common::saveload::{Bincode, Encoder};
        use scenarios::builders::{fill_houses, grid_city};
        use scenarios::ScenarioCtx;
        use simulation::SimulationOptions;

        init();
        let mut fixture = ScenarioCtx::new(SimulationOptions {
            terrain_size: 4,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        grid_city(&mut fixture, vec2(700.0, 700.0), 3, 3, 160.0);
        let homes = fill_houses(&mut fixture, 8);
        assert!(!homes.is_empty());
        let models = BuildingModels::get();
        let map = fixture.sim.map();
        for home in homes {
            let house = map.get(home).unwrap();
            let [width, depth] = house.obb.axis().map(Vec2::mag);
            let placed = placement(models, house).unwrap_or_else(|| {
                panic!("no model for a {width} x {depth} lot");
            });
            let model = models.model(placed.model);
            assert!(model.width <= width + 0.01 && model.depth <= depth + 0.01);
            assert_eq!(placed.pos, house.obb.center().z(house.height));
            // The model's -Y, its street side, faces the door whatever way the lot is turned.
            let street_side = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy().normalize());
            let outward = house.door_pos.xy() - house.obb.center();
            assert!(
                street_side.dot(outward) > 0.0,
                "{street_side:?} vs {outward:?} for {:?}",
                house.obb.corners
            );
            assert!((placed.dir.mag() - 1.0).abs() < 1e-6);
            assert!(!placed.keeps_ground);
            assert_eq!(<[f32; 4]>::from(placed.tint), [1.0; 4]);
            // The choice belongs to the building: asking again, or after a save and load, agrees.
            let reloaded: Building = Bincode::decode(&Bincode::encode(house).unwrap()).unwrap();
            for building in [house, &reloaded] {
                let again = placement(models, building).unwrap();
                assert_eq!(again.model, placed.model);
                assert_eq!((again.pos, again.dir), (placed.pos, placed.dir));
            }
        }
    }

    #[test]
    fn a_service_building_is_not_a_zoned_lot() {
        use scenarios::ScenarioCtx;
        use simulation::Simulation;

        init();
        let mut ctx = ScenarioCtx::new(simulation::SimulationOptions {
            terrain_size: 2,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        ctx.sim = Simulation::new_authored_flat(2, 0).unwrap();
        let station = scenarios::builtin::commissioned_station(&mut ctx).unwrap();
        let map = ctx.sim.map();
        assert!(placement(BuildingModels::get(), map.get(station).unwrap()).is_none());
    }

    /// A building grown on a profiled parcel, with the shell the simulation froze for it.
    pub(crate) fn profiled(
        zone: ZoneKind,
        density: Density,
        site: simulation::map::GrowableSiteState,
    ) -> Building {
        profiled_at(zone, density, site, vec3(12.0, 50.0, 3.0), 3.0)
    }

    pub(crate) fn profiled_at(
        zone: ZoneKind,
        density: Density,
        site: simulation::map::GrowableSiteState,
        door: Vec3,
        base_z: f32,
    ) -> Building {
        use common::saveload::{Bincode, Encoder};
        use prototypes::GrowableMassingStyle;
        use simulation::map::{
            procgen::ColoredMesh, BuildingID, GrowableDevelopment, RoadID, ZoneCell,
        };
        use slotmapd::KeyData;

        // 20 m of frontage along +Y, 18 m deep along -X: the street is on the -X side, and the
        // parcel is a metre larger all round.
        let ground = OBB::new_corners([
            vec2(30.0, 41.0),
            vec2(30.0, 59.0),
            vec2(12.0, 59.0),
            vec2(12.0, 41.0),
        ]);
        // `FrozenGrowableShell`, field by field, as the save format has it.
        let shell = Bincode::encode(&(
            0u32,
            ground,
            ground,
            base_z,
            door,
            [door; 4],
            door,
            GrowableMassingStyle::House,
            Vec::<f32>::new(),
        ))
        .unwrap();
        let development = GrowableDevelopment {
            zone: ZoneCell {
                kind: zone,
                density,
            },
            level: 1,
            floors: 2,
            roof_z: 9.0,
            approved_value_band: 0,
            frozen_shell: Some(Bincode::decode(&shell).unwrap()),
            home: None,
            planned_jobs: 0,
            site,
            business: None,
        };
        let lot = OBB::new(vec2(21.0, 50.0), Vec2::X, 20.0, 22.0);
        Bincode::decode(
            &Bincode::encode(&(
                BuildingID::from(KeyData::from_ffi(7 << 32 | 3)),
                door,
                BuildingKind::House,
                ColoredMesh::default(),
                lot,
                base_z,
                None::<simulation::map::Zone>,
                None::<RoadID>,
                Some(development),
            ))
            .unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn a_profiled_site_takes_the_model_that_fits_its_graded_ground() {
        use simulation::map::GrowableSiteState;

        init();
        let models = BuildingModels::get();
        let site = GrowableSiteState::Active;
        let building = profiled(ZoneKind::Residential, Density::Low, site);
        let placed = placement(models, &building).unwrap();
        let model = models.model(placed.model);
        // 18 x 18 m of ground, not the 20 m lot the parcel reserves: the 20 m models shrink to
        // 0.9 rather than leave it to the 16 m ones.
        assert_eq!((model.width, model.depth), (20.0, 20.0));
        assert!(
            (placed.dir.mag() - 0.9).abs() < 1e-6,
            "{}",
            placed.dir.mag()
        );
        assert!(placed.keeps_ground);
        // The shrunk model fills the ground exactly, so it stands on its centre.
        assert!(
            placed.pos.distance(vec2(21.0, 50.0).z(3.0)) < 1e-4,
            "{:?}",
            placed.pos
        );
        // The street (and the door) is on the -X side: -Y turns to -X.
        let street_side = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy().normalize());
        assert!(street_side.distance(-Vec2::X) < 1e-4, "{street_side:?}");
        assert_eq!(<[f32; 4]>::from(placed.tint), [1.0; 4]);

        // Abandonment darkens the model the way it darkens the shell.
        let abandoned = GrowableSiteState::Abandoned {
            since_elapsed_tick: 9,
        };
        let dark = placement(
            models,
            &profiled(ZoneKind::Residential, Density::Low, abandoned),
        )
        .unwrap();
        assert_eq!(dark.model, placed.model);
        assert!(dark.tint.r < 0.4 && dark.tint.r == dark.tint.g && dark.tint.g == dark.tint.b);

        // The 30 m towers do not fit 18 x 18 m: what is drawn fits it, shrunk by no more than
        // the minimum scale.
        let fits = |zone, density| {
            let placed = placement(models, &profiled(zone, density, site)).unwrap();
            let model = models.model(placed.model);
            let scale = placed.dir.mag();
            assert!(
                scale >= PROFILED_MIN_SCALE - 1e-6 && scale <= 1.0,
                "{model:?} {scale}"
            );
            assert!(model.width * scale <= 18.0 + 1e-3, "{model:?} {scale}");
            assert!(model.depth * scale <= 18.0 + 1e-3, "{model:?} {scale}");
        };
        fits(ZoneKind::Residential, Density::High);
        // The mixed-use sets are inset-sized too.
        fits(ZoneKind::MixedUse, Density::High);
    }

    #[test]
    fn a_legacy_growable_takes_the_model_of_its_zone_and_density() {
        use common::saveload::{Bincode, Encoder};
        use prototypes::GoodsCompanyID;
        use simulation::map::{procgen::ColoredMesh, BuildingID, RoadID};
        use slotmapd::KeyData;

        init();
        let models = BuildingModels::get();
        let growable = |name: &str, side: f32| -> Building {
            let lot = OBB::new(vec2(100.0, 100.0), Vec2::Y, side, side);
            Bincode::decode(
                &Bincode::encode(&(
                    BuildingID::from(KeyData::from_ffi(2 << 32 | 5)),
                    lot.center().z(1.0),
                    BuildingKind::GoodsCompany(GoodsCompanyID::new(name)),
                    ColoredMesh::default(),
                    lot,
                    1.5f32,
                    None::<simulation::map::Zone>,
                    None::<RoadID>,
                    None::<simulation::map::GrowableDevelopment>,
                ))
                .unwrap(),
            )
            .unwrap()
        };
        let file = |name, side| {
            let building = growable(name, side);
            let placed = placement(models, &building)?;
            assert_eq!(placed.pos, vec2(100.0, 100.0).z(1.5));
            assert_eq!(placed.dir, instance_dir(&building.obb).unwrap());
            Some(models.model(placed.model).file.clone())
        };
        let stem = |file: Option<String>| {
            file.map(|file| file.trim_start_matches("buildings/").to_string())
        };
        // industrial-l1, commercial-l1 and office-l1 are the low-density sectors; the medium
        // ones ask for the medium sets.
        assert!(stem(file("industrial-l1", 20.0))
            .unwrap()
            .starts_with("industrial_low"));
        assert!(stem(file("commercial-l1", 20.0))
            .unwrap()
            .starts_with("commercial_low"));
        assert!(stem(file("office-l1", 20.0))
            .unwrap()
            .starts_with("office_low"));
        assert!(stem(file("industrial-medium-l1", 20.0))
            .unwrap()
            .starts_with("industrial_medium"));
        // Nothing fits a lot smaller than the smallest model of the zone.
        assert!(file("industrial-l1", 10.0).is_none());
    }

    #[test]
    fn a_smaller_model_stands_on_the_street_edge_by_the_door() {
        let ground = OBB::new_corners([
            vec2(30.0, 41.0),
            vec2(30.0, 59.0),
            vec2(12.0, 59.0),
            vec2(12.0, 41.0),
        ]);
        let model = |side| BuildingModel {
            file: String::new(),
            width: side,
            depth: side,
            height: 8.0,
            ..Default::default()
        };
        let door = vec2(12.0, 55.0);
        let dir = dir_towards(&ground, door).unwrap();
        // 12 m of 18: 3 m to spare each way. Street edge, and as far towards the door as it goes.
        let pos = seated(&ground, dir, door, &model(12.0), 1.0);
        assert!(pos.distance(vec2(18.0, 53.0)) < 1e-4, "{pos:?}");
        // The door within reach is met exactly.
        let pos = seated(&ground, dir, vec2(12.0, 51.5), &model(12.0), 1.0);
        assert!(pos.distance(vec2(18.0, 51.5)) < 1e-4, "{pos:?}");
        // No room to spare: the ground's centre.
        let pos = seated(&ground, dir, door, &model(18.0), 1.0);
        assert!(pos.distance(vec2(21.0, 50.0)) < 1e-4, "{pos:?}");
        // A shrunk model counts at the size it is drawn: 20 m at 0.9 is the whole 18.
        let pos = seated(&ground, dir, door, &model(20.0), 0.9);
        assert!(pos.distance(vec2(21.0, 50.0)) < 1e-4, "{pos:?}");
    }

    #[test]
    fn a_profiled_site_without_a_frozen_shell_keeps_its_massing() {
        use crate::gui::selectable::tests::profiled_house;
        use simulation::map::BuildingID;
        use slotmapd::KeyData;

        init();
        let lot = OBB::new(vec2(21.0, 50.0), Vec2::X, 20.0, 22.0);
        let building = profiled_house(
            BuildingID::from(KeyData::from_ffi(1 << 32 | 1)),
            lot,
            Default::default(),
            3.0,
            9.0,
        );
        assert!(building.development().is_some());
        assert!(placement(BuildingModels::get(), &building).is_none());
    }

    #[test]
    fn a_model_that_did_not_load_leaves_its_lot_to_the_massing() {
        use simulation::map::GrowableSiteState;

        init();
        // Not the shared index: marking a model failed is for good.
        let models = BuildingModels::parse(MANIFEST).unwrap();
        let building = profiled(
            ZoneKind::Residential,
            Density::Low,
            GrowableSiteState::Active,
        );
        let placed = placement(&models, &building).unwrap();
        assert!(!models.is_failed(placed.model));
        // True once, so the load error is logged once however often the chunk is rebuilt.
        assert!(models.mark_failed(placed.model));
        assert!(!models.mark_failed(placed.model));
        assert!(models.is_failed(placed.model));
        assert!(placement(&models, &building).is_none());
        // The same variant stays out for every lot it was chosen for; other models are not
        // affected by it.
        let other = profiled(
            ZoneKind::Commercial,
            Density::Low,
            GrowableSiteState::Active,
        );
        assert!(placement(&models, &other).is_none_or(|other| other.model != placed.model));
    }

    #[test]
    fn corrupt_save_data_never_places_a_non_finite_instance() {
        use simulation::map::GrowableSiteState;

        init();
        let models = BuildingModels::get();
        let site = GrowableSiteState::Active;
        let at = |door, base_z| {
            placement(
                models,
                &profiled_at(ZoneKind::Residential, Density::Low, site, door, base_z),
            )
        };
        let door = vec3(12.0, 50.0, 3.0);
        assert!(at(door, 3.0).is_some());
        assert!(at(door, f32::NAN).is_none());
        assert!(at(door, f32::INFINITY).is_none());
        assert!(at(vec3(f32::NAN, 50.0, 3.0), 3.0).is_none());
        assert!(at(vec3(12.0, f32::INFINITY, 3.0), 3.0).is_none());
        assert!(at(vec3(12.0, 50.0, f32::NAN), 3.0).is_none());
    }

    /// Measures how many of a saved city's profiled buildings the manifest covers, and prints
    /// the (width, depth) histogram of their graded grounds, rounded to a metre, by zone and
    /// density: what the Blender sets still have to cover. Not a check:
    /// `EGR_SLOT_ROOT=<dir with the slots> EGR_SLOTS=showcase_city,zones2_city cargo test -p
    /// native_app report_model_coverage -- --ignored --nocapture`.
    #[test]
    #[ignore = "reads saved cities from EGR_SLOT_ROOT"]
    fn report_model_coverage() {
        use common::saveload::SlotId;
        use simulation::Simulation;

        init();
        let root = std::env::var("EGR_SLOT_ROOT").expect("EGR_SLOT_ROOT");
        let slots = std::env::var("EGR_SLOTS").expect("EGR_SLOTS");
        let models = BuildingModels::get();
        for slot in slots.split(',') {
            let sim = Simulation::load_from_slot(
                std::path::Path::new(&root),
                &SlotId::new(slot).unwrap(),
            )
            .unwrap();
            let map = sim.map();
            // (zone, density) -> (covered, total), and the grounds by (zone, density, w, d).
            let mut coverage: BTreeMap<(String, u8), (u32, u32)> = BTreeMap::new();
            let mut grounds: BTreeMap<(String, u8, i32, i32), (u32, bool)> = BTreeMap::new();
            let (mut profiled, mut shells) = (0, 0);
            for building in map.buildings().values() {
                let Some(site) = building.development() else {
                    continue;
                };
                profiled += 1;
                let Some(shell) = site.frozen_shell.as_ref() else {
                    continue;
                };
                shells += 1;
                let [width, depth] = shell.fit().footprint().axis().map(Vec2::mag);
                let zone = format!("{:?}", site.zone.kind);
                let density = site.zone.density.ordinal();
                let key = building.id.data().as_ffi();
                let covered = models
                    .select(
                        site.zone.kind,
                        site.zone.density,
                        width,
                        depth,
                        PROFILED_MIN_SCALE,
                        key,
                    )
                    .is_some();
                let cell = coverage.entry((zone.clone(), density)).or_default();
                cell.0 += u32::from(covered);
                cell.1 += 1;
                // Depth along the frontage's perpendicular, so 16 x 18 and 18 x 16 are both
                // seen as the model's frontage by depth.
                let at = grounds
                    .entry((zone, density, width.round() as i32, depth.round() as i32))
                    .or_insert((0, covered));
                at.0 += 1;
                at.1 &= covered;
            }
            println!("== {slot}: {profiled} profiled buildings, {shells} with a frozen shell");
            for ((zone, density), (covered, total)) in &coverage {
                println!("coverage {zone} density={density}: {covered}/{total}");
            }
            for ((zone, density, width, depth), (count, covered)) in &grounds {
                let mark = if *covered { "" } else { "  <- not all covered" };
                println!("ground {zone} density={density} {width}x{depth} m: {count}{mark}");
            }
        }
    }

    #[test]
    fn a_degenerate_footprint_has_no_direction() {
        assert!(dir_towards(&OBB::new(Vec2::ZERO, Vec2::X, 20.0, 0.0), Vec2::Y).is_none());
    }
}
