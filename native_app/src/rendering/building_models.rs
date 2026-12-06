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
use std::sync::OnceLock;

const MANIFEST: &str = include_str!("../../../assets/models/buildings/manifest.tsv");

/// A model fits a footprint it matches to this much, in meters.
const FIT_EPSILON_M: f32 = 0.01;

/// Walls are darkened like the shell's own when the site is abandoned.
const ABANDONED_TINT: f32 = 0.34;

#[derive(Debug, Clone, PartialEq)]
pub struct BuildingModel {
    /// Under `assets/models`.
    pub file: String,
    /// Along the frontage, then away from the street, in meters.
    pub width: f32,
    pub depth: f32,
    pub height: f32,
}

#[derive(Debug, Default)]
pub struct BuildingModels {
    models: Vec<BuildingModel>,
    cells: BTreeMap<(ZoneKind, u8), Vec<usize>>,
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
fn mix(key: u64) -> u64 {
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

    /// Tab separated `name zone density width depth height` lines; `#` starts a comment.
    pub fn parse(manifest: &str) -> Result<Self, String> {
        let mut index = Self::default();
        for (number, line) in manifest.lines().enumerate() {
            if line.trim().is_empty() || line.starts_with('#') {
                continue;
            }
            let at = |what: &str| format!("line {}: {what}", number + 1);
            let fields: Vec<_> = line.split('\t').collect();
            let [name, zone, dens, width, depth, height] = fields[..] else {
                return Err(at("expected 6 fields"));
            };
            let zone = zone_kind(zone).ok_or_else(|| at("unknown zone"))?;
            let dens = density(dens).ok_or_else(|| at("unknown density"))?;
            let size = |value: &str| {
                value
                    .parse::<f32>()
                    .ok()
                    .filter(|size| size.is_finite() && *size > 0.0)
                    .ok_or_else(|| at("size is not a positive number"))
            };
            index.cells.entry((zone, dens.ordinal())).or_default().push(index.models.len());
            index.models.push(BuildingModel {
                file: format!("buildings/{name}.glb"),
                width: size(width)?,
                depth: size(depth)?,
                height: size(height)?,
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

    /// The model for a `width` (frontage) by `depth` footprint of this zone: among the models
    /// that fit, the largest footprint, then the one closest to the footprint's proportions;
    /// models of that same footprint are told apart by `key`.
    pub fn select(
        &self,
        zone: ZoneKind,
        density: Density,
        width: f32,
        depth: f32,
        key: u64,
    ) -> Option<usize> {
        let candidates = self.cells.get(&(zone, density.ordinal()))?;
        let fits = |&&index: &&usize| {
            let model = &self.models[index];
            model.width <= width + FIT_EPSILON_M && model.depth <= depth + FIT_EPSILON_M
        };
        let proportion = (width / depth).ln();
        let rank = |model: &BuildingModel| {
            (
                model.width * model.depth,
                -((model.width / model.depth).ln() - proportion).abs(),
            )
        };
        let best = candidates
            .iter()
            .filter(fits)
            .map(|&index| &self.models[index])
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
        Some(same[(mix(key) % same.len() as u64) as usize])
    }
}

/// Where and how to draw a model for a building.
#[derive(Debug, Clone, Copy)]
pub struct Placement {
    pub model: usize,
    pub pos: Vec3,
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
    let across = if street_side.dot(outward) < 0.0 { -across } else { across };
    Some(across.z0())
}

/// A building's model. A lot the simulation reserves as a plain rectangle takes the model of
/// the largest footprint that fits it, facing the street like the services do. A grown, profiled
/// site takes the model that fits the ground its shell was graded for: the lot is larger, and
/// the shell, door and walkway stay the simulation's.
pub fn placement(models: &BuildingModels, building: &Building) -> Option<Placement> {
    let key = building.id.data().as_ffi();
    if let Some(site) = building.development() {
        let fit = site.frozen_shell.as_ref()?.fit();
        let ground = fit.footprint();
        let [width, depth] = ground.axis().map(Vec2::mag);
        let model = models.select(site.zone.kind, site.zone.density, width, depth, key)?;
        let abandoned = matches!(
            site.site,
            simulation::map::GrowableSiteState::Abandoned { .. }
        );
        let tint = if abandoned {
            LinearColor::new(ABANDONED_TINT, ABANDONED_TINT, ABANDONED_TINT, 1.0)
        } else {
            LinearColor::WHITE
        };
        return Some(Placement {
            model,
            pos: ground.center().z(fit.base_z()),
            dir: dir_towards(&ground, fit.door().xy())?,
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
    let [width, depth] = building.obb.axis().map(Vec2::mag);
    let model = models.select(zone, density, width, depth, key)?;
    Some(Placement {
        model,
        pos: building.obb.center().z(building.height),
        dir: instance_dir(&building.obb)?,
        tint: LinearColor::WHITE,
        keeps_ground: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::vec2;

    const FIXTURE: &str = "\
# name\tzone\tdensity\twidth_m\tdepth_m\theight_m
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

    fn fixture() -> BuildingModels {
        BuildingModels::parse(FIXTURE).unwrap()
    }

    fn pick(models: &BuildingModels, w: f32, d: f32, key: u64) -> Option<&str> {
        models
            .select(ZoneKind::Residential, Density::Low, w, d, key)
            .map(|index| models.model(index).file.as_str())
    }

    #[test]
    fn the_repository_manifest_indexes_every_model_file() {
        let models = BuildingModels::parse(MANIFEST).unwrap();
        // 164 generated and 25 hand-made models.
        assert_eq!(models.models().len(), 189);
        let assets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/models");
        for model in models.models() {
            assert!(assets.join(&model.file).is_file(), "{}", model.file);
        }
    }

    #[test]
    fn a_malformed_manifest_names_the_line() {
        for (text, error) in [
            ("a\tresidential\tlow\t1\t1", "line 1: expected 6 fields"),
            ("\na\tgarden\tlow\t1\t1\t1", "line 2: unknown zone"),
            ("a\toffice\tdense\t1\t1\t1", "line 1: unknown density"),
            ("a\toffice\thigh\t0\t1\t1", "line 1: size is not a positive number"),
            ("a\toffice\thigh\tx\t1\t1", "line 1: size is not a positive number"),
        ] {
            assert_eq!(BuildingModels::parse(text).unwrap_err(), error);
        }
    }

    #[test]
    fn the_largest_footprint_that_fits_wins() {
        let models = fixture();
        assert_eq!(pick(&models, 17.0, 17.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 12.0, 12.0, 0), Some("buildings/low_12.glb"));
        assert_eq!(pick(&models, 100.0, 100.0, 0).map(|f| f.contains("low_20")), Some(true));
        // A hair under the footprint is the same lot, a visible amount is not.
        assert_eq!(pick(&models, 15.995, 16.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 15.9, 16.0, 0), Some("buildings/low_12.glb"));
    }

    #[test]
    fn a_footprint_never_exceeds_the_lot_in_either_axis() {
        let models = fixture();
        // 16x24 has the larger area than 16x16 but the lot is only 20 deep.
        assert_eq!(pick(&models, 16.0, 20.0, 0), Some("buildings/low_16.glb"));
        assert_eq!(pick(&models, 16.0, 24.0, 0), Some("buildings/low_16x24.glb"));
        assert_eq!(pick(&models, 24.0, 16.0, 0), Some("buildings/low_24x16.glb"));
        assert_eq!(pick(&models, 11.9, 40.0, 0), None);
        assert_eq!(pick(&models, 40.0, 11.9, 0), None);
    }

    #[test]
    fn equal_areas_prefer_the_lot_proportions() {
        let models = BuildingModels::parse(
            "wide\tresidential\tlow\t24\t16\t10\ntall\tresidential\tlow\t16\t24\t10\n",
        )
        .unwrap();
        // Same area: the footprint closer to the lot's proportions wins, whatever the order.
        assert_eq!(pick(&models, 30.0, 26.0, 0), Some("buildings/wide.glb"));
        assert_eq!(pick(&models, 26.0, 30.0, 0), Some("buildings/tall.glb"));
        assert_eq!(pick(&models, 24.0, 24.0, 0).is_some(), true);
    }

    #[test]
    fn zone_and_density_select_the_set() {
        let models = fixture();
        let office = |zone, density| models.select(zone, density, 50.0, 50.0, 0);
        assert!(office(ZoneKind::Office, Density::High).is_some());
        assert!(office(ZoneKind::Office, Density::Low).is_none());
        assert!(office(ZoneKind::Industrial, Density::Low).is_none());
        assert_eq!(
            models.model(office(ZoneKind::Commercial, Density::Low).unwrap()).file,
            "buildings/shop.glb"
        );
        assert!(models
            .select(ZoneKind::Office, Density::High, 29.9, 30.0, 0)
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
            ["buildings/low_20_a.glb", "buildings/low_20_b.glb", "buildings/low_20_c.glb"]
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
                models.select(ZoneKind::Residential, Density::Low, 16.0, 16.0, id << 32 | 1)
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
            assert_eq!(placed.dir, instance_dir(&house.obb).unwrap());
            assert!(!placed.keeps_ground);
            assert_eq!(<[f32; 4]>::from(placed.tint), [1.0; 4]);
            // The choice belongs to the building: asking again, or after a reload, agrees.
            assert_eq!(placement(models, house).unwrap().model, placed.model);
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
    fn profiled(zone: ZoneKind, density: Density, site: simulation::map::GrowableSiteState) -> Building {
        use common::saveload::{Bincode, Encoder};
        use geom::vec3;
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
        let door = vec3(12.0, 50.0, 3.0);
        // `FrozenGrowableShell`, field by field, as the save format has it.
        let shell = Bincode::encode(&(
            0u32,
            ground,
            ground,
            3.0f32,
            door,
            [door; 4],
            door,
            GrowableMassingStyle::House,
            Vec::<f32>::new(),
        ))
        .unwrap();
        let development = GrowableDevelopment {
            zone: ZoneCell { kind: zone, density },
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
                3.0f32,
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
        // 18 x 18 m of ground: not the 20 m lot the parcel reserves.
        assert_eq!((model.width, model.depth), (16.0, 16.0));
        assert!(placed.keeps_ground);
        assert_eq!(placed.pos, vec2(21.0, 50.0).z(3.0));
        // The street (and the door) is on the -X side: -Y turns to -X.
        let street_side = Vec2::new(0.0, -1.0).rotated_by(placed.dir.xy());
        assert!(street_side.distance(-Vec2::X) < 1e-4, "{street_side:?}");
        assert_eq!(<[f32; 4]>::from(placed.tint), [1.0; 4]);

        // Abandonment darkens the model the way it darkens the shell.
        let abandoned = GrowableSiteState::Abandoned { since_elapsed_tick: 9 };
        let dark = placement(models, &profiled(ZoneKind::Residential, Density::Low, abandoned))
            .unwrap();
        assert_eq!(dark.model, placed.model);
        assert!(dark.tint.r < 0.4 && dark.tint.r == dark.tint.g && dark.tint.g == dark.tint.b);

        // Towers have no model that fits 18 x 18 m: the simulation's massing is drawn.
        let tower = profiled(ZoneKind::Residential, Density::High, site);
        assert!(placement(models, &tower).is_none());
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
        assert!(stem(file("industrial-l1", 20.0)).unwrap().starts_with("industrial_low"));
        assert!(stem(file("commercial-l1", 20.0)).unwrap().starts_with("commercial_low"));
        assert!(stem(file("office-l1", 20.0)).unwrap().starts_with("office_low"));
        assert!(stem(file("industrial-medium-l1", 20.0)).unwrap().starts_with("industrial_medium"));
        // Nothing fits a lot smaller than the smallest model of the zone.
        assert!(file("industrial-l1", 10.0).is_none());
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
    fn a_degenerate_footprint_has_no_direction() {
        assert!(dir_towards(&OBB::new(Vec2::ZERO, Vec2::X, 20.0, 0.0), Vec2::Y).is_none());
    }
}
