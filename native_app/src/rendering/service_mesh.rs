use geom::{Vec3, OBB};
use prototypes::{GoodsCompanyPrototype, RenderAsset};
use std::borrow::Cow;
use std::collections::HashMap;
use std::path::Path;
use std::sync::{Mutex, OnceLock};

// Service prototype name -> model under `assets/models`.
//
// The prototype `asset` strings are part of the registry fingerprint that
// saves are checked against, so switching a service from its sprite to a mesh
// is done here, on the render side. Adding a model is one line. A table entry
// overrides whatever asset the prototype (or a mod) declares for that name.
const SERVICE_MESHES: &[(&str, &str)] = &[
    ("fire-station", "fire_station.glb"),
    ("police-station", "police_station.glb"),
    ("clinic", "clinic.glb"),
    ("school", "school.glb"),
    ("garbage-depot", "garbage_depot.glb"),
    ("park", "park.glb"),
    ("water-pump", "water_pump.glb"),
    ("sewage-outlet", "sewage_outlet.glb"),
];

/// What to draw for a company prototype: its own asset unless a model is registered for it.
pub fn render_asset(descr: &GoodsCompanyPrototype) -> Cow<'_, RenderAsset> {
    let name = descr.base.base.name.as_str();
    match SERVICE_MESHES.iter().find(|(service, _)| *service == name) {
        Some((_, file)) => Cow::Owned(RenderAsset::Mesh {
            path: (*file).into(),
        }),
        None => Cow::Borrowed(&descr.asset),
    }
}

/// The direction a building model's +X axis is turned to.
///
/// Model convention (Blender pipeline): +X runs along the frontage, the street/door side is -Y.
/// `obb.axis()[0]` is the lot's frontage, with the lot's depth pointing away from the road, which
/// turns -Y towards the road. No extra rotation. Instancing, picking and the placement ghost all
/// use this one function.
pub fn instance_dir(obb: &OBB) -> Option<Vec3> {
    Some(obb.axis()[0].try_normalize()?.z0())
}

/// How far a mesh sits from its lot centre so a model smaller than its lot hugs the lot's
/// road-side edge instead of floating in the middle of the site: the model's -Y (street) side
/// then lands on the lot edge nearest the road. `model_depth` is the mesh's extent along its
/// local Y; a model at least as deep as the lot keeps the lot centre (an overhang would hang off
/// the back otherwise). The lot's depth axis (`axis()[1]`) points away from the road, so the
/// offset is never larger than half the slack. Instancing, picking and the placement ghost all
/// offset by this one function, so they stay aligned.
pub fn frontage_offset(obb: &OBB, model_depth: f32) -> Vec3 {
    let depth = obb.axis()[1];
    let Some(normal) = depth.try_normalize() else {
        return Vec3::ZERO;
    };
    let shift = ((model_depth - depth.mag()) * 0.5).min(0.0);
    normal.z0() * shift
}

/// The mesh's local-Y extent, parsed once per process and cached: the placement ghost redraws
/// every frame and GLB parsing is far too slow for that. The renderer and the picker read the
/// same extent from the meshes they already hold.
pub fn model_depth(assets: &Path, file: &str) -> Option<f32> {
    static CACHE: OnceLock<Mutex<HashMap<String, Option<f32>>>> = OnceLock::new();
    let mut cache = CACHE
        .get_or_init(|| Mutex::new(HashMap::default()))
        .lock()
        .ok()?;
    if let Some(depth) = cache.get(file) {
        return *depth;
    }
    let depth = crate::gui::selectable::PickMesh::load(assets, Path::new(file))
        .map(|mesh| mesh.bounds.ur.y - mesh.bounds.ll.y);
    cache.insert(file.to_string(), depth);
    depth
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec2, Vec2};
    use prototypes::GoodsCompanyID;

    fn init_prototypes() {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
    }

    fn asset(name: &str) -> RenderAsset {
        init_prototypes();
        render_asset(GoodsCompanyID::new(name).prototype()).into_owned()
    }

    #[test]
    fn all_services_render_as_their_models() {
        for (name, file) in [
            ("fire-station", "fire_station.glb"),
            ("police-station", "police_station.glb"),
            ("clinic", "clinic.glb"),
            ("school", "school.glb"),
            ("garbage-depot", "garbage_depot.glb"),
            ("park", "park.glb"),
            ("water-pump", "water_pump.glb"),
            ("sewage-outlet", "sewage_outlet.glb"),
        ] {
            assert_eq!(asset(name), RenderAsset::Mesh { path: file.into() });
        }
    }

    #[test]
    fn every_table_name_is_a_goods_company_prototype() {
        init_prototypes();
        for (name, _) in SERVICE_MESHES {
            assert!(
                prototypes::try_prototype(GoodsCompanyID::new(name)).is_some(),
                "{name} is not a prototype, the sprite would be used silently"
            );
        }
    }

    #[test]
    fn registered_models_exist() {
        let models = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../assets/models");
        for (name, file) in SERVICE_MESHES {
            assert!(models.join(file).is_file(), "{name}: {file}");
        }
    }

    #[test]
    fn modelled_services_keep_their_prototype_sprites() {
        // Changing the prototype asset changes the registry fingerprint and
        // locks out existing saves, so the model is only a render-side mapping.
        init_prototypes();
        for (name, _) in SERVICE_MESHES {
            assert!(
                GoodsCompanyID::new(name).prototype().asset.is_sprite(),
                "{name}"
            );
        }
    }

    #[test]
    fn model_street_side_faces_the_road_for_snapped_lots() {
        // `snap_to_road` builds the lot as `OBB::new(center, outward, w, h)`.
        for outward in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y, vec2(0.6, 0.8)] {
            let lot = OBB::new(vec2(100.0, 50.0), outward, 20.0, 20.0);
            let street_side = vec2(0.0, -1.0).rotated_by(instance_dir(&lot).unwrap().xy());
            assert!(
                street_side.distance(-outward) < 1e-4,
                "{outward:?}: -Y maps to {street_side:?}"
            );
        }
    }

    #[test]
    fn degenerate_lot_has_no_instance_dir() {
        assert!(instance_dir(&OBB::new(Vec2::ZERO, Vec2::X, 20.0, 0.0)).is_none());
    }

    #[test]
    fn frontage_offset_hugs_the_road_side_edge() {
        // A snapped lot's depth axis points away from the road. An 80 m mesh on a 165 m site
        // (the coal plant) shifts 42.5 m towards the road, whatever way the lot faces.
        for outward in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y, vec2(0.6, 0.8)] {
            let lot = OBB::new(vec2(100.0, 50.0), outward, 165.0, 165.0);
            let offset = frontage_offset(&lot, 80.0);
            assert!(
                (offset.xy().mag() - 42.5).abs() < 1e-3 && offset.xy().dot(-outward) > 0.0,
                "{outward:?}: {offset:?}"
            );
            // Models at least as deep as the lot keep the lot centre.
            assert_eq!(frontage_offset(&lot, 165.0).xy(), Vec2::ZERO);
            assert_eq!(frontage_offset(&lot, 200.0).xy(), Vec2::ZERO);
        }
        // A degenerate lot has no depth axis: no offset.
        assert_eq!(
            frontage_offset(&OBB::new(Vec2::ZERO, Vec2::X, 0.0, 20.0), 80.0).xy(),
            Vec2::ZERO
        );
    }
}
