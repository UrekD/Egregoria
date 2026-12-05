use prototypes::{GoodsCompanyPrototype, RenderAsset};
use std::borrow::Cow;

/// Service prototype name -> model under `assets/models`.
///
/// The prototype `asset` strings are part of the registry fingerprint that
/// saves are checked against, so switching a service from its sprite to a mesh
/// is done here, on the render side. Adding a model is one line.
const SERVICE_MESHES: &[(&str, &str)] = &[
    ("fire-station", "fire_station.glb"),
    ("police-station", "police_station.glb"),
];

/// Model convention (Blender pipeline): +X runs along the frontage, the street/door side is -Y.
/// Placement hands the instance `obb.axis()[0]` as its +X (the lot's frontage, with the lot's
/// depth pointing away from the road), which turns -Y towards the road. No extra rotation.
///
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

#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec2, Vec2, OBB};
    use prototypes::GoodsCompanyID;

    fn asset(name: &str) -> RenderAsset {
        scenarios::ensure_repo_root_cwd();
        crate::init::init();
        render_asset(GoodsCompanyID::new(name).prototype()).into_owned()
    }

    #[test]
    fn fire_and_police_stations_render_as_their_models() {
        for (name, file) in [
            ("fire-station", "fire_station.glb"),
            ("police-station", "police_station.glb"),
        ] {
            assert_eq!(asset(name), RenderAsset::Mesh { path: file.into() });
        }
    }

    #[test]
    fn other_services_keep_their_sprites() {
        for name in ["clinic", "school", "garbage-depot", "park", "water-pump"] {
            assert!(asset(name).is_sprite(), "{name}");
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
        asset("clinic");
        for (name, _) in SERVICE_MESHES {
            assert!(
                GoodsCompanyID::new(name).prototype().asset.is_sprite(),
                "{name}"
            );
        }
    }

    #[test]
    fn model_street_side_faces_the_road_for_snapped_lots() {
        // `snap_to_road` builds the lot as `OBB::new(center, outward, w, h)`; the model is
        // instanced with +X along `axis()[0]` (see `map_mesh`).
        for outward in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y, vec2(0.6, 0.8)] {
            let lot = OBB::new(vec2(100.0, 50.0), outward, 20.0, 20.0);
            let instance_dir = lot.axis()[0].normalize();
            let street_side = vec2(0.0, -1.0).rotated_by(instance_dir);
            assert!(
                street_side.distance(-outward) < 1e-4,
                "{outward:?}: -Y maps to {street_side:?}"
            );
        }
    }
}
