use crate::meshbuild::MeshBuilder;
use crate::{
    GfxContext, IndexType, Material, MaterialID, Mesh, MeshVertex, MetallicRoughness, Texture,
    TextureBuilder,
};
use geom::{Color, LinearColor, Matrix4, Quaternion, Vec2, Vec3, AABB3};
use gltf::buffer::Source;
use gltf::image::{Data, Format};
use gltf::json::texture::{MagFilter, MinFilter};
use gltf::texture::WrappingMode;
use gltf::{Document, Node, Scene};
use image::{DynamicImage, ImageBuffer};
use std::collections::hash_map::Entry;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;
use wgpu::{AddressMode, FilterMode};

#[derive(Clone, Debug)]
pub enum ImageLoadError {
    InvalidFormat(Format),
    InvalidData,
    ImageNotFound,
}

pub fn load_image(
    gfx: &GfxContext,
    matname: Option<&str>,
    tex: &gltf::Texture,
    images: &[Data],
    srgb: bool,
) -> Result<Arc<Texture>, ImageLoadError> {
    let idx = tex.source().index();
    if idx > images.len() {
        return Err(ImageLoadError::ImageNotFound);
    }
    let data = images[tex.source().index()].clone();

    let sampl = tex.sampler();

    let hash = common::hash_u64((
        &data.pixels,
        data.width,
        data.height,
        sampl.min_filter().map(|x| x.as_gl_enum()),
        sampl.mag_filter().map(|x| x.as_gl_enum()),
        sampl.wrap_s().as_gl_enum(),
        sampl.wrap_t().as_gl_enum(),
    ));

    let mut cache = gfx.texture_cache_bytes.lock().unwrap();

    let ent = cache.entry(hash);

    let ent = match ent {
        Entry::Occupied(ent) => {
            return Ok(ent.get().clone());
        }
        Entry::Vacant(v) => v,
    };

    let w = data.width;
    let h = data.height;
    let d = data.pixels;
    let img = match data.format {
        Format::R8 => DynamicImage::ImageLuma8(
            ImageBuffer::from_raw(w, h, d).ok_or(ImageLoadError::InvalidData)?,
        ),
        Format::R8G8 => DynamicImage::ImageLumaA8(
            ImageBuffer::from_raw(w, h, d).ok_or(ImageLoadError::InvalidData)?,
        ),
        Format::R8G8B8 => DynamicImage::ImageRgb8(
            ImageBuffer::from_raw(w, h, d).ok_or(ImageLoadError::InvalidData)?,
        ),
        Format::R8G8B8A8 => DynamicImage::ImageRgba8(
            ImageBuffer::from_raw(w, h, d).ok_or(ImageLoadError::InvalidData)?,
        ),
        f => {
            return Err(ImageLoadError::InvalidFormat(f));
        }
    };

    let (min, mipmap) = sampl
        .min_filter()
        .map(|x| {
            use MinFilter::*;
            match x {
                Nearest | NearestMipmapLinear => (FilterMode::Nearest, FilterMode::Linear),
                Linear | LinearMipmapLinear => (FilterMode::Linear, FilterMode::Linear),
                NearestMipmapNearest => (FilterMode::Nearest, FilterMode::Nearest),
                LinearMipmapNearest => (FilterMode::Linear, FilterMode::Nearest),
            }
        })
        .unwrap_or_default();

    let mag = sampl
        .mag_filter()
        .map(|x| {
            use MagFilter::*;
            match x {
                Nearest => FilterMode::Nearest,
                Linear => FilterMode::Linear,
            }
        })
        .unwrap_or_default();

    let wrap_s = match sampl.wrap_s() {
        WrappingMode::ClampToEdge => AddressMode::ClampToEdge,
        WrappingMode::MirroredRepeat => AddressMode::MirrorRepeat,
        WrappingMode::Repeat => AddressMode::Repeat,
    };

    let wrap_t = match sampl.wrap_t() {
        WrappingMode::ClampToEdge => AddressMode::ClampToEdge,
        WrappingMode::MirroredRepeat => AddressMode::MirrorRepeat,
        WrappingMode::Repeat => AddressMode::Repeat,
    };

    let sampler = wgpu::SamplerDescriptor {
        label: Some("mesh sampler"),
        address_mode_u: wrap_s,
        address_mode_v: wrap_t,
        address_mode_w: Default::default(),
        mag_filter: mag,
        min_filter: min,
        mipmap_filter: mipmap,
        ..Default::default()
    };

    let tex = Arc::new(
        TextureBuilder::from_img(img)
            .with_label(tex.name().or(matname).unwrap_or("mesh texture"))
            .with_sampler(sampler)
            .with_mipmaps(&gfx.mipmap_gen)
            .with_srgb(srgb)
            .build(&gfx.device, &gfx.queue),
    );

    Ok(ent.insert(tex).clone())
}

fn load_materials(
    gfx: &mut GfxContext,
    doc: &Document,
    images: &[Data],
) -> Result<(Vec<MaterialID>, bool), LoadMeshError> {
    let mut v = Vec::with_capacity(doc.materials().len());
    let mut needs_tangents = false;
    for gltfmat in doc.materials() {
        let pbr_mr = gltfmat.pbr_metallic_roughness();

        let metallic_v = pbr_mr.metallic_factor();
        let roughness_v = pbr_mr.roughness_factor();

        let mut metallic_roughness = MetallicRoughness {
            metallic: metallic_v,
            roughness: roughness_v,
            tex: None,
        };

        if let Some(metallic_roughness_tex) = pbr_mr.metallic_roughness_texture() {
            metallic_roughness.tex = Some(load_image(
                gfx,
                gltfmat.name(),
                &metallic_roughness_tex.texture(),
                images,
                false,
            )?);
        }

        let mut normal = None;
        if let Some(normal_tex) = gltfmat.normal_texture() {
            normal = Some(load_image(
                gfx,
                gltfmat.name(),
                &normal_tex.texture(),
                images,
                false,
            )?);
            needs_tangents = true;
        }

        let albedo;
        if let Some(albedo_tex) = pbr_mr.base_color_texture() {
            albedo = load_image(gfx, gltfmat.name(), &albedo_tex.texture(), images, true)?;
        } else {
            let v: LinearColor = LinearColor::from(pbr_mr.base_color_factor());
            let srgb: Color = v.into();
            albedo = Arc::new(
                TextureBuilder::from_img(DynamicImage::ImageRgba8(image::RgbaImage::from_pixel(
                    1,
                    1,
                    image::Rgba::<u8>::from([
                        (srgb.r * 255.0).round() as u8,
                        (srgb.g * 255.0).round() as u8,
                        (srgb.b * 255.0).round() as u8,
                        (srgb.a * 255.0).round() as u8,
                    ]),
                )))
                .with_srgb(true)
                .with_label(&format!("{}: albedo 1x1", gltfmat.name().unwrap_or("mat")))
                .with_sampler(Texture::nearest_sampler())
                .build(&gfx.device, &gfx.queue),
            );
        }
        let transparent = albedo.transparent;
        let mut gfxmat = Material::new(gfx, &albedo, metallic_roughness, normal.as_deref());
        gfxmat.transparent = transparent;
        let matid = gfx.register_material(gfxmat);
        v.push(matid)
    }
    debug_assert_eq!(v.len(), doc.materials().len());
    Ok((v, needs_tangents))
}

#[derive(Clone, Debug)]
pub enum LoadMeshError {
    GltfLoadError(Arc<gltf::Error>),
    /// Mesh doesn't have a material
    NoMaterial,
    NoIndices,
    NoVertices,
    InvalidImage(ImageLoadError),
    NoDefaultScene,
}

impl From<ImageLoadError> for LoadMeshError {
    fn from(value: ImageLoadError) -> Self {
        LoadMeshError::InvalidImage(value)
    }
}

#[derive(Clone)]
pub struct CPUMesh {
    pub n_textures: usize,
    pub n_triangles: usize,
    pub gltf_doc: Document,
    pub gltf_data: Vec<gltf::buffer::Data>,
    pub asset_path: PathBuf,
}

pub fn glb_buffer_id(document: &Document) -> usize {
    document
        .buffers()
        .enumerate()
        .find(|(_, b)| matches!(b.source(), Source::Bin))
        .unwrap()
        .0
}

fn mat_rot(node: &Node) -> (Matrix4, Quaternion) {
    let transform = node.transform();
    let rot_qat = Quaternion::from(transform.clone().decomposed().1);
    let transform_mat = Matrix4::from(transform.matrix());
    (transform_mat, rot_qat)
}

/// The `MSFT_screencoverage` array of the node's extras, where the MSFT_lod spec puts it.
fn extras_screencoverage(node: &Node) -> Option<gltf::json::Value> {
    let extras = node.extras().as_ref()?;
    let mut extras: gltf::json::Value = gltf::json::deserialize::from_str(extras.get()).ok()?;
    Some(extras.get_mut("MSFT_screencoverage")?.take())
}

/// Returns a list of nodes, their LOD level, screen coverage and their global transforms
pub fn find_nodes<'a>(
    scene: &'a Scene,
    getnode: impl Fn(usize) -> Node<'a>,
) -> Vec<(Node<'a>, usize, f64, Matrix4, Quaternion)> {
    let mut result = Vec::new();
    for node in scene.nodes() {
        let (mat, rot) = mat_rot(&node);
        result.push((node, 0, 0.0, mat, rot));
    }
    let mut traversed = 0;
    while traversed < result.len() {
        let (node, lod_level, _, parent_mat, parent_rot) = result[traversed].clone();
        if lod_level > 0 {
            traversed += 1;
            continue;
        }

        if let Some(v) = node.extension_value("MSFT_lod") {
            let coverage = v
                .get("screencoverage")
                .cloned()
                .or_else(|| extras_screencoverage(&node))
                .and_then(|v| {
                    v.as_array()
                        .map(|a| a.iter().filter_map(|v| v.as_f64()).collect::<Vec<_>>())
                });

            if let Some(coverage) = coverage {
                let mut coverage_iter = coverage.into_iter();

                if let Some(arr) = v.get("ids").and_then(|ids| ids.as_array()) {
                    result[traversed].2 = coverage_iter.next().unwrap();

                    for ((lod_level, v), coverage) in arr.iter().enumerate().zip(coverage_iter) {
                        if let Some(id) = v.as_u64() {
                            let node = getnode(id as usize);
                            result.push((node, 1 + lod_level, coverage, parent_mat, parent_rot));
                        }
                    }
                }
            }
        }

        result.extend(node.children().map(|node| {
            let (mat, rot) = mat_rot(&node);
            (node, 0, 0.0, parent_mat * mat, parent_rot * rot)
        }));

        traversed += 1;
    }

    result
}

pub fn load_mesh(gfx: &mut GfxContext, asset_name: &Path) -> Result<Mesh, LoadMeshError> {
    load_mesh_with_properties(gfx, asset_name, false).map(|x| x.0)
}

pub fn load_mesh_with_properties(
    gfx: &mut GfxContext,
    asset_name: &Path,
    force_base_model: bool,
) -> Result<(Mesh, CPUMesh), LoadMeshError> {
    load_mesh_impl(gfx, asset_name, force_base_model, 1.0)
}

pub fn load_scaled_mesh(
    gfx: &mut GfxContext,
    asset_name: &Path,
    scale: f32,
) -> Result<Mesh, LoadMeshError> {
    load_mesh_impl(gfx, asset_name, false, scale).map(|(mesh, _)| mesh)
}

/// Read the model's scene and geometry buffers without decoding textures.
pub fn load_mesh_geometry(
    assets: &Path,
    asset_name: &Path,
) -> Result<(Document, Vec<gltf::buffer::Data>), LoadMeshError> {
    let path = mesh_asset_path(assets, asset_name, false);
    let load_error = |err| LoadMeshError::GltfLoadError(Arc::new(err));
    let gltf::Gltf { document, blob } = gltf::Gltf::open(&path).map_err(load_error)?;
    let data = gltf::import_buffers(&document, path.parent(), blob).map_err(load_error)?;
    Ok((document, data))
}

fn mesh_asset_path(assets: &Path, asset_name: &Path, force_base_model: bool) -> PathBuf {
    let optimized = assets.join("models_opt").join(asset_name);
    if !force_base_model && optimized.exists() {
        optimized
    } else {
        assets.join("models").join(asset_name)
    }
}

/// The path of the `level`th LOD of the model at `path`: `bus.glb` -> `bus_LOD1.glb`.
fn lod_sibling_path(path: &Path, level: usize) -> PathBuf {
    let stem = path.file_stem().unwrap_or_default().to_string_lossy();
    path.with_file_name(format!("{stem}_LOD{level}.glb"))
}

/// Adds the default scene of `doc` to `meshb`. `lod` puts all of it in that LOD, instead of
/// the LODs the scene's MSFT_lod nodes declare.
fn add_scene(
    meshb: &mut MeshBuilder<false>,
    doc: &Document,
    data: &[gltf::buffer::Data],
    mats: &[MaterialID],
    scale: f32,
    lod: Option<usize>,
) -> Result<(), LoadMeshError> {
    let scene = doc.default_scene().ok_or(LoadMeshError::NoDefaultScene)?;
    let getnode = |id| doc.nodes().nth(id).unwrap();

    for (node, lod_id, coverage, transform_mat, rot_qat) in find_nodes(&scene, getnode) {
        let mesh = unwrap_cont!(node.mesh());
        let mut primitives = mesh.primitives().collect::<Vec<_>>();
        primitives.sort_unstable_by_key(|x| x.material().index());

        meshb.set_lod(lod.unwrap_or(lod_id), coverage);

        for primitive in primitives {
            let bbox = primitive.bounding_box();

            let reader = primitive.reader(|b| Some(&data.get(b.index())?.0[..b.length()]));
            let matid = primitive
                .material()
                .index()
                .ok_or(LoadMeshError::NoMaterial)?;

            let positions = unwrap_cont!(reader.read_positions()).map(Vec3::from);
            let normals = unwrap_cont!(reader.read_normals()).map(Vec3::from);
            let uv = unwrap_cont!(reader.read_tex_coords(0))
                .into_f32()
                .map(Vec2::from);
            let read_indices: Vec<u32> = unwrap_cont!(reader.read_indices()).into_u32().collect();
            let raw = positions.zip(normals).zip(uv).map(|((p, n), uv)| {
                let pos = transform_mat * p.w(1.0);
                let pos = (pos.xyz() / pos.w) * scale;
                (pos, rot_qat * n, uv)
            });

            meshb.extend_with(Some(mats[matid]), |vertices, add_idx| {
                for (pos, normal, uv) in raw {
                    vertices.push(MeshVertex {
                        position: pos.into(),
                        normal,
                        uv: uv.into(),
                        color: [1.0, 1.0, 1.0, 1.0],
                        tangent: [0.0; 4],
                    })
                }
                for idx in read_indices {
                    add_idx(idx as IndexType);
                }
            });
            meshb.set_bounds(AABB3 {
                ll: Vec3::from(bbox.min) * scale,
                ur: Vec3::from(bbox.max) * scale,
            });
        }
    }

    Ok(())
}

fn load_mesh_impl(
    gfx: &mut GfxContext,
    asset_name: &Path,
    force_base_model: bool,
    scale: f32,
) -> Result<(Mesh, CPUMesh), LoadMeshError> {
    let path = mesh_asset_path(Path::new("assets"), asset_name, force_base_model);

    let t = Instant::now();

    let (doc, data, images) =
        gltf::import(&path).map_err(|e| LoadMeshError::GltfLoadError(Arc::new(e)))?;

    let exts = doc
        .extensions_used()
        .filter(|x| !matches!(x, &"MSFT_lod"))
        .fold(String::new(), |a, b| a + ", " + b);
    if !exts.is_empty() {
        log::warn!("extension not supported: {}", exts)
    }

    let (mats, mut needs_tangents) = load_materials(gfx, &doc, &images)?;

    let mut meshb = MeshBuilder::<false>::new_without_mat();

    add_scene(&mut meshb, &doc, &data, &mats, scale, None)?;

    // Models without MSFT_lod may ship their LODs as `<name>_LOD1.glb`, `<name>_LOD2.glb`...
    // next to them (the Blender pipeline's output).
    if meshb.lods().len() == 1 {
        for level in 1.. {
            let sibling = lod_sibling_path(&path, level);
            if !sibling.is_file() {
                break;
            }
            let (lod_doc, lod_data, lod_images) =
                gltf::import(&sibling).map_err(|e| LoadMeshError::GltfLoadError(Arc::new(e)))?;
            let (lod_mats, lod_tangents) = load_materials(gfx, &lod_doc, &lod_images)?;
            needs_tangents |= lod_tangents;
            add_scene(
                &mut meshb,
                &lod_doc,
                &lod_data,
                &lod_mats,
                scale,
                Some(level),
            )?;
            if meshb.lods().len() <= level {
                log::warn!("{sibling:?} has no geometry");
                break;
            }
        }
    }

    let props = CPUMesh {
        n_textures: images.len(),
        n_triangles: meshb.lods()[0].n_indices / 3,
        gltf_doc: doc,
        gltf_data: data,
        asset_path: path,
    };

    if needs_tangents {
        meshb.compute_tangents();
    }
    let m = meshb.build(gfx).ok_or(LoadMeshError::NoVertices)?;

    log::info!(
        "loaded mesh {:?} in {}ms{}",
        &props.asset_path,
        1000.0 * t.elapsed().as_secs_f32(),
        if needs_tangents { " (tangents)" } else { "" }
    );

    Ok((m, props))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lod_files_sit_next_to_the_model() {
        let path = Path::new("assets/models/delivery_van.glb");
        assert_eq!(
            lod_sibling_path(path, 1),
            Path::new("assets/models/delivery_van_LOD1.glb")
        );
        assert_eq!(
            lod_sibling_path(path, 2),
            Path::new("assets/models/delivery_van_LOD2.glb")
        );
    }

    /// (lod level, screen coverage, triangles) of every LOD of a model, as the loader sees it.
    fn lods_of(model: &str) -> Vec<(usize, f64, usize)> {
        let assets = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets"));
        let (doc, _) = load_mesh_geometry(assets, Path::new(model)).unwrap();
        let scene = doc.default_scene().unwrap();
        let mut lods: Vec<_> = find_nodes(&scene, |id| doc.nodes().nth(id).unwrap())
            .into_iter()
            .filter_map(|(node, level, coverage, _, _)| {
                let triangles = node
                    .mesh()?
                    .primitives()
                    .filter_map(|primitive| primitive.indices().map(|accessor| accessor.count()))
                    .sum::<usize>()
                    / 3;
                Some((level, coverage, triangles))
            })
            .collect();
        lods.sort_by_key(|lod| lod.0);
        lods
    }

    #[test]
    fn generated_services_load_their_embedded_lods() {
        for model in [
            "fire_station.glb",
            "police_station.glb",
            "clinic.glb",
            "school.glb",
            "garbage_depot.glb",
            "water_pump.glb",
            "park.glb",
            "sewage_outlet.glb",
            "bus.glb",
            "fire_truck.glb",
            "delivery_van.glb",
        ] {
            let lods = lods_of(model);
            let levels: Vec<_> = lods.iter().map(|lod| lod.0).collect();
            assert_eq!(levels, [0, 1, 2], "{model}");
            let coverage: Vec<_> = lods.iter().map(|lod| lod.1).collect();
            assert_eq!(coverage, [0.25, 0.06, 0.0], "{model}");
            assert!(
                lods[0].2 > lods[1].2 && lods[1].2 > lods[2].2,
                "{model}: {lods:?}"
            );
        }
    }

    #[test]
    fn models_without_lods_have_one() {
        let lods = lods_of("simple_car.glb");
        assert_eq!(lods.iter().map(|lod| lod.0).collect::<Vec<_>>(), [0]);
    }
}
