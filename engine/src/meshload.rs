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

impl CPUMesh {
    /// A conservative model-space box for the base LOD, including scene node transforms.
    /// The position accessors supply the bounds without reading or triangulating vertices.
    pub fn base_bounds(&self) -> Option<AABB3> {
        let doc = &self.gltf_doc;
        let scene = doc.default_scene()?;
        find_nodes(&scene, |id| doc.nodes().nth(id).unwrap())
            .into_iter()
            .filter(|(_, lod, _, _, _)| *lod == 0)
            .filter_map(|(node, _, _, transform, _)| Some((node.mesh()?, transform)))
            .flat_map(|(mesh, transform)| {
                mesh.primitives().flat_map(move |primitive| {
                    let bounds = primitive.bounding_box();
                    (0..8).map(move |corner| {
                        let [x, y, z] = std::array::from_fn(|axis| {
                            if corner & (1 << axis) == 0 {
                                bounds.min[axis]
                            } else {
                                bounds.max[axis]
                            }
                        });
                        let point = transform * Vec3::new(x, y, z).w(1.0);
                        point.xyz() / point.w
                    })
                })
            })
            .map(|point| AABB3::new(point, point))
            .reduce(AABB3::union)
    }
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

/// A `prop_<kind>_<nn>` empty of a building model: where the renderer instances a prop of that
/// kind, in the model's own frame (Z up, the model's front towards -Y).
#[derive(Clone, Debug, PartialEq)]
pub struct PropAttachment {
    /// The node's name, `prop_<kind>_<nn>`.
    pub name: String,
    /// The `nn` of the name: stable per model, so a prop can be named as (building, index).
    pub index: u32,
    pub kind: String,
    /// The prop may be left out (thinned out, or removed by the player).
    pub optional: bool,
    /// Which prop model draws it where it differs from `kind` (`tree_round`, `tree_pine`).
    pub prop: Option<String>,
    /// Trees: the height to scale the prop to, in meters.
    pub height: Option<f32>,
    /// Fences: the length to scale the segment to, in meters. Log piles and plank stacks: the
    /// length of the pile.
    pub length: Option<f32>,
    pub pos: Vec3,
    /// Rotation about Z, in radians.
    pub yaw: f32,
}

/// A `{"marker": kind}` empty of a model: an entrance, a parking spot, a service point, an effect.
#[derive(Clone, Debug, PartialEq)]
pub struct MarkerAttachment {
    pub name: String,
    pub index: u32,
    /// `entry_ped`, `entry_veh`, `parking`, `service`, `fx_smoke`, `fx_light`.
    pub kind: String,
    /// For a `service` marker: `delivery`, `garbage`, `emergency_exit` or `loading`.
    pub service: Option<String>,
    pub pos: Vec3,
    pub yaw: f32,
}

/// The empty nodes of a model's default scene, in node order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Attachments {
    pub props: Vec<PropAttachment>,
    pub markers: Vec<MarkerAttachment>,
}

/// The `<nn>` a Blender attachment name ends in: `prop_bench_01` -> 1.
fn attachment_index(name: &str) -> Option<u32> {
    name.rsplit('_').next()?.parse().ok()
}

fn node_extras(node: &Node) -> Option<gltf::json::Value> {
    gltf::json::deserialize::from_str(node.extras().as_ref()?.get()).ok()
}

/// The prop and marker empties of the document's default scene. Their pose is global: the
/// translation of the node's world matrix and its rotation about Z. Nodes without a usable
/// extras object or a `_<nn>` suffix are skipped.
pub fn attachments(doc: &Document) -> Attachments {
    let mut found = Attachments::default();
    let Some(scene) = doc.default_scene() else {
        return found;
    };
    for (node, lod, _, transform, rotation) in find_nodes(&scene, |id| doc.nodes().nth(id).unwrap())
    {
        if lod > 0 || node.mesh().is_some() {
            continue;
        }
        let (Some(extras), Some(name)) = (node_extras(&node), node.name()) else {
            continue;
        };
        let Some(index) = attachment_index(name) else {
            continue;
        };
        let pos = transform * Vec3::ZERO.w(1.0);
        let pos = pos.xyz() / pos.w;
        let front = rotation * Vec3::X;
        let yaw = front.y.atan2(front.x);
        let text = |key: &str| extras.get(key)?.as_str().map(str::to_owned);
        let number = |key: &str| extras.get(key)?.as_f64().map(|x| x as f32);
        if let Some(kind) = text("marker") {
            found.markers.push(MarkerAttachment {
                name: name.to_owned(),
                index,
                kind,
                service: text("service"),
                pos,
                yaw,
            });
        } else if let Some(kind) = text("kind").filter(|_| name.starts_with("prop_")) {
            found.props.push(PropAttachment {
                name: name.to_owned(),
                index,
                kind,
                optional: extras
                    .get("optional")
                    .and_then(|x| x.as_bool())
                    .unwrap_or(false),
                prop: text("prop"),
                height: number("height"),
                length: number("length"),
                pos,
                yaw,
            });
        }
    }
    found
}

/// Whether the model's props are part of its meshes: the `props_baked` extra of the node that
/// carries it (the LOD0 node, next to `MSFT_screencoverage`). Absent means baked.
pub fn props_baked(doc: &Document) -> bool {
    doc.nodes()
        .filter_map(|node| node_extras(&node))
        .find_map(|extras| extras.get("props_baked")?.as_bool())
        .unwrap_or(true)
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

/// The NIGHT-1 custom vertex attributes, in the order they are packed into
/// `MeshVertex::attrs`: `_WINDOW`, `_FLOOR`, `_LIGHT`. The glTF `extras` feature parses
/// `_NAME` into `Semantic::Extras("NAME")`.
const NIGHT_ATTRS: [&str; 3] = ["WINDOW", "FLOOR", "LIGHT"];

/// Reads one NIGHT-1 custom attribute as per-vertex f32 values. Everything the pinned
/// gltf 1.4.1 `accessor::Iter` debug-asserts on is validated first: float32 SCALAR,
/// a legal byte stride (tight, absent, or any multiple of 4 - interleaved attributes
/// load too, the review, finding 3), and a count matching the primitive's position
/// count. Anything else is logged and reads as `None`, so the attribute falls back to
/// zero instead of panicking in debug builds or being misread in release builds.
/// Public so the asset GUI's LOD generator can validate and carry custom attributes
/// through regeneration.
pub fn custom_attr_values(
    accessor: gltf::accessor::Accessor,
    data: &[gltf::buffer::Data],
    name: &str,
    n_vertices: usize,
) -> Option<Vec<f32>> {
    use gltf::accessor::{DataType, Dimensions};
    if accessor.data_type() != DataType::F32 {
        log::warn!(
            "custom attribute {name} is {:?}, expected float32 - ignored",
            accessor.data_type()
        );
        return None;
    }
    if !matches!(accessor.dimensions(), Dimensions::Scalar) {
        log::warn!(
            "custom attribute {name} is {:?}, expected SCALAR - ignored",
            accessor.dimensions()
        );
        return None;
    }
    if let Some(stride) = accessor.view().and_then(|view| view.stride()) {
        if stride < std::mem::size_of::<f32>() || stride % std::mem::size_of::<f32>() != 0 {
            log::warn!(
                "custom attribute {name} has byte stride {stride}, not a multiple of {} - ignored",
                std::mem::size_of::<f32>()
            );
            return None;
        }
    }
    if accessor.count() != n_vertices {
        log::warn!(
            "custom attribute {name} has {} values, expected {n_vertices} - ignored",
            accessor.count()
        );
        return None;
    }
    let get_buffer = |b: gltf::buffer::Buffer| data.get(b.index()).map(|d| &d.0[..b.length()]);
    match gltf::accessor::Iter::<f32>::new(accessor, &get_buffer) {
        Some(iter) => Some(iter.collect()),
        None => {
            log::warn!("custom attribute {name} could not be read - ignored");
            None
        }
    }
}

/// Reads the NIGHT-1 custom attributes of a primitive into `(window, floor, light)` per
/// vertex. An attribute the mesh does not carry - or carries in an unsupported format -
/// reads as `None` (zero for every vertex), so models without them degrade to today's
/// look; the channels stay optional so no temporary zero vectors are allocated (the
/// review, finding 6).
fn custom_attrs(
    primitive: &gltf::Primitive,
    data: &[gltf::buffer::Data],
    n_vertices: usize,
) -> [Option<Vec<f32>>; 3] {
    let mut found: [Option<Vec<f32>>; 3] = [None, None, None];
    for (semantic, accessor) in primitive.attributes() {
        let Some(slot) = NIGHT_ATTRS
            .iter()
            .position(|name| matches!(&semantic, gltf::Semantic::Extras(extra) if extra == name))
        else {
            continue;
        };
        found[slot] = custom_attr_values(accessor, data, NIGHT_ATTRS[slot], n_vertices);
    }
    found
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
            let n_vertices = primitive
                .get(&gltf::Semantic::Positions)
                .map(|accessor| accessor.count())
                .unwrap_or(0);
            let [window, floor, light] = custom_attrs(&primitive, data, n_vertices);
            let raw = positions.zip(normals).zip(uv).map(|((p, n), uv)| {
                let pos = transform_mat * p.w(1.0);
                let pos = (pos.xyz() / pos.w) * scale;
                (pos, rot_qat * n, uv)
            });

            meshb.extend_with(Some(mats[matid]), |vertices, add_idx| {
                for (i, (pos, normal, uv)) in raw.into_iter().enumerate() {
                    vertices.push(MeshVertex {
                        position: pos.into(),
                        normal,
                        uv: uv.into(),
                        color: [1.0, 1.0, 1.0, 1.0],
                        tangent: [0.0; 4],
                        attrs: [
                            window.as_ref().map_or(0.0, |v| v[i]),
                            floor.as_ref().map_or(0.0, |v| v[i]),
                            light.as_ref().map_or(0.0, |v| v[i]),
                            0.0,
                        ],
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
    let path = mesh_asset_path(&common::resource_path("assets"), asset_name, force_base_model);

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

    /// A glTF with no geometry: just the empties the Blender pipeline leaves for the renderer.
    fn fixture(root_extras: &str) -> Document {
        let json = format!(
            r#"{{
            "asset": {{"version": "2.0"}},
            "scene": 0,
            "scenes": [{{"nodes": [0, 1, 2, 3, 4, 5, 6, 8, 9]}}],
            "nodes": [
                {{"name": "house", "extras": {root_extras}}},
                {{"name": "prop_bench_01", "translation": [1, 2, 0], "rotation": [0, 0, 0.70710678, 0.70710678],
                  "extras": {{"kind": "bench", "optional": true}}}},
                {{"name": "prop_small_tree_02", "translation": [-3, 4, 0],
                  "extras": {{"kind": "small_tree", "optional": true, "prop": "tree_pine", "height": 7.0}}}},
                {{"name": "prop_fence_segment_03", "translation": [0, -9, 0], "rotation": [0, 0, 1, 0],
                  "extras": {{"kind": "fence_segment", "length": 2.5, "height": 1.4}}}},
                {{"name": "entry_ped_01", "rotation": [0, 0, -0.70710678, 0.70710678], "translation": [0, -6, 0],
                  "extras": {{"marker": "entry_ped"}}}},
                {{"name": "service_02", "translation": [5, 0, 0],
                  "extras": {{"marker": "service", "service": "delivery"}}}},
                {{"name": "pivot", "translation": [10, 0, 0], "children": [7]}},
                {{"name": "prop_bollard_04", "translation": [0, 5, 0],
                  "extras": {{"kind": "bollard", "optional": true}}}},
                {{"name": "prop_bollard_x", "extras": {{"kind": "bollard"}}}},
                {{"name": "prop_bollard_05"}}
            ]
        }}"#
        );
        gltf::Gltf::from_slice(json.as_bytes()).unwrap().document
    }

    #[test]
    fn prop_empties_are_parsed_with_their_pose_and_extras() {
        let found = attachments(&fixture("{}"));
        let names: Vec<_> = found
            .props
            .iter()
            .map(|p| (p.name.as_str(), p.index))
            .collect();
        // The nameless-suffix and extras-less nodes are skipped; `pivot`'s child is global.
        assert_eq!(
            names,
            [
                ("prop_bench_01", 1),
                ("prop_small_tree_02", 2),
                ("prop_fence_segment_03", 3),
                ("prop_bollard_04", 4)
            ]
        );
        let [bench, tree, fence, bollard] = &found.props[..] else {
            panic!()
        };
        assert_eq!((bench.kind.as_str(), bench.optional), ("bench", true));
        assert!((bench.pos - Vec3::new(1.0, 2.0, 0.0)).mag() < 1e-5);
        assert!(
            (bench.yaw - std::f32::consts::FRAC_PI_2).abs() < 1e-5,
            "{}",
            bench.yaw
        );
        assert_eq!(
            (tree.prop.as_deref(), tree.height, tree.length),
            (Some("tree_pine"), Some(7.0), None)
        );
        assert_eq!(tree.yaw, 0.0);
        assert_eq!((fence.length, fence.height), (Some(2.5), Some(1.4)));
        assert!(
            (fence.yaw.abs() - std::f32::consts::PI).abs() < 1e-5,
            "{}",
            fence.yaw
        );
        assert!(!fence.optional);
        assert!(
            (bollard.pos - Vec3::new(10.0, 5.0, 0.0)).mag() < 1e-5,
            "{:?}",
            bollard.pos
        );
    }

    #[test]
    fn marker_empties_are_parsed_generically() {
        let found = attachments(&fixture("{}"));
        let [entry, service] = &found.markers[..] else {
            panic!("{:?}", found.markers)
        };
        assert_eq!(
            (entry.kind.as_str(), entry.index, entry.service.clone()),
            ("entry_ped", 1, None)
        );
        assert!(
            (entry.yaw + std::f32::consts::FRAC_PI_2).abs() < 1e-5,
            "{}",
            entry.yaw
        );
        assert_eq!(
            (
                service.kind.as_str(),
                service.index,
                service.service.as_deref()
            ),
            ("service", 2, Some("delivery"))
        );
        assert!((service.pos - Vec3::new(5.0, 0.0, 0.0)).mag() < 1e-5);
    }

    #[test]
    fn props_are_baked_unless_the_model_says_otherwise() {
        assert!(props_baked(&fixture("{}")));
        assert!(props_baked(&fixture(r#"{"props_baked": true}"#)));
        assert!(!props_baked(&fixture(r#"{"props_baked": false}"#)));
    }

    #[test]
    fn a_shipped_noprops_model_declares_its_props() {
        let assets = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets"));
        let name = "buildings/residential_high_16x16_s000";
        let (doc, _) =
            load_mesh_geometry(assets, Path::new(&format!("{name}.noprops.glb"))).unwrap();
        assert!(!props_baked(&doc));
        let found = attachments(&doc);
        let bollards: Vec<_> = found
            .props
            .iter()
            .map(|p| (p.kind.as_str(), p.index, p.pos.x, p.pos.y, p.optional))
            .collect();
        assert_eq!(
            bollards,
            [
                ("bollard", 1, -2.0, -7.4, true),
                ("bollard", 2, 2.0, -7.4, true)
            ]
        );
        let kinds: Vec<_> = found.markers.iter().map(|m| m.kind.as_str()).collect();
        assert_eq!(kinds, ["entry_ped", "fx_light"]);
        // The baked file carries the props in its meshes.
        let (baked, _) = load_mesh_geometry(assets, Path::new(&format!("{name}.glb"))).unwrap();
        assert!(props_baked(&baked));
    }

    /// The NIGHT-1 custom attributes of a triangle fixture, as float32 SCALAR accessors:
    /// one embedded buffer, `with_attrs` deciding whether the primitive declares them.
    const NIGHT_ATTRS_B64: &str = concat!(
        "AACAvwAAAAAAAAAAAACAPwAAAAAAAAAAAAAAAAAAAEAAAAAAAAAAAAAAAAAAAAAA",
        "AACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAAAAACAPwAAAAAAAAA/",
        "AACAPwAAgD8AAAAAAAAAPwAAAEAAAABAAABAQAAAAAAAAEBAAACAPwAAAQACAAAA",
    );
    /// 36 zero bytes appended to the buffer for the f32 VEC3 wrong-format fixture.
    const NIGHT_ATTRS_B64_PAD: &str = "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";

    fn night_attrs_fixture(with_attrs: bool) -> String {
        night_attrs_fixture_variant(
            with_attrs,
            r#"{"bufferView": 3, "componentType": 5126, "count": 3, "type": "SCALAR"}"#,
            "",
            144,
            "",
        )
    }

    /// The same fixture with the `_WINDOW` accessor (index 3) replaced by
    /// `window_accessor` and, when non-empty, one more bufferView appended to a longer
    /// buffer (`extra_view` carries its own leading comma).
    fn night_attrs_fixture_variant(
        with_attrs: bool,
        window_accessor: &str,
        extra_view: &str,
        buffer_len: usize,
        extra_b64: &str,
    ) -> String {
        let attr_json = if with_attrs {
            r#""POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2, "_WINDOW": 3, "_FLOOR": 4, "_LIGHT": 5"#
        } else {
            r#""POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2"#
        };
        format!(
            r#"{{
            "asset": {{"version": "2.0"}},
            "scene": 0,
            "scenes": [{{"nodes": [0]}}],
            "nodes": [{{"name": "house", "mesh": 0}}],
            "meshes": [{{"primitives": [{{"attributes": {{{attr_json}}},
                          "indices": 6, "material": 0}}]}}],
            "materials": [{{"pbrMetallicRoughness": {{}}}}],
            "accessors": [
                {{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3",
                  "min": [-1.0, 0.0, 0.0], "max": [1.0, 2.0, 0.0]}},
                {{"bufferView": 1, "componentType": 5126, "count": 3, "type": "VEC3"}},
                {{"bufferView": 2, "componentType": 5126, "count": 3, "type": "VEC2"}},
                {window_accessor},
                {{"bufferView": 4, "componentType": 5126, "count": 3, "type": "SCALAR"}},
                {{"bufferView": 5, "componentType": 5126, "count": 3, "type": "SCALAR"}},
                {{"bufferView": 6, "componentType": 5123, "count": 3, "type": "SCALAR"}}
            ],
            "bufferViews": [
                {{"buffer": 0, "byteOffset": 0, "byteLength": 36}},
                {{"buffer": 0, "byteOffset": 40, "byteLength": 36}},
                {{"buffer": 0, "byteOffset": 76, "byteLength": 24}},
                {{"buffer": 0, "byteOffset": 100, "byteLength": 12}},
                {{"buffer": 0, "byteOffset": 112, "byteLength": 12}},
                {{"buffer": 0, "byteOffset": 124, "byteLength": 12}},
                {{"buffer": 0, "byteOffset": 136, "byteLength": 6}}{extra_view}
            ],
            "buffers": [{{"uri": "data:application/octet-stream;base64,{NIGHT_ATTRS_B64}{extra_b64}",
                          "byteLength": {buffer_len}}}]
        }}"#
        )
    }

    /// Runs `add_scene` over the fixture and returns the `attrs` of its vertices.
    fn loaded_attrs(fixture: &str) -> Vec<[f32; 4]> {
        let gltf = gltf::Gltf::from_slice(fixture.as_bytes()).unwrap();
        let data = gltf::import_buffers(&gltf.document, None, gltf.blob).unwrap();
        let mut meshb = MeshBuilder::<false>::new_without_mat();
        add_scene(
            &mut meshb,
            &gltf.document,
            &data,
            &[MaterialID::default()],
            1.0,
            None,
        )
        .unwrap();
        meshb.test_vertices().iter().map(|v| v.attrs).collect()
    }

    #[test]
    fn night_attrs_are_loaded_from_the_gltf_extras() {
        // (window, floor, light) per vertex, straight from the float32 SCALAR accessors;
        // the fourth component is spare and stays zero.
        assert_eq!(
            loaded_attrs(&night_attrs_fixture(true)),
            vec![
                [1.0, 2.0, 0.0, 0.0],
                [0.0, 2.0, 3.0, 0.0],
                [0.5, 3.0, 1.0, 0.0],
            ]
        );
    }

    #[test]
    fn meshes_without_night_attrs_fall_back_to_zero() {
        // The NIGHT-1 fallback: no attrs means no windows, no lights, original albedo.
        assert_eq!(loaded_attrs(&night_attrs_fixture(false)), vec![[0.0; 4]; 3]);
    }

    #[test]
    fn a_wrong_format_window_accessor_falls_back_to_zero() {
        // `_WINDOW` as a u16 SCALAR: the loader must validate the format before
        // decoding - gltf's `Iter::<f32>` debug-asserts on it - and fall back to zero,
        // while the well-formed `_FLOOR`/`_LIGHT` still load.
        assert_eq!(
            loaded_attrs(&night_attrs_fixture_variant(
                true,
                r#"{"bufferView": 6, "componentType": 5123, "count": 3, "type": "SCALAR"}"#,
                "",
                144,
                "",
            )),
            vec![
                [0.0, 2.0, 0.0, 0.0],
                [0.0, 2.0, 3.0, 0.0],
                [0.0, 3.0, 1.0, 0.0],
            ]
        );
    }

    #[test]
    fn a_vector_window_accessor_falls_back_to_zero() {
        // `_WINDOW` as a float32 VEC3 with a matching count: a naive byte-size check
        // passes it; the dimensions validation must catch it before decoding.
        assert_eq!(
            loaded_attrs(&night_attrs_fixture_variant(
                true,
                r#"{"bufferView": 7, "componentType": 5126, "count": 3, "type": "VEC3"}"#,
                r#",{"buffer": 0, "byteOffset": 144, "byteLength": 36}"#,
                180,
                NIGHT_ATTRS_B64_PAD,
            )),
            vec![
                [0.0, 2.0, 0.0, 0.0],
                [0.0, 2.0, 3.0, 0.0],
                [0.0, 3.0, 1.0, 0.0],
            ]
        );
    }

    /// A triangle whose `_WINDOW` and `_LIGHT` share one buffer view at a legal
    /// stride-8 layout (SCALAR floats at offsets 0 and 4, byteStride 8): the loader
    /// must accept it (the review, finding 3 - a tight-stride-only check returned
    /// `None` and silently dropped the channel while the old decoder read it).
    #[test]
    fn an_interleaved_window_accessor_is_accepted() {
        let mut bin: Vec<u8> = vec![];
        let mut f32s = |xs: &[f32]| {
            for x in xs {
                bin.extend_from_slice(&x.to_le_bytes());
            }
        };
        f32s(&[-1.0, 0.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 1.0]); // positions
        f32s(&[0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0]); // normals
        f32s(&[0.0, 0.0, 1.0, 0.0, 0.5, 0.5]); // uvs
        f32s(&[1.0, 10.0, 2.0, 20.0, 3.0, 30.0]); // window/light interleaved, stride 8
        for i in [0u16, 1, 2] {
            bin.extend_from_slice(&i.to_le_bytes()); // indices
        }

        let json = r#"{
            "asset": {"version": "2.0"},
            "scene": 0,
            "scenes": [{"nodes": [0]}],
            "nodes": [{"name": "house", "mesh": 0}],
            "meshes": [{"primitives": [{"attributes": {
                "POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2, "_WINDOW": 3, "_LIGHT": 4},
                "indices": 5, "material": 0}]}],
            "materials": [{"pbrMetallicRoughness": {}}],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3",
                  "min": [-1.0, 0.0, 0.0], "max": [1.0, 2.0, 0.0]},
                {"bufferView": 1, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 2, "componentType": 5126, "count": 3, "type": "VEC2"},
                {"bufferView": 3, "componentType": 5126, "count": 3, "type": "SCALAR"},
                {"bufferView": 3, "componentType": 5126, "count": 3, "type": "SCALAR", "byteOffset": 4},
                {"bufferView": 4, "componentType": 5123, "count": 3, "type": "SCALAR"}
            ],
            "bufferViews": [
                {"buffer": 0, "byteOffset": 0, "byteLength": 36},
                {"buffer": 0, "byteOffset": 36, "byteLength": 36},
                {"buffer": 0, "byteOffset": 72, "byteLength": 24},
                {"buffer": 0, "byteOffset": 96, "byteLength": 24, "byteStride": 8},
                {"buffer": 0, "byteOffset": 120, "byteLength": 6}
            ],
            "buffers": [{"byteLength": 126}]
        }"#;

        let gltf = gltf::Gltf::from_slice(json.as_bytes()).unwrap();
        let data = gltf::import_buffers(&gltf.document, None, Some(bin)).unwrap();
        let mut meshb = MeshBuilder::<false>::new_without_mat();
        add_scene(
            &mut meshb,
            &gltf.document,
            &data,
            &[MaterialID::default()],
            1.0,
            None,
        )
        .unwrap();
        // (window, floor, light, spare): the interleaved stride-8 view loads.
        assert_eq!(
            meshb.test_vertices().iter().map(|v| v.attrs).collect::<Vec<_>>(),
            vec![
                [1.0, 0.0, 10.0, 0.0],
                [2.0, 0.0, 20.0, 0.0],
                [3.0, 0.0, 30.0, 0.0],
            ]
        );
    }

    /// Every GLB under `assets/models` carries the exact `_WINDOW`/`_FLOOR`/`_LIGHT` set
    /// on every one of its primitives or on none, every marked accessor is a float32
    /// SCALAR whose count matches the primitive's position count, and all files of a
    /// model - the base plus the `_LOD<n>.glb` siblings the loader loads next to it -
    /// agree. The loader falls back to zero attrs, so a half-marked model or a LOD
    /// sibling without the attrs would silently lose lights at distance (the review,
    /// finding 4).
    #[test]
    fn every_model_carries_all_night_attrs_or_none() {
        use gltf::accessor::{DataType, Dimensions};
        use std::collections::BTreeMap;

        let dir = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets/models"));
        let mut stack = vec![dir.to_path_buf()];
        let mut files = vec![];
        while let Some(d) = stack.pop() {
            for entry in std::fs::read_dir(&d).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    stack.push(path);
                    continue;
                }
                if path.extension().is_none_or(|e| e != "glb") {
                    continue;
                }
                files.push(path);
            }
        }

        // The loader groups `<name>.glb` with its `<name>_LOD<n>.glb` siblings
        // (`lod_sibling_path` in meshload.rs); the files it loads together must agree.
        let mut groups: BTreeMap<PathBuf, bool> = BTreeMap::new();
        let mut models = 0;
        let mut lit = 0;
        for path in &files {
            models += 1;
            let stem = path.file_stem().unwrap_or_default().to_string_lossy();
            let base_stem = match stem.rfind("_LOD") {
                Some(i)
                    if i + 4 < stem.len() && stem[i + 4..].bytes().all(|c| c.is_ascii_digit()) =>
                {
                    stem[..i].to_string()
                }
                _ => stem.into_owned(),
            };
            let group = path.parent().unwrap().join(base_stem);

            let gltf = gltf::Gltf::open(path).unwrap();
            let mut file_lits = Vec::new();
            for mesh in gltf.document.meshes() {
                for primitive in mesh.primitives() {
                    let mut present: BTreeMap<String, gltf::accessor::Accessor> = BTreeMap::new();
                    for (semantic, accessor) in primitive.attributes() {
                        if let gltf::Semantic::Extras(name) = &semantic {
                            if NIGHT_ATTRS.contains(&name.as_str()) {
                                present.insert(name.clone(), accessor);
                            }
                        }
                    }
                    let names: Vec<&str> = present.keys().map(String::as_str).collect();
                    assert!(
                        present.is_empty() || present.len() == NIGHT_ATTRS.len(),
                        "{path:?}: primitive carries a partial night-attr set: {names:?}"
                    );
                    let n_positions = primitive
                        .get(&gltf::Semantic::Positions)
                        .map(|accessor| accessor.count())
                        .unwrap_or(0);
                    for (name, accessor) in &present {
                        assert_eq!(
                            accessor.data_type(),
                            DataType::F32,
                            "{path:?}: {name} must be float32"
                        );
                        assert!(
                            matches!(accessor.dimensions(), Dimensions::Scalar),
                            "{path:?}: {name} must be SCALAR"
                        );
                        assert_eq!(
                            accessor.count(),
                            n_positions,
                            "{path:?}: {name} count must match the position count"
                        );
                    }
                    file_lits.push(!present.is_empty());
                }
            }
            let file_lit = *file_lits.first().unwrap_or(&false);
            assert!(
                file_lits.iter().all(|&has| has == file_lit),
                "{path:?}: primitives disagree about the night attrs"
            );
            match groups.get(&group) {
                Some(&prev) => assert_eq!(
                    prev, file_lit,
                    "{path:?} disagrees with {group:?} about the night attrs"
                ),
                None => {
                    groups.insert(group, file_lit);
                    lit += file_lit as usize;
                }
            }
        }
        assert!(models > 100, "only {models} models scanned");
        assert!(lit > 0, "no model carries the night attrs");
    }
}
