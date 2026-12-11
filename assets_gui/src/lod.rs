use std::borrow::Cow;
use std::collections::BTreeMap;
use std::path::PathBuf;

use meshopt::{optimize_vertex_fetch, SimplifyOptions, Vertex, VertexDataAdapter};

use common::unwrap_cont;
use engine::gltf::json::validation::{Checked, USize64};
use engine::gltf::json::{accessor, Accessor, Index, Value};
use engine::gltf::{json, Document, Semantic};
use engine::meshload::CPUMesh;
use geom::{Vec2, Vec3};

#[derive(Debug)]
pub enum LodGenerateError {
    AlreadyHasLOD,
}

#[derive(Debug, Copy, Clone)]
pub struct LodGenerateParams {
    pub n_lods: usize,
    pub quality: f32,
    pub sloppy: bool,
}

pub fn lod_generate(m: &mut CPUMesh, params: LodGenerateParams) -> Result<(), LodGenerateError> {
    let doc = &mut m.gltf_doc;
    let data = &mut m.gltf_data;

    let scene = doc.default_scene().expect("no default scene");

    let mut generated_lods = vec![];

    let getnode = |id: usize| doc.nodes().nth(id).unwrap();

    for (node, lod, _, _, _) in engine::meshload::find_nodes(&scene, getnode) {
        let Some(mesh) = node.mesh() else {
            continue;
        };
        if lod != 0 {
            return Err(LodGenerateError::AlreadyHasLOD);
        }

        let mut primitives = mesh.primitives().collect::<Vec<_>>();
        primitives.sort_unstable_by_key(|x| x.material().index());

        for i in 0..params.n_lods {
            let mut primitive_lods = vec![];

            for primitive in &primitives {
                let reader = primitive.reader(|b| Some(&data.get(b.index())?.0[..b.length()]));

                let positions = unwrap_cont!(reader.read_positions()).map(Vec3::from);
                let normals = unwrap_cont!(reader.read_normals()).map(Vec3::from);
                let uv = unwrap_cont!(reader.read_tex_coords(0))
                    .into_f32()
                    .map(Vec2::from);
                let indices: Vec<u32> = unwrap_cont!(reader.read_indices()).into_u32().collect();

                // Carry the primitive's custom (extras) attributes through LOD generation
                // (the review, finding 5): meshopt reorders and drops vertices but never
                // invents attribute values, so gathering them by index keeps every value
                // on the geometry it belongs to. Unsupported formats are skipped by the
                // same validation the engine loader uses.
                let n_vertices = primitive
                    .get(&Semantic::Positions)
                    .map(|accessor| accessor.count())
                    .unwrap_or(0);
                let mut custom: Vec<(String, Vec<f32>)> = vec![];
                for (semantic, accessor) in primitive.attributes() {
                    if let Semantic::Extras(name) = &semantic {
                        if let Some(values) =
                            engine::meshload::custom_attr_values(accessor, data, name, n_vertices)
                        {
                            custom.push((name.clone(), values));
                        }
                    }
                }

                let mut vertices = Vec::new();

                for ((p, normal), uv) in positions.zip(normals).zip(uv) {
                    vertices.push(Vertex {
                        p: [p.x, p.y, p.z],
                        n: [normal.x, normal.y, normal.z],
                        t: [uv.x, uv.y],
                    });
                }

                let position_offset = 0;
                let vertex_stride = std::mem::size_of::<Vertex>();
                let vertex_data = meshopt::typed_to_bytes(&vertices);

                let adapter = VertexDataAdapter::new(vertex_data, vertex_stride, position_offset)
                    .expect("failed to create vertex data reader");

                let target_count = indices.len() / 3 / (i + 1);
                let target_error = (0.1 + i as f32 * 0.1) * (1.0 - params.quality);

                let mut optimized_indices = if params.sloppy {
                    meshopt::simplify_sloppy(&indices, &adapter, target_count, target_error, None)
                } else {
                    meshopt::simplify(
                        &indices,
                        &adapter,
                        target_count,
                        target_error,
                        SimplifyOptions::empty(),
                        None,
                    )
                };

                // Gather the custom attributes before `optimize_vertex_fetch` rewrites
                // the indices: straight after simplify they still reference the original
                // vertices. `optimize_vertex_fetch` compacts the vertex buffer in the
                // first-appearance order of those indices, so reproduce that ordering -
                // one value per unique vertex, deduplicated - to keep every attribute
                // aligned with the generated vertex it belongs to.
                let mut compacted: Vec<Vec<f32>> = (0..custom.len()).map(|_| vec![]).collect();
                let mut seen = vec![false; vertices.len()];
                for &index in &optimized_indices {
                    let i = index as usize;
                    if !seen[i] {
                        seen[i] = true;
                        for (slot, (_, values)) in compacted.iter_mut().zip(custom.iter()) {
                            slot.push(values[i]);
                        }
                    }
                }
                let custom: Vec<(String, Vec<f32>)> = custom
                    .into_iter()
                    .zip(compacted)
                    .map(|((name, _), values)| (name, values))
                    .collect();

                let optimized_vertices = optimize_vertex_fetch(&mut optimized_indices, &vertices);

                primitive_lods.push((
                    primitive.index(),
                    optimized_vertices,
                    optimized_indices,
                    custom,
                ));
            }
            generated_lods.push((i, node.index(), mesh.index(), primitive_lods));
        }
    }

    let glb_buffer_id = engine::meshload::glb_buffer_id(doc);
    let glb_data = &mut data[glb_buffer_id].0;

    let mut json = doc.clone().into_json();

    let mut create_view = |count: usize,
                           data: Vec<u8>,
                           component_type: accessor::ComponentType,
                           type_: accessor::Type,
                           min: Option<Value>,
                           max: Option<Value>| {
        let view = json::buffer::View {
            buffer: Index::new(glb_buffer_id as u32),
            byte_length: USize64::from(data.len()),
            byte_offset: Some(USize64::from(glb_data.len())),
            byte_stride: None,
            extensions: Default::default(),
            extras: Default::default(),
            name: None,
            target: None,
        };
        glb_data.extend(data);

        json.accessors.push(Accessor {
            buffer_view: Some(Index::new(json.buffer_views.len() as u32)),
            byte_offset: None,
            component_type: Checked::Valid(accessor::GenericComponentType(component_type)),
            count: USize64::from(count),
            extensions: Default::default(),
            extras: Default::default(),
            type_: Checked::Valid(type_),
            min,
            max,
            name: None,
            normalized: false,
            sparse: None,
        });
        json.buffer_views.push(view);

        Index::<Accessor>::new(json.accessors.len() as u32 - 1)
    };

    for (lod_id, node_id, mesh_id, primitives) in generated_lods {
        let new_idx_id = json.meshes.len() as u32;
        let orig_mesh = json.meshes.get_mut(mesh_id).unwrap();

        let mut triangles = 0;
        let mut json_primitives = vec![];
        for (primitive_id, vertices, indices, custom) in primitives {
            triangles += indices.len() / 3;
            let json_primitive = orig_mesh.primitives.get(primitive_id).unwrap();

            let mut json_attributes = BTreeMap::new();

            let mut minp = [f32::MAX, f32::MAX, f32::MAX];
            let mut maxp = [f32::MIN, f32::MIN, f32::MIN];

            for v in vertices.iter() {
                minp[0] = minp[0].min(v.p[0]);
                minp[1] = minp[1].min(v.p[1]);
                minp[2] = minp[2].min(v.p[2]);

                maxp[0] = maxp[0].max(v.p[0]);
                maxp[1] = maxp[1].max(v.p[1]);
                maxp[2] = maxp[2].max(v.p[2]);
            }

            let minp = minp.iter().map(|&x| Value::from(x)).collect();
            let maxp = maxp.iter().map(|&x| Value::from(x)).collect();

            let positions = vertices.iter().map(|v| v.p).collect::<Vec<_>>();
            json_attributes.insert(
                Checked::Valid(Semantic::Positions),
                create_view(
                    positions.len(),
                    to_padded_byte_vector(positions),
                    accessor::ComponentType::F32,
                    accessor::Type::Vec3,
                    Some(minp),
                    Some(maxp),
                ),
            );

            let normals = vertices.iter().map(|v| v.n).collect::<Vec<_>>();
            json_attributes.insert(
                Checked::Valid(Semantic::Normals),
                create_view(
                    normals.len(),
                    to_padded_byte_vector(normals),
                    accessor::ComponentType::F32,
                    accessor::Type::Vec3,
                    None,
                    None,
                ),
            );

            let tex_coords = vertices.iter().map(|v| v.t).collect::<Vec<_>>();
            json_attributes.insert(
                Checked::Valid(Semantic::TexCoords(0)),
                create_view(
                    tex_coords.len(),
                    to_padded_byte_vector(tex_coords),
                    accessor::ComponentType::F32,
                    accessor::Type::Vec2,
                    None,
                    None,
                ),
            );

            // The custom attributes gathered above, remapped onto the generated LOD
            // vertices (the review, finding 5): without this, regenerating a marked
            // model would drop its night channels on every LOD.
            for (name, values) in &custom {
                json_attributes.insert(
                    Checked::Valid(Semantic::Extras(name.clone())),
                    create_view(
                        values.len(),
                        to_padded_byte_vector(values.clone()),
                        accessor::ComponentType::F32,
                        accessor::Type::Scalar,
                        None,
                        None,
                    ),
                );
            }

            let indice_view = create_view(
                indices.len(),
                to_padded_byte_vector(indices),
                accessor::ComponentType::U32,
                accessor::Type::Scalar,
                None,
                None,
            );

            let json_primitive = json::mesh::Primitive {
                attributes: json_attributes,
                extensions: json_primitive.extensions.clone(),
                extras: json_primitive.extras.clone(),
                indices: Some(indice_view),
                material: json_primitive.material,
                mode: json_primitive.mode,
                targets: json_primitive.targets.clone(),
            };
            json_primitives.push(json_primitive);
        }

        let lod_mesh = json::Mesh {
            extensions: orig_mesh.extensions.clone(),
            extras: orig_mesh.extras.clone(),
            name: None,
            primitives: json_primitives,
            weights: orig_mesh.weights.clone(),
        };

        let orig_node = json.nodes.get_mut(node_id).unwrap();
        if orig_node.extensions.is_none() {
            orig_node.extensions = Some(json::extensions::scene::Node::default());
        }

        let ext = orig_node.extensions.as_mut().unwrap();

        let entry = ext.others.entry("MSFT_lod".to_string());

        fn autocoverage(triangles: usize) -> f32 {
            (triangles as f32 / 100000.0).min(0.5)
        }

        let obj = entry.or_insert_with(|| {
            Value::Object(
                [
                    ("ids".to_string(), Value::Array(vec![])),
                    (
                        "screencoverage".to_string(),
                        Value::Array(vec![autocoverage(m.n_triangles).into()]),
                    ),
                ]
                .into_iter()
                .collect(),
            )
        });
        obj["ids"].as_array_mut().unwrap().push(new_idx_id.into());
        obj["screencoverage"]
            .as_array_mut()
            .unwrap()
            .push(autocoverage(triangles).into());

        let lod_node = json::Node {
            camera: None,
            children: None,
            extensions: None,
            extras: Default::default(),
            matrix: None,
            name: Some(format!(
                "lod {} for {} ({})",
                lod_id,
                orig_mesh.name.as_deref().unwrap_or(""),
                node_id
            )),
            mesh: Some(Index::new(json.meshes.len() as u32)),
            rotation: None,
            scale: None,
            translation: None,
            skin: None,
            weights: None,
        };

        json.meshes.push(lod_mesh);
        json.nodes.push(lod_node);
        //json.scenes[0]
        //    .nodes
        //    .push(Index::new(json.nodes.len() as u32 - 1)); // add to scene to show in blender
    }

    json.buffers[glb_buffer_id].byte_length = USize64::from(glb_data.len());

    if !json.extensions_used.contains(&"MSFT_lod".to_string()) {
        json.extensions_used.push("MSFT_lod".to_string());
    }

    *doc = Document::from_json_without_validation(json);
    Ok(())
}

pub fn export_doc_opt(mesh: &CPUMesh) {
    let glb_buffer_id = engine::meshload::glb_buffer_id(&mesh.gltf_doc);
    let json = mesh.gltf_doc.clone().into_json();
    let glb_data = &*mesh.gltf_data[glb_buffer_id];

    let json_string = json::serialize::to_string(&json).expect("Serialization error");
    let mut json_offset = json_string.len();
    align_to_multiple_of_four(&mut json_offset);

    let glb = engine::gltf::binary::Glb {
        header: engine::gltf::binary::Header {
            magic: *b"glTF",
            version: 2,
            // N.B., the size of binary glTF file is limited to range of `u32`.
            length: (json_offset + glb_data.len())
                .try_into()
                .expect("file size exceeds binary glTF limit"),
        },
        bin: Some(Cow::Borrowed(glb_data)),
        json: Cow::Owned(json_string.into_bytes()),
    };
    let Some(name) = mesh.asset_path.file_name() else {
        log::error!("asset path has no file name");
        return;
    };

    let mut asset_path = PathBuf::new();
    asset_path.push("assets");
    asset_path.push("models_opt");
    asset_path.push(name);

    let writer = std::fs::File::create(asset_path).expect("I/O error");
    glb.to_writer(writer).expect("glTF binary output error");
}

/// Writes one element as little-endian bytes into `out`, so a typed attribute array
/// is serialized into byte-owned storage instead of being reinterpreted through a
/// raw pointer (the review, finding: `Vec<u8>` built from a `Vec<f32>` allocation
/// has a different deallocation alignment - `from_raw_parts` UB).
trait ToLeBytes {
    fn write_le(&self, out: &mut Vec<u8>);
}

impl ToLeBytes for f32 {
    fn write_le(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.to_le_bytes());
    }
}

impl ToLeBytes for u32 {
    fn write_le(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.to_le_bytes());
    }
}

impl<T: ToLeBytes, const N: usize> ToLeBytes for [T; N] {
    fn write_le(&self, out: &mut Vec<u8>) {
        for x in self {
            x.write_le(out);
        }
    }
}

fn to_padded_byte_vector<T: ToLeBytes>(vec: Vec<T>) -> Vec<u8> {
    let mut out = Vec::with_capacity(vec.len() * std::mem::size_of::<T>() + 4);
    for x in &vec {
        x.write_le(&mut out);
    }
    while out.len() % 4 != 0 {
        out.push(0); // pad to multiple of four bytes
    }
    out
}

fn align_to_multiple_of_four(n: &mut usize) {
    *n = (*n + 3) & !3;
}

#[cfg(test)]
mod tests {
    use super::*;
    use engine::gltf::accessor::{DataType, Dimensions};
    use engine::gltf::{Gltf, Semantic};

    /// A 2x2 quad grid (9 vertices, 8 triangles) carrying a `_WINDOW` extras attribute
    /// with one distinct value per vertex (0.0 .. 8.0), as a minimal in-memory glTF.
    /// The buffer is URI-less (like a GLB's BIN chunk) so `glb_buffer_id` finds it.
    fn marked_quad_fixture() -> CPUMesh {
        let mut bin: Vec<u8> = vec![];
        let mut f32s = |xs: &[f32]| {
            for x in xs {
                bin.extend_from_slice(&x.to_le_bytes());
            }
        };
        // positions: 3x3 grid over [0, 2]
        let mut positions = vec![];
        for y in 0..3 {
            for x in 0..3 {
                positions.extend_from_slice(&[x as f32, y as f32, 0.0]);
            }
        }
        f32s(&positions);
        let mut normals = vec![];
        for _ in 0..9 {
            normals.extend_from_slice(&[0.0, 0.0, 1.0]);
        }
        f32s(&normals);
        // uvs
        let mut uvs = vec![];
        for y in 0..3 {
            for x in 0..3 {
                uvs.extend_from_slice(&[x as f32 / 2.0, y as f32 / 2.0]);
            }
        }
        f32s(&uvs);
        f32s(&(0..9).map(|i| i as f32).collect::<Vec<_>>());
        // 8 triangles of the 2x2 grid
        let mut indices: Vec<u16> = vec![];
        for gy in 0..2 {
            for gx in 0..2 {
                let a = gy * 3 + gx;
                indices.extend_from_slice(&[a, a + 1, a + 4, a, a + 4, a + 3]);
            }
        }
        for i in indices {
            bin.extend_from_slice(&i.to_le_bytes());
        }
        assert_eq!(bin.len(), 372);

        let json = r#"{
            "asset": {"version": "2.0"},
            "scene": 0,
            "scenes": [{"nodes": [0]}],
            "nodes": [{"name": "quad", "mesh": 0}],
            "meshes": [{"primitives": [{"attributes": {
                "POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2, "_WINDOW": 3},
                "indices": 4, "material": 0}]}],
            "materials": [{"pbrMetallicRoughness": {}}],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 9, "type": "VEC3",
                  "min": [0.0, 0.0, 0.0], "max": [2.0, 2.0, 0.0]},
                {"bufferView": 1, "componentType": 5126, "count": 9, "type": "VEC3"},
                {"bufferView": 2, "componentType": 5126, "count": 9, "type": "VEC2"},
                {"bufferView": 3, "componentType": 5126, "count": 9, "type": "SCALAR"},
                {"bufferView": 4, "componentType": 5123, "count": 24, "type": "SCALAR"}
            ],
            "bufferViews": [
                {"buffer": 0, "byteOffset": 0, "byteLength": 108},
                {"buffer": 0, "byteOffset": 108, "byteLength": 108},
                {"buffer": 0, "byteOffset": 216, "byteLength": 72},
                {"buffer": 0, "byteOffset": 288, "byteLength": 36},
                {"buffer": 0, "byteOffset": 324, "byteLength": 48}
            ],
            "buffers": [{"byteLength": 372}]
        }"#;
        let gltf = Gltf::from_slice(json.as_bytes()).unwrap();
        let data = engine::gltf::import_buffers(&gltf.document, None, Some(bin)).unwrap();
        CPUMesh {
            n_textures: 0,
            n_triangles: 8,
            gltf_doc: gltf.document,
            gltf_data: data,
            asset_path: PathBuf::from("marked_quad.glb"),
        }
    }

    /// The serialization must produce little-endian bytes padded to a multiple of
    /// four - the byte-owned replacement for the unsound raw-pointer cast (the review,
    /// finding: `Vec<u8>` from a `Vec<f32>` allocation is `from_raw_parts` UB).
    #[test]
    fn to_padded_byte_vector_serializes_le_and_pads() {
        assert_eq!(to_padded_byte_vector(vec![1.0f32, 2.0]), [0u8, 0, 128, 63, 0, 0, 0, 64]);
        assert_eq!(
            to_padded_byte_vector(vec![[1.0f32, 2.0, 3.0]]),
            [0u8, 0, 128, 63, 0, 0, 0, 64, 0, 0, 64, 64]
        );
        assert_eq!(to_padded_byte_vector(vec![7u32]), [7u8, 0, 0, 0]);
        assert_eq!(to_padded_byte_vector(Vec::<f32>::new()), Vec::<u8>::new());
    }

    /// The generator must remap the custom attributes onto the generated LOD vertices
    /// instead of dropping them (the review, finding 5): every generated primitive
    /// keeps `_WINDOW` as a float32 SCALAR whose count matches its positions, and every
    /// value is the one of the original vertex at the same position - meshopt never
    /// moves vertices, only reorders and drops them.
    #[test]
    fn lod_generation_carries_custom_attributes() {
        let mut mesh = marked_quad_fixture();
        lod_generate(
            &mut mesh,
            LodGenerateParams {
                n_lods: 2,
                quality: 0.5,
                sloppy: false,
            },
        )
        .unwrap();

        let doc = &mesh.gltf_doc;
        // The generated LODs are appended after the original mesh.
        let lod_meshes: Vec<_> = doc.meshes().skip(1).collect();
        assert_eq!(
            lod_meshes.len(),
            2,
            "n_lods=2 should generate two LOD meshes"
        );

        let get_buffer = |b: engine::gltf::buffer::Buffer| {
            mesh.gltf_data.get(b.index()).map(|d| &d.0[..b.length()])
        };
        let orig = doc.meshes().next().unwrap();
        let orig_prim = orig.primitives().next().unwrap();
        let orig_positions: Vec<[f32; 3]> = engine::gltf::accessor::Iter::<[f32; 3]>::new(
            orig_prim.get(&Semantic::Positions).unwrap(),
            &get_buffer,
        )
        .unwrap()
        .collect();
        let orig_window: Vec<f32> = engine::gltf::accessor::Iter::<f32>::new(
            orig_prim
                .get(&Semantic::Extras("WINDOW".to_string()))
                .unwrap(),
            &get_buffer,
        )
        .unwrap()
        .collect();

        for lod_mesh in &lod_meshes {
            let prim = lod_mesh.primitives().next().unwrap();
            let window = prim
                .get(&Semantic::Extras("WINDOW".to_string()))
                .expect("the generated LOD must carry _WINDOW");
            assert_eq!(window.data_type(), DataType::F32);
            assert!(matches!(window.dimensions(), Dimensions::Scalar));
            let positions: Vec<[f32; 3]> = engine::gltf::accessor::Iter::<[f32; 3]>::new(
                prim.get(&Semantic::Positions).unwrap(),
                &get_buffer,
            )
            .unwrap()
            .collect();
            let window_values: Vec<f32> =
                engine::gltf::accessor::Iter::<f32>::new(window, &get_buffer)
                    .unwrap()
                    .collect();
            assert_eq!(positions.len(), window_values.len());
            assert!(!positions.is_empty());
            for (i, p) in positions.iter().enumerate() {
                let src = orig_positions
                    .iter()
                    .position(|q| q == p)
                    .expect("simplify keeps original vertex positions");
                assert_eq!(
                    window_values[i], orig_window[src],
                    "generated vertex {i} lost its _WINDOW value"
                );
            }
        }
    }
}
