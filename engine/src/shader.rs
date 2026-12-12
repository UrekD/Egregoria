#![allow(clippy::redundant_pattern_matching)]

use crate::wgpu::ShaderSource;
use common::FastMap;
use std::borrow::Cow;
use std::ops::Deref;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;
use wgpu::{Device, ShaderModule};

#[derive(Clone)]
pub struct CompiledModule(Arc<(ShaderModule, Vec<String>)>);

impl Deref for CompiledModule {
    type Target = ShaderModule;
    fn deref(&self) -> &Self::Target {
        &self.0 .0
    }
}

impl CompiledModule {
    pub fn get_deps(&self) -> &[String] {
        &self.0 .1
    }

    /// Test-only: wrap a module the test already created on its own device, so the
    /// headless water pipeline smoke test can feed `build_water_pipeline` a `CompiledModule`
    /// without going through `GfxContext`.
    #[cfg(test)]
    pub(crate) fn for_test(module: ShaderModule) -> Self {
        CompiledModule(Arc::new((module, vec![])))
    }
}

fn mk_module(data: String, device: &Device) -> ShaderModule {
    Device::create_shader_module(
        device,
        wgpu::ShaderModuleDescriptor {
            label: None,
            source: ShaderSource::Wgsl(Cow::Owned(data)),
        },
    )
}

/// if type isn't provided it will be detected by looking at extension
/// name shouldn't include "assets/shaders" or ".wgsl" extension. It will be added automatically
pub fn compile_shader(
    device: &Device,
    name: &str,
    defines: &FastMap<String, String>,
) -> CompiledModule {
    let t = Instant::now();
    defer!(log::info!(
        "compiling shader {} took {:?}",
        name,
        t.elapsed()
    ));
    let mut p = PathBuf::new();
    p.push("assets/shaders");
    p.push(format!("{name}.wgsl"));

    let mut source = std::fs::read_to_string(&p)
        .map_err(|e| {
            log::error!(
                "failed to read content of the shader {}: {}",
                p.to_string_lossy().into_owned(),
                e
            )
        })
        .unwrap();

    let mut deps = vec![];
    source = apply_ifdefs_and_imports(&p, defines, &source, &mut deps);

    let wgsl = mk_module(source, device);

    CompiledModule(Arc::new((wgsl, deps)))
}

/// apply_ifdefs updates the source taking into account #ifdef and #ifndef
/// syntax is as follow:
/// #ifdef <name> or #ifndef <name>
///   <code>
/// #else or #elif <name>
///  <code>
/// #endif
///
/// the ifdefs can be nested
fn apply_ifdefs_and_imports(
    base: &Path,
    defines: &FastMap<String, String>,
    src: &str,
    deps: &mut Vec<String>,
) -> String {
    // A stack of:
    // whether that nest level is true
    // whether we've seen a true yet in the if/elif chain
    let mut ifdef_stack: Vec<(bool, bool)> = vec![];

    src.lines()
        .map(|line| {
            let x = line.trim();
            if let Some(mut ifdef) = x.strip_prefix("#ifdef ") {
                ifdef = ifdef.trim();
                let should_execute = defines.contains_key(ifdef);
                ifdef_stack.push((should_execute, should_execute));
                return Cow::Borrowed("");
            }
            if let Some(mut ifndef) = x.strip_prefix("#ifndef ") {
                ifndef = ifndef.trim();
                let should_execute = !defines.contains_key(ifndef);
                ifdef_stack.push((should_execute, should_execute));
                return Cow::Borrowed("");
            }
            if let Some(_) = x.strip_prefix("#else") {
                let (val, has_true) = ifdef_stack.last_mut().unwrap();
                *val = !*val && !*has_true;
                return Cow::Borrowed("");
            }
            if let Some(mut elif) = x.strip_prefix("#elifdef ") {
                elif = elif.trim();
                let (val, has_true) = ifdef_stack.last_mut().unwrap();
                *val = !*val && defines.contains_key(elif);
                *has_true = *has_true || *val;
                return Cow::Borrowed("");
            }
            if let Some(_) = x.strip_prefix("#endif") {
                ifdef_stack.pop();
                return Cow::Borrowed("");
            }
            if ifdef_stack.iter().any(|(val, _)| !*val) {
                return Cow::Borrowed("");
            }
            if let Some(mut loc) = x.strip_prefix("#include \"") {
                loc = loc.strip_suffix('"').expect("include does not end with \"");
                deps.push(loc.to_string());
                let mut p = base.to_path_buf();
                p.pop();
                p.push(loc);
                let mut s = std::fs::read_to_string(&p)
                    .unwrap_or_else(|_| panic!("could not find included file {loc} for {base:?}"));
                s = apply_ifdefs_and_imports(&p, defines, &s, deps);
                return Cow::Owned(s);
            }
            Cow::Borrowed(line)
        })
        .collect::<Vec<_>>()
        .join("\n")
}

/// Preprocesses a shader the way `compile_shader` does, without a GPU. Shared with the
/// water pipeline smoke test, so the fixture is exactly what the engine feeds the GPU.
#[cfg(test)]
pub(crate) fn preprocess(name: &str, defines: &[&str]) -> String {
    let path = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../assets/shaders")).join(format!("{name}.wgsl"));
    let source = std::fs::read_to_string(&path).unwrap();
    let defines: FastMap<String, String> = defines
        .iter()
        .map(|d| (d.to_string(), String::new()))
        .collect();
    let mut deps = vec![];
    apply_ifdefs_and_imports(&path, &defines, &source, &mut deps)
}

#[cfg(test)]
mod tests {
    use super::preprocess;

    /// Parses and validates a preprocessed shader with naga, the same frontend wgpu uses.
    fn validate(name: &str, defines: &[&str]) {
        let source = preprocess(name, defines);
        let module = naga::front::wgsl::parse_str(&source)
            .unwrap_or_else(|e| panic!("{name} {defines:?}: parse error: {e:?}"));
        let mut validator = naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        );
        if let Err(e) = validator.validate(&module) {
            panic!("{name} {defines:?}: validation error: {e:?}");
        }
    }

    #[test]
    fn night_light_shaders_parse_and_validate() {
        // The NIGHT-1 window emissive rides these entry points; any WGSL error in the
        // attribute pass-through or the night lighting fails here, without a GPU.
        validate("lit_mesh.vert", &[]);
        validate("instanced_mesh.vert", &[]);
        validate("spritebatch.vert", &[]);
        validate("pixel.frag", &[]);
        validate("pixel.frag", &["SSAO", "FOG"]);
        validate("pixel.frag", &["OFFSCREEN_RENDER"]);
        validate("pixel.frag", &["SSAO", "FOG", "OFFSCREEN_RENDER"]);
        validate("heightmap/heightmap.frag", &[]);
    }

    /// PI-WATERVIS-1: every water.frag define combination the engine builds must parse
    /// and validate (naga), without a GPU: the plain surface (WATER_HIGH toggles the
    /// second normal layer and the sun specular) and the overview variant.
    #[test]
    fn water_frag_variants_parse_and_validate() {
        for defines in [
            &[] as &[&str],
            &["WATER_HIGH"],
            &["WATER_OVERVIEW"],
            &["WATER_HIGH", "WATER_OVERVIEW"],
        ] {
            validate("water.frag", defines);
        }
    }

    /// One vertex/fragment pairing the engine builds a pipeline from: the preprocessed
    /// vertex source, and the fragment source with its entry point - `None` for the
    /// fragment-less depth/shadow passes. wgpu 0.21 only validates the vertex/fragment
    /// interface when a fragment stage exists (wgpu-core 0.21.1 validation.rs), so the
    /// `None` entries need no match; they are listed to keep the inventory complete.
    fn pipeline_pairings() -> Vec<(String, String, Option<(String, &'static str)>)> {
        let mut out = vec![];
        let pixel_defines: [&[&str]; 4] = [
            &[],
            &["SSAO", "FOG"],
            &["OFFSCREEN_RENDER"],
            &["SSAO", "FOG", "OFFSCREEN_RENDER"],
        ];

        // MeshPipeline::build: lit/instanced verts x pixel.frag (all define combos) and
        // x alpha_discard.frag (the alpha-cutout depth/shadow pipeline), plus the
        // fragment-less depth prepass / shadow map for opaque materials.
        for vert in ["lit_mesh.vert", "instanced_mesh.vert"] {
            for defines in pixel_defines {
                out.push((
                    format!("{vert} x pixel.frag {defines:?}"),
                    preprocess(vert, &[]),
                    Some((preprocess("pixel.frag", defines), "frag")),
                ));
            }
            out.push((
                format!("{vert} x alpha_discard.frag"),
                preprocess(vert, &[]),
                Some((preprocess("alpha_discard.frag", &[]), "frag")),
            ));
            out.push((format!("{vert} depth pass"), preprocess(vert, &[]), None));
        }

        // SpritebatchPipeline: spritebatch.vert x pixel.frag.
        out.push((
            "spritebatch.vert x pixel.frag".to_string(),
            preprocess("spritebatch.vert", &[]),
            Some((preprocess("pixel.frag", &[]), "frag")),
        ));

        // WaterPipeline / WaterOverviewPipeline: lit_mesh.vert x water.frag (the real
        // file, preprocessed with the defines gfx.rs sets), plus the fragment-less
        // WaterDepthPipeline. WATER_HIGH does not change the interface but its branch
        // must still parse, so it is inventoried too.
        for defines in [
            &[] as &[&str],
            &["WATER_HIGH"],
            &["WATER_OVERVIEW"],
            &["WATER_HIGH", "WATER_OVERVIEW"],
        ] {
            out.push((
                format!("lit_mesh.vert x water.frag {defines:?}"),
                preprocess("lit_mesh.vert", &[]),
                Some((preprocess("water.frag", defines), "frag")),
            ));
        }
        out.push((
            "lit_mesh.vert water depth pass".to_string(),
            preprocess("lit_mesh.vert", &[]),
            None,
        ));

        // HeightmapPipeline: heightmap.vert x heightmap.frag, plus its depth pass.
        // The runtime define flags (gfx.rs: FOG, SSAO, TERRAIN_GRID, DEBUG,
        // FOG_DEBUG) reach this fragment stage, so its variants are inventoried too
        // (the review, finding: the inventory omits runtime variants).
        let heightmap_defines: [&[&str]; 7] = [
            &[],
            &["GROUND_OVERLAY"],
            &["DEBUG"],
            &["DEBUG", "SSAO"],
            &["TERRAIN_GRID"],
            &["FOG"],
            &["FOG", "FOG_DEBUG"],
        ];
        for defines in heightmap_defines {
            out.push((
                format!("heightmap.vert x heightmap.frag {defines:?}"),
                preprocess("heightmap/heightmap.vert", defines),
                Some((preprocess("heightmap/heightmap.frag", defines), "frag")),
            ));
        }
        out.push((
            "heightmap.vert depth pass".to_string(),
            preprocess("heightmap/heightmap.vert", &[]),
            None,
        ));

        // The cubemap passes: to_cubemap.vert x the three atmosphere/pbr frags.
        for frag in [
            "atmosphere_cubemap.frag",
            "pbr/convolute_diffuse_irradiance.frag",
            "pbr/specular_prefilter.frag",
        ] {
            out.push((
                format!("to_cubemap.vert x {frag}"),
                preprocess("to_cubemap.vert", &[]),
                Some((preprocess(frag, &[]), "frag")),
            ));
        }

        // Single-module fullscreen passes: vert + frag entry points in one source.
        // `pbr/brdf_convolution` (make_split_sum_brdf_lut in passes/pbr.rs) is one of
        // them - the review, finding: the inventory omits the BRDF convolution.
        for (module, frag_entry) in [
            ("background", "frag"),
            ("ssao", "frag"),
            ("fog", "frag"),
            ("mipmap", "frag"),
            ("pbr/brdf_convolution", "frag"),
            ("heightmap/calc_normals", "calc_normals"),
            ("heightmap/resample", "downsample"),
            ("heightmap/resample", "upsample"),
            ("ui_blur", "downscale"),
            ("ui_blur", "upscale"),
            ("ui_blur", "upscale_deband"),
        ] {
            let src = preprocess(module, &[]);
            out.push((
                format!("{module} x {frag_entry}"),
                src.clone(),
                Some((src, frag_entry)),
            ));
        }

        out
    }

    /// A stable signature of an inter-stage type: only scalars and vectors/matrices of
    /// them occur between the vertex and fragment stages.
    fn type_sig(module: &naga::Module, ty: naga::Handle<naga::Type>) -> String {
        use naga::TypeInner;
        match &module.types[ty].inner {
            TypeInner::Scalar(scalar) => format!("{:?}", scalar.kind),
            // VectorSize/`Matrix` dims are `repr(u8)` enums of their component count.
            TypeInner::Vector { size, scalar } => format!("vec{}{:?}", *size as u8, scalar.kind),
            TypeInner::Matrix { columns, rows, .. } => {
                format!("mat{}x{}", *columns as u8, *rows as u8)
            }
            other => format!("{other:?}"),
        }
    }

    /// Collects the inter-stage locations of one entry point: `Location`-bound
    /// arguments/results, expanding struct types into their members (the way wgpu-core
    /// 0.21 does when it builds the stage interface), with their interpolation and
    /// sampling qualifiers (the review, finding: reflection ignores them; wgpu-core
    /// 0.21 rejects an interpolation/sampling mismatch between the stages).
    fn stage_locations(
        module: &naga::Module,
        entry: &str,
        stage: naga::ShaderStage,
        result: bool,
    ) -> Vec<(u32, naga::Handle<naga::Type>, Option<naga::Interpolation>, Option<naga::Sampling>)> {
        let ep = module
            .entry_points
            .iter()
            .find(|e| e.name == entry && e.stage == stage)
            .unwrap_or_else(|| panic!("entry point {entry:?} ({stage:?}) not found"));
        let mut out = vec![];
        fn collect(
            module: &naga::Module,
            out: &mut Vec<(
                u32,
                naga::Handle<naga::Type>,
                Option<naga::Interpolation>,
                Option<naga::Sampling>,
            )>,
            binding: Option<&naga::Binding>,
            ty: naga::Handle<naga::Type>,
        ) {
            if let Some(naga::Binding::Location {
                location,
                interpolation,
                sampling,
                ..
            }) = binding
            {
                out.push((*location, ty, *interpolation, *sampling));
            }
            if let naga::TypeInner::Struct { members, .. } = &module.types[ty].inner {
                for member in members {
                    collect(module, out, member.binding.as_ref(), member.ty);
                }
            }
        }
        if result {
            if let Some(ref res) = ep.function.result {
                collect(module, &mut out, res.binding.as_ref(), res.ty);
            }
        } else {
            for arg in &ep.function.arguments {
                collect(module, &mut out, arg.binding.as_ref(), arg.ty);
            }
        }
        out
    }

    /// Every vertex/fragment pairing the engine builds must have a compatible
    /// interface: each vertex output at a location is consumed by a same-type fragment
    /// input there, and vice versa. wgpu 0.21 rejects pipelines whose fragment stage
    /// leaves a vertex output unconsumed (no `SHADER_UNUSED_VERTEX_OUTPUT`), which the
    /// per-module validation above cannot see.
    #[test]
    fn every_vertex_fragment_pairing_has_a_compatible_interface() {
        let pairings = pipeline_pairings();
        assert!(
            pairings.len() > 20,
            "only {} pairings inventoried",
            pairings.len()
        );
        for (label, vert_src, frag) in pairings {
            let Some((frag_src, frag_entry)) = frag else {
                continue; // fragment-less depth pass: no interface to check
            };
            let vert = naga::front::wgsl::parse_str(&vert_src)
                .unwrap_or_else(|e| panic!("{label}: vertex parse error: {e:?}"));
            let fragm = naga::front::wgsl::parse_str(&frag_src)
                .unwrap_or_else(|e| panic!("{label}: fragment parse error: {e:?}"));
            // The design's explicit comparison (WATERVIS-1 review): the mesh vertex
            // shaders must consume `MeshVertex::desc()` attribute for attribute — the
            // engine binds that desc as the vertex layout for every mesh and water
            // pipeline. Instanced meshes add their per-instance inputs (locations 5-7,
            // second buffer) on top of the same desc.
            let is_lit_mesh = vert_src == preprocess("lit_mesh.vert", &[]);
            if is_lit_mesh || vert_src == preprocess("instanced_mesh.vert", &[]) {
                let desc = crate::MeshVertex::desc();
                let args = stage_locations(&vert, "vert", naga::ShaderStage::Vertex, false);
                for attr in desc.attributes {
                    let (_, ty, _, _) = args
                        .iter()
                        .find(|(location, _, _, _)| *location == attr.shader_location)
                        .unwrap_or_else(|| {
                            panic!(
                                "{label}: MeshVertex::desc() @location({}) has no vertex input",
                                attr.shader_location
                            )
                        });
                    let expected = match attr.format {
                        crate::wgpu::VertexFormat::Float32x2 => "vec2Float",
                        crate::wgpu::VertexFormat::Float32x3 => "vec3Float",
                        crate::wgpu::VertexFormat::Float32x4 => "vec4Float",
                        other => panic!("{label}: unsupported vertex format {other:?}"),
                    };
                    assert_eq!(
                        type_sig(&vert, *ty),
                        expected,
                        "{label}: MeshVertex::desc() @location({}) format mismatch",
                        attr.shader_location
                    );
                }
                if is_lit_mesh {
                    assert_eq!(
                        args.len(),
                        desc.attributes.len(),
                        "{label}: lit_mesh.vert has inputs beyond MeshVertex::desc()"
                    );
                }
            }
            let vouts = stage_locations(&vert, "vert", naga::ShaderStage::Vertex, true);
            let fins = stage_locations(&fragm, frag_entry, naga::ShaderStage::Fragment, false);
            for (loc, vty, vinterp, vsamp) in &vouts {
                let (_, fty, fintrop, fsamp) = fins
                    .iter()
                    .find(|(l, _, _, _)| l == loc)
                    .unwrap_or_else(|| {
                        panic!(
                            "{label}: vertex output @location({loc}) is not consumed by the fragment stage"
                        )
                    });
                assert_eq!(
                    type_sig(&vert, *vty),
                    type_sig(&fragm, *fty),
                    "{label}: @location({loc}) type mismatch"
                );
                assert_eq!(
                    vinterp, fintrop,
                    "{label}: @location({loc}) interpolation mismatch"
                );
                assert_eq!(vsamp, fsamp, "{label}: @location({loc}) sampling mismatch");
            }
            for (loc, fty, fintrop, fsamp) in &fins {
                let (_, vty, vinterp, vsamp) = vouts
                    .iter()
                    .find(|(l, _, _, _)| l == loc)
                    .unwrap_or_else(|| {
                        panic!("{label}: fragment input @location({loc}) has no vertex output")
                    });
                assert_eq!(
                    type_sig(&fragm, *fty),
                    type_sig(&vert, *vty),
                    "{label}: @location({loc}) type mismatch"
                );
                assert_eq!(
                    fintrop, vinterp,
                    "{label}: @location({loc}) interpolation mismatch"
                );
                assert_eq!(fsamp, vsamp, "{label}: @location({loc}) sampling mismatch");
            }
        }
    }
}
