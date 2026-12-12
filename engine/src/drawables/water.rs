use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};

use crate::{
    CompiledModule, Drawable, GfxContext, Mesh, MeshBuilder, MeshVertex, PipelineBuilder,
    PipelineKey, Texture, TextureBuilder, TL,
};
use geom::Matrix4;
#[cfg(any(test, feature = "test-util"))]
use wgpu::{
    Backends, Instance, InstanceDescriptor, InstanceFlags, PowerPreference, RequestAdapterOptions,
};
use wgpu::{RenderPass, RenderPipeline};

#[derive(Clone)]
pub struct Water {
    mesh: Arc<WaterMesh>,
    n_indices: u32,
    overview: Option<Arc<WaterOverviewAtlas>>,
    field: Option<Arc<WaterFieldAtlas>>,
}

struct WaterMesh {
    prepared: Mutex<Option<MeshBuilder<false>>>,
    uploaded: OnceLock<Option<Mesh>>,
}

/// CPU-staged water coverage. Texture allocation and region writes run when the
/// engine records the water pass, after the native simulation guard is released.
pub struct WaterOverviewAtlas {
    size: [u32; 2],
    region_side: u32,
    pending: Mutex<BTreeMap<[u32; 2], Vec<u8>>>,
    gpu: OnceLock<(Texture, wgpu::BindGroup)>,
}

/// PI-WATERVIS-1: CPU-staged per-tile water field (one texel per water tile:
/// R = depth, G = shore flag, B/A = flow vector), same dirty-region upload and
/// allocation-after-the-sim-guard lifecycle as `WaterOverviewAtlas`.
pub struct WaterFieldAtlas {
    size: [u32; 2],
    region_side: u32,
    pending: Mutex<BTreeMap<[u32; 2], Vec<u8>>>,
    gpu: OnceLock<(Texture, wgpu::BindGroup)>,
}

macro_rules! staged_atlas {
    ($name:ident, $pipeline:expr) => {
        impl $name {
            pub fn new(size: [u32; 2], region_side: u32) -> Self {
                Self {
                    size,
                    region_side,
                    pending: Mutex::default(),
                    gpu: OnceLock::new(),
                }
            }

            pub fn stage(&self, origin: [u32; 2], rgba: Vec<u8>) {
                debug_assert_eq!(rgba.len(), (self.region_side.pow(2) * 4) as usize);
                self.pending.lock().unwrap().insert(origin, rgba);
            }

            /// Whether recording a water draw can allocate or write the atlas.
            pub fn needs_upload(&self) -> bool {
                self.gpu.get().is_none() || !self.pending.lock().unwrap().is_empty()
            }

            /// Test hook (engine `test-util` feature): allocates the GPU texture and a
            /// bind group without a live `GfxContext`, so a headless caller can bring the
            /// atlas to the uploaded state. The layout is structurally identical to the
            /// water pipeline's group 2 (one float texture + sampler pair).
            #[cfg(feature = "test-util")]
            pub fn mark_uploaded_for_test(&self, device: &wgpu::Device) {
                let texture = TextureBuilder::empty(
                    self.size[0],
                    self.size[1],
                    1,
                    wgpu::TextureFormat::Rgba8Unorm,
                )
                .with_label(stringify!($name))
                .with_usage(
                    wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                )
                .build_no_queue(device);
                let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                    label: Some(concat!(stringify!($name), " test layout")),
                    entries: &[wgpu::BindGroupLayoutEntry {
                        binding: 0,
                        visibility: wgpu::ShaderStages::FRAGMENT,
                        ty: wgpu::BindingType::Texture {
                            sample_type: wgpu::TextureSampleType::Float { filterable: true },
                            view_dimension: wgpu::TextureViewDimension::D2,
                            multisampled: false,
                        },
                        count: None,
                    }],
                });
                let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: None,
                    layout: &layout,
                    entries: &[wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&texture.view),
                    }],
                });
                let _ = self.gpu.set((texture, group));
            }

            #[cfg(test)]
            fn pending_bytes(&self) -> usize {
                self.pending.lock().unwrap().values().map(Vec::len).sum()
            }

            fn bind_group(&self, gfx: &GfxContext) -> &wgpu::BindGroup {
                let (texture, group) = self.gpu.get_or_init(|| {
                    let texture = TextureBuilder::empty(
                        self.size[0],
                        self.size[1],
                        1,
                        wgpu::TextureFormat::Rgba8Unorm,
                    )
                    .with_label(stringify!($name))
                    .with_usage(wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST)
                    .build_no_queue(&gfx.device);
                    let layout = gfx.get_pipeline($pipeline).get_bind_group_layout(2);
                    let group = Texture::multi_bindgroup(&[&texture], &gfx.device, &layout);
                    (texture, group)
                });
                let side = self.region_side;
                for ([x, y], rgba) in std::mem::take(&mut *self.pending.lock().unwrap()) {
                    gfx.queue.write_texture(
                        wgpu::ImageCopyTexture {
                            texture: &texture.texture,
                            mip_level: 0,
                            origin: wgpu::Origin3d { x, y, z: 0 },
                            aspect: wgpu::TextureAspect::All,
                        },
                        &rgba,
                        wgpu::ImageDataLayout {
                            offset: 0,
                            bytes_per_row: Some(side * 4),
                            rows_per_image: Some(side),
                        },
                        wgpu::Extent3d {
                            width: side,
                            height: side,
                            depth_or_array_layers: 1,
                        },
                    );
                }
                group
            }
        }
    };
}

staged_atlas!(WaterOverviewAtlas, WaterOverviewPipeline);
staged_atlas!(WaterFieldAtlas, WaterPipeline);

/// The zero-depth group-2 fallback for `Water::draw` (WATERVIS-1 review, MEDIUM): a 1x1
/// zero-filled Rgba8Unorm texture bound as the single texture/sampler pair the water
/// pipeline's group 2 expects. `Water::prepare` is public and may leave both atlases
/// absent; binding the three-pair group 3 there fails bind-group validation, so the
/// fallback reads zero depth instead. `GfxContext` builds it once per framebuffer
/// update; the headless draw test below exercises the same constructor.
pub(crate) fn water_zero_depth_group(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
) -> wgpu::BindGroup {
    let texture = TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Rgba8Unorm)
        .with_srgb(false)
        .with_label("water zero-depth fallback")
        .with_usage(wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST)
        .build_no_queue(device);
    queue.write_texture(
        wgpu::ImageCopyTexture {
            texture: &texture.texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        &[0u8; 4],
        wgpu::ImageDataLayout {
            offset: 0,
            bytes_per_row: Some(4),
            rows_per_image: None,
        },
        wgpu::Extent3d {
            width: 1,
            height: 1,
            depth_or_array_layers: 1,
        },
    );
    Texture::multi_bindgroup(&[&texture], device, layout)
}

#[derive(Hash)]
pub struct WaterPipeline;

#[derive(Hash)]
struct WaterOverviewPipeline;

#[derive(Hash)]
struct WaterDepthPipeline;

/// The slice of `GfxContext` the water pipelines need. `PipelineKey::build` passes it
/// from a live context; the headless smoke test assembles the same inputs on a
/// window-less device so a broken water pipeline fails in CI, not in a launch.
pub(crate) struct WaterPipelineInputs<'a> {
    pub device: &'a wgpu::Device,
    pub samples: u32,
    pub format: wgpu::TextureFormat,
    pub params_layout: &'a wgpu::BindGroupLayout,
}

impl PipelineKey for WaterDepthPipeline {
    fn build(
        &self,
        gfx: &GfxContext,
        mut mk_module: impl FnMut(&str, &[&str]) -> CompiledModule,
    ) -> RenderPipeline {
        let vert = mk_module("lit_mesh.vert", &[]);
        crate::gfx::mk_depth_pipeline(
            &gfx.device,
            gfx.samples,
            &[MeshVertex::desc()],
            &vert,
            None,
            false,
            &[&gfx.render_params.layout],
        )
    }
}

impl Water {
    pub fn prepare(mesh: MeshBuilder<false>) -> Self {
        Self {
            n_indices: mesh.lods()[0].n_indices as u32,
            overview: None,
            field: None,
            mesh: Arc::new(WaterMesh {
                prepared: Mutex::new(Some(mesh)),
                uploaded: OnceLock::new(),
            }),
        }
    }

    pub fn with_overview(mut self, overview: Option<&Arc<WaterOverviewAtlas>>) -> Self {
        self.overview = overview.cloned();
        self
    }

    pub fn with_field(mut self, field: Option<&Arc<WaterFieldAtlas>>) -> Self {
        self.field = field.cloned();
        self
    }

    fn draw_mesh<'a>(&'a self, gfx: &'a GfxContext, rp: &mut RenderPass<'a>) -> bool {
        // The engine records passes after the game releases its simulation read lock.
        let mesh = self
            .mesh
            .uploaded
            .get_or_init(|| self.mesh.prepared.lock().unwrap().take()?.build(gfx));
        let Some(mesh) = mesh else { return false };
        rp.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
        rp.set_index_buffer(mesh.index_buffer.slice(..), wgpu::IndexFormat::Uint32);
        rp.draw_indexed(0..self.n_indices, 0, 0..1);
        true
    }
}

impl PipelineKey for WaterPipeline {
    fn build(
        &self,
        gfx: &GfxContext,
        mut mk_module: impl FnMut(&str, &[&str]) -> CompiledModule,
    ) -> RenderPipeline {
        let inputs = WaterPipelineInputs {
            device: &gfx.device,
            samples: gfx.samples,
            format: gfx.sc_desc.format,
            params_layout: &gfx.render_params.layout,
        };
        build_water_pipeline(
            &inputs,
            &mk_module("lit_mesh.vert", &[]),
            &mk_module("water.frag", &[]),
        )
    }
}

impl PipelineKey for WaterOverviewPipeline {
    fn build(
        &self,
        gfx: &GfxContext,
        mut mk_module: impl FnMut(&str, &[&str]) -> CompiledModule,
    ) -> RenderPipeline {
        let inputs = WaterPipelineInputs {
            device: &gfx.device,
            samples: gfx.samples,
            format: gfx.sc_desc.format,
            params_layout: &gfx.render_params.layout,
        };
        build_water_pipeline(
            &inputs,
            &mk_module("lit_mesh.vert", &[]),
            &mk_module("water.frag", &["WATER_OVERVIEW"]),
        )
    }
}

/// Builds the water surface pipeline from `assets/shaders/water.frag.wgsl` (preprocessed
/// by the caller with the WATER_OVERVIEW / WATER_HIGH defines) paired with the shared
/// `lit_mesh.vert`. GfxContext rebuilds the fog+normal bind group from slot 3 when its
/// framebuffers change; slot 3 carries the fog binding plus the two tiling normal maps.
fn build_water_pipeline(
    inputs: &WaterPipelineInputs<'_>,
    vert: &CompiledModule,
    frag: &CompiledModule,
) -> RenderPipeline {
    let float_texture = Texture::bindgroup_layout(&inputs.device, [TL::Float]);
    let depth_texture = Texture::bindgroup_layout(
        &inputs.device,
        [if inputs.samples > 1 {
            TL::NonfilterableFloatMultisampled
        } else {
            TL::NonfilterableFloat
        }],
    );
    // Group 3 carries the fog binding plus the two tiling normal maps (three texture+sampler
    // pairs). Keeping them in groups 0-3 stays within the device's max_bind_groups = 4.
    let fog_and_normals =
        Texture::bindgroup_layout(&inputs.device, [TL::Float, TL::Float, TL::Float]);
    PipelineBuilder::color(
        "water",
        &[inputs.params_layout, &depth_texture, &float_texture, &fog_and_normals],
        &[MeshVertex::desc()],
        vert,
        frag,
        inputs.format,
    )
    .with_samples(inputs.samples)
    .build(inputs.device)
}

impl Drawable for Water {
    fn draw<'a>(&'a self, gfx: &'a GfxContext, rp: &mut RenderPass<'a>) {
        let atlas = self.overview.as_ref();
        if atlas.is_some() {
            rp.set_pipeline(gfx.get_pipeline(WaterOverviewPipeline));
        } else {
            rp.set_pipeline(gfx.get_pipeline(WaterPipeline));
        }
        rp.set_bind_group(0, &gfx.render_params.bg, &[]);
        rp.set_bind_group(1, &gfx.fbos.depth_bg, &[]);
        rp.set_bind_group(
            2,
            atlas.map_or_else(
                || {
                    self.field
                        .as_ref()
                        .map_or(&gfx.water_empty_bg, |field| field.bind_group(gfx))
                },
                |atlas| atlas.bind_group(gfx),
            ),
            &[],
        );
        rp.set_bind_group(3, &gfx.water_bg, &[]);
        if self.draw_mesh(gfx, rp) {
            gfx.perf.drawcall(self.n_indices / 3);
        }
    }

    fn draw_depth<'a>(
        &'a self,
        gfx: &'a GfxContext,
        rp: &mut RenderPass<'a>,
        shadow_cascade: Option<&Matrix4>,
    ) {
        if shadow_cascade.is_some() {
            return;
        }
        rp.set_pipeline(gfx.get_pipeline(WaterDepthPipeline));
        rp.set_bind_group(0, &gfx.render_params.bg, &[]);
        if self.draw_mesh(gfx, rp) {
            gfx.perf.depth_drawcall(self.n_indices / 3, false);
        }
    }
}

/// A window-less device (+ its queue): prefer lavapipe (software Vulkan) when the
/// ICD is present, then any Vulkan/GL adapter. Fails loudly when the machine has
/// neither, so the smoke test cannot silently skip.
#[cfg(any(test, feature = "test-util"))]
fn headless_device() -> (wgpu::Device, wgpu::Queue) {
    let lvp = "/usr/share/vulkan/icd.d/lvp_icd.json";
    if std::path::Path::new(lvp).exists() {
        std::env::set_var("VK_ICD_FILENAMES", lvp);
    }
    let instance = Instance::new(InstanceDescriptor {
        backends: Backends::VULKAN | Backends::GL,
        dx12_shader_compiler: Default::default(),
        flags: InstanceFlags::empty(),
        gles_minor_version: wgpu::Gles3MinorVersion::Automatic,
    });
    let adapter = pollster::block_on(
        instance.request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::LowPower,
            force_fallback_adapter: false,
            compatible_surface: None,
        }),
    )
    .expect("no headless adapter: install lavapipe for software Vulkan");
    pollster::block_on(
        adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: None,
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::default(),
            },
            None,
        ),
    )
    .expect("headless device request failed")
}

/// A window-less device (+ its queue) for headless draw tests. Public under the
/// `test-util` feature for downstream crates (e.g. native_app's water deferral test).
#[cfg(feature = "test-util")]
pub fn headless_test_device() -> (wgpu::Device, wgpu::Queue) {
    headless_device()
}

#[cfg(test)]
mod tests {
    use super::*;
    use wgpu::{util::DeviceExt, ShaderModuleDescriptor, ShaderSource};

    #[test]
    fn water_w4_atlas_writes_only_the_latest_dirty_regions() {
        let atlas = WaterOverviewAtlas::new([640, 640], 8);
        atlas.stage([8, 0], vec![255; 256]);
        atlas.stage([16, 0], vec![255; 256]);
        atlas.stage([8, 0], vec![0; 256]);
        assert_eq!(atlas.pending_bytes(), 512);
        assert_eq!(atlas.pending.lock().unwrap()[&[8, 0]], vec![0; 256]);
        assert!(atlas.gpu.get().is_none());
    }

    #[test]
    fn water_field_atlas_writes_only_the_latest_dirty_regions() {
        let atlas = WaterFieldAtlas::new([64, 64], 32);
        atlas.stage([0, 0], vec![7; 32 * 32 * 4]);
        atlas.stage([32, 0], vec![9; 32 * 32 * 4]);
        atlas.stage([0, 0], vec![1; 32 * 32 * 4]);
        assert_eq!(atlas.pending_bytes(), 2 * 32 * 32 * 4);
        assert_eq!(
            atlas.pending.lock().unwrap()[&[0, 0]],
            vec![1; 32 * 32 * 4]
        );
        assert!(atlas.needs_upload());
        assert!(atlas.gpu.get().is_none());
    }

    fn test_module(device: &wgpu::Device, source: String, label: &'static str) -> CompiledModule {
        let module = device.create_shader_module(ShaderModuleDescriptor {
            label: Some(label),
            source: ShaderSource::Wgsl(source.into()),
        });
        CompiledModule::for_test(module)
    }

    /// The NIGHT-1 lesson, stage 1: every water pipeline must be creatable on a
    /// window-less device. `PipelineKey::build` runs the same `build_water_pipeline` /
    /// `mk_depth_pipeline` code, with the real preprocessed shader sources.
    #[test]
    fn water_pipelines_build_on_a_headless_device() {
        let (device, _queue) = headless_device();
        let params: crate::Uniform<crate::RenderParams> =
            crate::Uniform::new(Default::default(), &device);
        let inputs = WaterPipelineInputs {
            device: &device,
            samples: 1,
            format: wgpu::TextureFormat::Bgra8Unorm,
            params_layout: &params.layout,
        };
        let vert = test_module(
            &device,
            crate::shader::preprocess("lit_mesh.vert", &[]),
            "lit_mesh.vert (test)",
        );
        let surface = test_module(
            &device,
            crate::shader::preprocess("water.frag", &["WATER_HIGH"]),
            "water.frag (test)",
        );
        let overview = test_module(
            &device,
            crate::shader::preprocess("water.frag", &["WATER_OVERVIEW"]),
            "water.frag overview (test)",
        );

        let _ = build_water_pipeline(&inputs, &vert, &surface);
        let _ = build_water_pipeline(&inputs, &vert, &overview);
        let _ = crate::gfx::mk_depth_pipeline(
            &device,
            1,
            &[MeshVertex::desc()],
            &vert,
            None,
            false,
            &[&params.layout],
        );
    }

    /// WATERVIS-1 review (HIGH): both tiling normal maps must load with the linear
    /// format — the shader applies the signed remap itself, and an sRGB decode shifts
    /// the measured mean XY from ~(0, 0) to ~(-0.47, -0.47), biasing fresnel and sun
    /// highlights toward one direction.
    #[test]
    fn water_normal_maps_load_linear_with_centered_normals() {
        // `MipmapGenerator::new` and the PNG loads resolve `assets/...` cwd-relative
        // (unlike `preprocess`, which uses an absolute CARGO_MANIFEST_DIR path), so run
        // from the repo root. The engine's own tests use absolute paths, so this chdir is
        // safe for the parallel test run.
        std::env::set_current_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/.."))
            .expect("chdir to repo root");
        let (device, queue) = headless_device();
        let mipmap_gen = crate::MipmapGenerator::new(&device);
        for path in [
            "assets/sprites/water_normal_a.png",
            "assets/sprites/water_normal_b.png",
        ] {
            let tex = GfxContext::build_texture(
                &device,
                &queue,
                &mipmap_gen,
                std::path::Path::new(path),
                "water normal (test)",
                false,
            )
            .expect("normal map loads");
            assert_eq!(
                tex.format,
                wgpu::TextureFormat::Rgba8Unorm,
                "{path}: must load with the linear format, not the sRGB decode"
            );
            // The generated normals are centred: the signed mean of the raw bytes' R/G
            // is ~(0, 0); the sRGB decode shifts it to ~(-0.47, -0.47).
            let (bytes, _, _) = Texture::read_image(path).expect("read_image");
            let (mut sx, mut sy) = (0.0f64, 0.0f64);
            for px in bytes.chunks_exact(4) {
                sx += px[0] as f64 / 127.0 - 1.0;
                sy += px[1] as f64 / 127.0 - 1.0;
            }
            let n = (bytes.len() / 4) as f64;
            assert!(
                (sx / n).abs() < 0.05 && (sy / n).abs() < 0.05,
                "{path}: decoded mean XY ({:.3}, {:.3}) is not centred",
                sx / n,
                sy / n
            );
        }
    }

    /// WATERVIS-1 review (MEDIUM): a prepared water mesh with neither atlas must still
    /// draw — group 2 gets the 1x1 zero-depth fallback instead of the three-pair group
    /// 3. This exercises the actual draw; pipeline creation never exercises it.
    #[test]
    fn water_draws_with_the_zero_depth_fallback_on_a_headless_device() {
        let (device, queue) = headless_device();
        let params: crate::Uniform<crate::RenderParams> =
            crate::Uniform::new(Default::default(), &device);
        let inputs = WaterPipelineInputs {
            device: &device,
            samples: 1,
            format: wgpu::TextureFormat::Bgra8Unorm,
            params_layout: &params.layout,
        };
        let vert = test_module(
            &device,
            crate::shader::preprocess("lit_mesh.vert", &[]),
            "lit_mesh.vert (draw test)",
        );
        let frag = test_module(
            &device,
            crate::shader::preprocess("water.frag", &[]),
            "water.frag (draw test)",
        );
        let pipeline = build_water_pipeline(&inputs, &vert, &frag);

        // The same bind groups `Water::draw` receives from `GfxContext`. The depth
        // attachment and the depth-sampling bind group must be distinct textures: wgpu
        // forbids sampling a texture that is also a DEPTH_STENCIL_WRITE attachment in the
        // same render pass.
        let depth_attach = TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Depth32Float)
            .with_label("depth attachment (draw test)")
            .with_usage(wgpu::TextureUsages::RENDER_ATTACHMENT)
            .build_no_queue(&device);
        let depth_sample = TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Depth32Float)
            .with_label("depth sample (draw test)")
            .with_usage(wgpu::TextureUsages::TEXTURE_BINDING)
            .build_no_queue(&device);
        let depth_bg = Texture::multi_bindgroup(
            &[&depth_sample],
            &device,
            &Texture::bindgroup_layout(&device, [TL::NonfilterableFloat]),
        );
        let zero_depth =
            water_zero_depth_group(&device, &queue, &pipeline.get_bind_group_layout(2));
        let placeholders = [
            TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Rgba8Unorm)
                .with_label("fog (draw test)")
                .build_no_queue(&device),
            TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Rgba8Unorm)
                .with_label("normal a (draw test)")
                .build_no_queue(&device),
            TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Rgba8Unorm)
                .with_label("normal b (draw test)")
                .build_no_queue(&device),
        ];
        let fog_normals_bg = Texture::multi_bindgroup(
            &[&placeholders[0], &placeholders[1], &placeholders[2]],
            &device,
            &pipeline.get_bind_group_layout(3),
        );

        // A minimal water quad on the real vertex layout.
        let vertices: Vec<MeshVertex> = [
            geom::vec2(0.0, 0.0),
            geom::vec2(64.0, 0.0),
            geom::vec2(64.0, 64.0),
            geom::vec2(0.0, 64.0),
        ]
        .map(|p| MeshVertex {
            position: p.z(8.0).into(),
            ..MeshVertex::default()
        })
        .to_vec();
        let vbuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("water quad vertices"),
            contents: bytemuck::cast_slice(&vertices),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let ibuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("water quad indices"),
            contents: bytemuck::cast_slice(&[0u32, 1, 2, 2, 3, 0]),
            usage: wgpu::BufferUsages::INDEX,
        });
        let target = TextureBuilder::empty(1, 1, 1, wgpu::TextureFormat::Bgra8Unorm)
            .with_label("water draw target")
            .build_no_queue(&device);
        let mut encoder =
            device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
        {
            let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("water zero-depth fallback draw"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &target.view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &depth_attach.view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            rp.set_pipeline(&pipeline);
            rp.set_bind_group(0, &params.bg, &[]);
            rp.set_bind_group(1, &depth_bg, &[]);
            // The fix under test: the atlas-less draw binds the zero-depth fallback.
            rp.set_bind_group(2, &zero_depth, &[]);
            rp.set_bind_group(3, &fog_normals_bg, &[]);
            rp.set_vertex_buffer(0, vbuf.slice(..));
            rp.set_index_buffer(ibuf.slice(..), wgpu::IndexFormat::Uint32);
            rp.draw_indexed(0..6, 0, 0..1);
        }
        queue.submit(Some(encoder.finish()));
        device.poll(wgpu::Maintain::Wait);
    }
}