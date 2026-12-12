use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};

use crate::{
    CompiledModule, Drawable, GfxContext, Mesh, MeshBuilder, MeshVertex, PipelineBuilder,
    PipelineKey, Texture, TextureBuilder, TL,
};
use geom::Matrix4;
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
                        .map_or(&gfx.water_bg, |field| field.bind_group(gfx))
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

#[cfg(test)]
mod tests {
    use super::*;
    use wgpu::{
        Backends, Instance, InstanceDescriptor, InstanceFlags, PowerPreference,
        RequestAdapterOptions, ShaderModuleDescriptor, ShaderSource,
    };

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

    /// A window-less device: prefer lavapipe (software Vulkan) when the ICD is present,
    /// then any Vulkan/GL adapter. Fails loudly when the machine has neither, so the
    /// smoke test cannot silently skip.
    fn headless_device() -> wgpu::Device {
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
        .0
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
        let device = headless_device();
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
}