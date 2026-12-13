use crate::frame_profile::{FrameProfile, GpuPass};
use crate::pbuffer::PBuffer;
use crate::{compile_shader, Texture, TextureBuilder};
use common::FastMap;
use geom::Vec3;
use ordered_float::OrderedFloat;
use std::borrow::Cow;
use wgpu::{
    BufferUsages, CommandEncoder, ComputePassDescriptor, ComputePassTimestampWrites, Device,
    Queue, TextureFormat, TextureUsages,
};

/// Zeroes both lightmap storage textures; bound through the same layout as the
/// lamp update pass (`texture_write_bg`).
const CLEAR_WGSL: &str = r#"
@group(0) @binding(0) var light_tex:   texture_storage_2d<rgba32uint, write>;
@group(0) @binding(1) var light_tex_2: texture_storage_2d<rgba32uint, write>;

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    textureStore(light_tex, vec2<i32>(id.xy), vec4<u32>(0u));
    textureStore(light_tex_2, vec2<i32>(id.xy), vec4<u32>(0u));
}
"#;

#[derive(Clone, Copy, Debug)]
#[repr(transparent)]
struct EncodedLight(u32);

impl EncodedLight {
    fn encode(chunk_origin: Vec3, light: Vec3) -> Self {
        let diff = light - chunk_origin;
        let chunk_space = (diff + Vec3::splat(LampLights::LIGHTCHUNK_SIZE as f32))
            / (3 * LampLights::LIGHTCHUNK_SIZE) as f32;
        let x = ((chunk_space.x * (1 << 12) as f32) as u32).min((1 << 12) - 1);
        let y = ((chunk_space.y * (1 << 12) as f32) as u32).min((1 << 12) - 1);
        let z = ((chunk_space.z * (1 << 8) as f32) as u32).min((1 << 8) - 1);
        let v = (x << 20) | (y << 8) | z;
        if v == 0 {
            return Self(1);
        }
        Self(v)
    }
}

pub type LightChunkID = (u16, u16);

#[derive(Copy, Clone)]
#[repr(C)]
struct LightChunkUpdate {
    lights: [EncodedLight; 4],
    lights2: [EncodedLight; 4],
    x: u32,
    y: u32,
    _pad: (u32, u32), // lights (vec4) is 16 bytes aligned
}

u8slice_impl!(LightChunkUpdate);

pub struct LampLights {
    pub(crate) lightdata: Texture,
    pub(crate) lightdata2: Texture,
    pending_changes: Vec<LightChunkUpdate>,
    changes_buffer: PBuffer,
    buffer_layout: wgpu::BindGroupLayout,
    texture_write_bg: wgpu::BindGroup,
    texture_write_pipeline: wgpu::ComputePipeline,
    clear_pipeline: wgpu::ComputePipeline,
}

impl LampLights {
    pub const LIGHTCHUNK_SIZE: u32 = 32; // in meters, side length of a light chunk, can contain at most 4 lights
    // Covers the full native map bound (simulation::map::MAX_NATIVE_LAND_SIDE = 80 chunks of
    // 512 m); a smaller lightmap clamps edge lamps into the last light chunk.
    pub const MAP_SIZE: u32 = 80 * 512; // in meters, side length of the map
    pub const LIGHTMAP_SIZE: u32 = Self::MAP_SIZE / Self::LIGHTCHUNK_SIZE; // in light chunks

    pub fn new(device: &Device, queue: &Queue) -> Self {
        let lightdata = TextureBuilder::empty(
            Self::LIGHTMAP_SIZE,
            Self::LIGHTMAP_SIZE,
            1,
            TextureFormat::Rgba32Uint,
        )
        .with_label("lightdata")
        .with_sampler(Texture::nearest_sampler())
        .with_srgb(false)
        .with_usage(TextureUsages::STORAGE_BINDING | TextureUsages::TEXTURE_BINDING)
        .build(device, queue);

        let lightdata2 = TextureBuilder::empty(
            Self::LIGHTMAP_SIZE,
            Self::LIGHTMAP_SIZE,
            1,
            TextureFormat::Rgba32Uint,
        )
        .with_label("lightdata2")
        .with_sampler(Texture::nearest_sampler())
        .with_srgb(false)
        .with_usage(TextureUsages::STORAGE_BINDING | TextureUsages::TEXTURE_BINDING)
        .build(device, queue);

        let texture_write_module =
            compile_shader(device, "compute/texture_write", &FastMap::default());

        let textures_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("texture_write"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::StorageTexture {
                        access: wgpu::StorageTextureAccess::WriteOnly,
                        format: TextureFormat::Rgba32Uint,
                        view_dimension: wgpu::TextureViewDimension::D2,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::StorageTexture {
                        access: wgpu::StorageTextureAccess::WriteOnly,
                        format: TextureFormat::Rgba32Uint,
                        view_dimension: wgpu::TextureViewDimension::D2,
                    },
                    count: None,
                },
            ],
        });

        let buffer_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("buffer_layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    has_dynamic_offset: false,
                    min_binding_size: None,
                    ty: wgpu::BufferBindingType::Storage { read_only: true },
                },
                count: None,
            }],
        });

        let texture_write_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("texture_write"),
            bind_group_layouts: &[&textures_layout, &buffer_layout],
            push_constant_ranges: &[],
        });

        let texture_write_pipeline =
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some("texture_write"),
                layout: Some(&texture_write_layout),
                module: &texture_write_module,
                entry_point: "main",
                compilation_options: Default::default(),
            });

        let texture_write_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("texture_write"),
            layout: &textures_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&lightdata.view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&lightdata2.view),
                },
            ],
        });

        // Zero both lightmaps on creation and on every reset so a world without
        // lamps starts from a genuinely empty lightmap instead of whatever the
        // driver happened to leave in the fresh textures.
        let clear_module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("texture_clear"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(CLEAR_WGSL)),
        });
        let clear_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("texture_clear"),
            bind_group_layouts: &[&textures_layout],
            push_constant_ranges: &[],
        });
        let clear_pipeline =
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some("texture_clear"),
                layout: Some(&clear_layout),
                module: &clear_module,
                entry_point: "main",
                compilation_options: Default::default(),
            });

        let mut me = Self {
            lightdata,
            lightdata2,
            pending_changes: Vec::new(),
            changes_buffer: PBuffer::new(BufferUsages::COPY_DST | BufferUsages::STORAGE),
            buffer_layout,
            texture_write_pipeline,
            texture_write_bg,
            clear_pipeline,
        };
        me.clear_textures(device, queue);
        me
    }

    /// Zero both lightmap textures. Called after every `new`/`reset`.
    fn clear_textures(&mut self, device: &Device, queue: &Queue) {
        let mut encoder =
            device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("lamp lightmap clear"),
            });
        {
            let mut compute = encoder.begin_compute_pass(&ComputePassDescriptor {
                label: Some("lamp lightmap clear"),
                timestamp_writes: None,
            });
            compute.set_pipeline(&self.clear_pipeline);
            compute.set_bind_group(0, &self.texture_write_bg, &[]);
            let side = Self::LIGHTMAP_SIZE.div_ceil(8);
            compute.dispatch_workgroups(side, side, 1);
        }
        queue.submit([encoder.finish()]);
    }

    pub fn reset(&mut self, device: &Device, queue: &Queue) {
        *self = Self::new(device, queue);
    }

    pub fn chunk_id(pos: Vec3) -> LightChunkID {
        let x = pos.x / Self::LIGHTCHUNK_SIZE as f32;
        let y = pos.y / Self::LIGHTCHUNK_SIZE as f32;
        let xu = if x < Self::LIGHTMAP_SIZE as f32 && x >= 0.0 {
            x as u16
        } else {
            Self::LIGHTMAP_SIZE as u16 - 1
        };
        let yu = if y < Self::LIGHTMAP_SIZE as f32 && y >= 0.0 {
            y as u16
        } else {
            Self::LIGHTMAP_SIZE as u16 - 1
        };
        (xu, yu)
    }

    pub fn register_update(&mut self, chunk: LightChunkID, lights: impl Iterator<Item = Vec3>) {
        let origin = Vec3::new(
            chunk.0 as f32 * Self::LIGHTCHUNK_SIZE as f32,
            chunk.1 as f32 * Self::LIGHTCHUNK_SIZE as f32,
            0.0,
        );

        let mut l = lights.collect::<Vec<Vec3>>();
        l.sort_unstable_by_key(|x| {
            OrderedFloat(x.distance2(origin + Vec3::splat(Self::LIGHTCHUNK_SIZE as f32 / 2.0)))
        });

        let mut encoded_lights = [EncodedLight(0); 4];
        let mut extra_lights = [EncodedLight(0); 4];
        for (i, light) in l.into_iter().enumerate() {
            if i < 4 {
                encoded_lights[i] = EncodedLight::encode(origin, light);
            } else if i < 8 {
                extra_lights[i - 4] = EncodedLight::encode(origin, light);
            } else {
                break;
            }
        }
        self.pending_changes.push(LightChunkUpdate {
            x: chunk.0 as u32,
            y: chunk.1 as u32,
            lights: encoded_lights,
            lights2: extra_lights,
            _pad: (0, 0),
        });
    }

    pub fn apply_changes(&mut self, queue: &Queue, device: &Device, encoder: &mut CommandEncoder) {
        self.apply_changes_profiled(queue, device, encoder, None);
    }

    pub(crate) fn apply_changes_profiled(
        &mut self,
        queue: &Queue,
        device: &Device,
        encoder: &mut CommandEncoder,
        profile: Option<&FrameProfile>,
    ) {
        if self.pending_changes.is_empty() {
            return;
        }

        self.changes_buffer
            .write_qd(queue, device, bytemuck::cast_slice(&self.pending_changes));

        let Some(buffer_bg) = self.changes_buffer.bindgroup(device, &self.buffer_layout) else {
            self.pending_changes.clear();
            return;
        };

        let mut compute = encoder.begin_compute_pass(&ComputePassDescriptor {
            label: Some("lamp lights update"),
            timestamp_writes: profile
                .and_then(|profile| profile.timestamp_writes(GpuPass::LampUpdate, true, true))
                .map(|writes| ComputePassTimestampWrites {
                    query_set: writes.query_set,
                    beginning_of_pass_write_index: writes.beginning_of_pass_write_index,
                    end_of_pass_write_index: writes.end_of_pass_write_index,
                }),
        });

        compute.set_pipeline(&self.texture_write_pipeline);
        compute.set_bind_group(0, &self.texture_write_bg, &[]);
        compute.set_bind_group(1, &buffer_bg, &[]);
        compute.dispatch_workgroups((self.pending_changes.len() as u32).div_ceil(64), 1, 1);
        self.pending_changes.clear();
    }
}

#[cfg(test)]
mod tests {
    fn block_on<F: std::future::Future>(fut: F) -> F::Output {
        struct NoopWaker;
        impl std::task::Wake for NoopWaker {
            fn wake(self: std::sync::Arc<Self>) {}
        }
        let waker =
            std::task::Waker::from(std::sync::Arc::new(NoopWaker));
        let mut cx = std::task::Context::from_waker(&waker);
        let mut fut = std::pin::pin!(fut);
        loop {
            match fut.as_mut().poll(&mut cx) {
                std::task::Poll::Ready(v) => return v,
                std::task::Poll::Pending => std::thread::yield_now(),
            }
        }
    }

    /// Samples the production lighting bind group (`simplelit_bg`) through its
    /// own layout: `lightdata` is texture 7 (bindings 14/15) and `lightdata2`
    /// texture 8 (bindings 16/17) of `bg_layout_litmesh`. Both maps come back
    /// as four RGBA words each, sampled from a 4×4 patch in every lightmap.
    struct LightmapProbe {
        pipeline: wgpu::ComputePipeline,
        buffer: wgpu::Buffer,
        readback: wgpu::Buffer,
        out_bg: wgpu::BindGroup,
    }

    const PROBE_WGSL: &str = r"
        @group(0) @binding(14) var light: texture_2d<u32>;
        @group(0) @binding(16) var light2: texture_2d<u32>;
        @group(1) @binding(0) var<storage, read_write> out: array<u32>;

        @compute @workgroup_size(64)
        fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
            let i = gid.x;
            if (i >= 16u) { return; }
            let p = vec2<i32>(i32(i % 4u), i32(i / 4u));
            let a = textureLoad(light, p, 0);
            let b = textureLoad(light2, p, 0);
            out[i * 4u] = a.x;
            out[i * 4u + 1u] = a.y;
            out[i * 4u + 2u] = a.z;
            out[i * 4u + 3u] = a.w;
            out[64u + i * 4u] = b.x;
            out[64u + i * 4u + 1u] = b.y;
            out[64u + i * 4u + 2u] = b.z;
            out[64u + i * 4u + 3u] = b.w;
        }
    ";

    struct LightmapSample {
        lightdata: Vec<u32>,
        light2: Vec<u32>,
    }

    impl LightmapProbe {
        fn new(device: &wgpu::Device) -> Self {
            let out_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
                label: Some("lightmap probe output"),
                entries: &[wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                }],
            });
            let litmesh = crate::bg_layout_litmesh(device);
            let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("lightmap probe"),
                bind_group_layouts: &[&litmesh, &out_layout],
                push_constant_ranges: &[],
            });
            let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some("lightmap probe"),
                layout: Some(&pipeline_layout),
                module: &device.create_shader_module(wgpu::ShaderModuleDescriptor {
                    label: Some("lightmap probe"),
                    source: wgpu::ShaderSource::Wgsl(PROBE_WGSL.into()),
                }),
                entry_point: "main",
                compilation_options: Default::default(),
            });
            let buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("lightmap probe output"),
                size: 512,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                mapped_at_creation: false,
            });
            let readback = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("lightmap probe readback"),
                size: 512,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            });
            let out_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("lightmap probe output"),
                layout: &out_layout,
                entries: &[wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: &buffer,
                        offset: 0,
                        size: None,
                    }),
                }],
            });
            Self {
                pipeline,
                buffer,
                readback,
                out_bg,
            }
        }

        fn sample(&self, gfx: &crate::GfxContext) -> LightmapSample {
            let mut encoder = gfx.device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("lightmap probe"),
            });
            {
                let mut compute = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("lightmap probe"),
                    timestamp_writes: None,
                });
                compute.set_pipeline(&self.pipeline);
                compute.set_bind_group(0, &gfx.simplelit_bg, &[]);
                compute.set_bind_group(1, &self.out_bg, &[]);
                compute.dispatch_workgroups(1, 1, 1);
            }
            encoder.copy_buffer_to_buffer(&self.buffer, 0, &self.readback, 0, 512);
            gfx.queue.submit([encoder.finish()]);

            let slice = self.readback.slice(..);
            let (sender, receiver) = std::sync::mpsc::channel();
            slice.map_async(wgpu::MapMode::Read, move |r| sender.send(r).unwrap());
            gfx
                .device
                .poll(wgpu::Maintain::Wait);
            receiver.recv().unwrap().expect("lightmap probe map_async failed");
            let data = slice.get_mapped_range();
            let words: Vec<u32> = data
                .chunks_exact(4)
                .map(|c| u32::from_ne_bytes([c[0], c[1], c[2], c[3]]))
                .collect();
            drop(data);
            self.readback.unmap();
            assert_eq!(words.len(), 128);
            LightmapSample {
                lightdata: words[..64].to_vec(),
                light2: words[64..].to_vec(),
            }
        }
    }

    /// PI-HOTFIX-0161-F items 1+2: a world replacement must leave the
    /// *production* lighting bind group sampling empty lightmaps — both of
    /// them. Five lamps in one light chunk overflow into the second lightmap
    /// (4 lamps per chunk per pass), so checking only `lightdata` would miss a
    /// stale `lightdata2` and vice versa. Removing the production reset or its
    /// bind-group rebuild must fail this test.
    #[test]
    fn hotfix_0161_f_world_replacement_empties_both_lightmaps_and_rebinds_the_lighting_group()
    {
        // LampLights::new compiles compute/texture_write and the context loads
        // sprites from assets/; resolve them against a stable root instead of
        // mutating the process working directory.
        crate::set_asset_root(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(".."));

        let Some(mut gfx) = block_on(crate::GfxContext::new_headless()) else {
            eprintln!("skipping lamp lightmap test: no wgpu adapter");
            return;
        };
        let probe = LightmapProbe::new(&gfx.device);

        // Five lamps inside light chunk (1, 1): four fill `lights` (lightdata),
        // the fifth overflows into `lights2` (lightdata2).
        let lamps = || {
            [
                geom::Vec3::new(40.0, 40.0, 8.0),
                geom::Vec3::new(44.0, 40.0, 8.0),
                geom::Vec3::new(48.0, 40.0, 8.0),
                geom::Vec3::new(52.0, 40.0, 8.0),
                geom::Vec3::new(56.0, 44.0, 8.0),
            ]
        };
        let write_lamps = |gfx: &mut crate::GfxContext| {
            gfx.lamplights.register_update((1, 1), lamps().into_iter());
            let mut encoder = gfx.device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("lamp write"),
            });
            gfx.lamplights
                .apply_changes(&gfx.queue, &gfx.device, &mut encoder);
            gfx.queue.submit([encoder.finish()]);
        };

        // Fresh context: both lightmaps empty through the active binding.
        let fresh = probe.sample(&gfx);
        assert!(
            fresh.lightdata.iter().all(|&x| x == 0) && fresh.light2.iter().all(|&x| x == 0),
            "a freshly created pair of lightmaps must be empty through the active binding"
        );

        // World A writes lamps: the first four reach lightdata, the fifth
        // reaches lightdata2.
        write_lamps(&mut gfx);
        let staged = probe.sample(&gfx);
        assert!(
            staged.lightdata.iter().any(|&x| x != 0),
            "the four primary lamps must reach lightdata through the active binding"
        );
        assert!(
            staged.light2.iter().any(|&x| x != 0),
            "the fifth lamp must overflow into lightdata2 through the active binding"
        );

        // Production world replacement: the reset swaps both textures and the
        // context rebinds the lighting group. Sampling the old group would
        // still show the lamps above.
        gfx.reset_lamplights();
        let replaced = probe.sample(&gfx);
        assert!(
            replaced.lightdata.iter().all(|&x| x == 0),
            "reset must empty lightdata for a lamp-less world"
        );
        assert!(
            replaced.light2.iter().all(|&x| x == 0),
            "reset must empty lightdata2 for a lamp-less world"
        );

        // The new world's lamps must reach the new textures through the
        // rebound write pipeline — a stale texture_write binding would drop
        // them silently.
        write_lamps(&mut gfx);
        let reborn = probe.sample(&gfx);
        assert!(
            reborn.lightdata.iter().any(|&x| x != 0) && reborn.light2.iter().any(|&x| x != 0),
            "post-replacement lamps must reach both lightmaps through the active binding"
        );
    }
}
