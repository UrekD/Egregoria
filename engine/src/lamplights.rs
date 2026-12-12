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
    use super::*;
    use std::task::{Context, Poll, Wake, Waker};

    struct NoopWaker;
    impl Wake for NoopWaker {
        fn wake(self: std::sync::Arc<Self>) {}
    }

    fn block_on<F: std::future::Future>(f: F) -> F::Output {
        let waker = Waker::from(std::sync::Arc::new(NoopWaker));
        let mut cx = Context::from_waker(&waker);
        let mut f = std::pin::pin!(f);
        loop {
            match f.as_mut().poll(&mut cx) {
                Poll::Ready(v) => return v,
                Poll::Pending => std::thread::yield_now(),
            }
        }
    }

    /// Headless device (lavapipe/llvmpipe); `None` when no adapter is available.
    fn test_device() -> Option<(Device, Queue)> {
        for backends in [wgpu::Backends::VULKAN, wgpu::Backends::all()] {
            let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
                backends,
                dx12_shader_compiler: Default::default(),
                flags: wgpu::InstanceFlags::empty(),
                gles_minor_version: wgpu::Gles3MinorVersion::Automatic,
            });
            let Some(adapter) = block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::LowPower,
                force_fallback_adapter: true,
                compatible_surface: None,
            })) else {
                continue;
            };
            if let Ok((device, queue)) = block_on(adapter.request_device(
                &wgpu::DeviceDescriptor {
                    label: None,
                    required_features: wgpu::Features::MAPPABLE_PRIMARY_BUFFERS,
                    required_limits: wgpu::Limits::downlevel_defaults(),
                },
                None,
            )) {
                return Some((device, queue));
            }
        }
        None
    }

    /// Samples the top-left 4x4 texels of a uint lightmap through a bind group,
    /// the way the lighting bind group samples it.
    const SAMPLE_WGSL: &str = r#"
@group(0) @binding(0) var t: texture_2d<u32>;
@group(0) @binding(1) var<storage, read_write> out: array<u32>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let i = gid.x;
    if (i >= 16u) {
        return;
    }
    let c = textureLoad(t, vec2<i32>(i32(i % 4u), i32(i / 4u)), 0);
    out[i * 4u] = c.x;
    out[i * 4u + 1u] = c.y;
    out[i * 4u + 2u] = c.z;
    out[i * 4u + 3u] = c.w;
}
"#;

    /// Reusable sampler: one pipeline + readback buffer, a fresh bind group per
    /// sample so the sampled texture is kept alive by that bind group.
    struct Sampler {
        pipeline: wgpu::ComputePipeline,
        layout: wgpu::BindGroupLayout,
        buffer: wgpu::Buffer,
    }

    fn make_sampler(device: &Device) -> Sampler {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("lightmap_sample"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(SAMPLE_WGSL)),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("lightmap_sample"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Uint,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("lightmap_sample"),
            bind_group_layouts: &[&layout],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("lightmap_sample"),
            layout: Some(&pipeline_layout),
            module: &module,
            entry_point: "main",
            compilation_options: Default::default(),
        });
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("lightmap_sample_out"),
            size: 64 * 4,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        Sampler { pipeline, layout, buffer }
    }

    fn sample_with_bg(device: &Device, queue: &Queue, s: &Sampler, bg: &wgpu::BindGroup) -> Vec<u32> {
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("lightmap_sample"),
        });
        {
            let mut compute = encoder.begin_compute_pass(&ComputePassDescriptor {
                label: Some("lightmap_sample"),
                timestamp_writes: None,
            });
            compute.set_pipeline(&s.pipeline);
            compute.set_bind_group(0, bg, &[]);
            compute.dispatch_workgroups(1, 1, 1);
        }
        queue.submit([encoder.finish()]);
        let slice = s.buffer.slice(..);
        let (sender, receiver) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| sender.send(r).unwrap());
        device.poll(wgpu::Maintain::Wait);
        receiver.recv().unwrap().expect("lightmap map_async failed");
        let data = slice.get_mapped_range();
        let out: Vec<u32> = data
            .chunks_exact(4)
            .map(|c| u32::from_ne_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        drop(data);
        s.buffer.unmap();
        out
    }

    fn make_bg(device: &Device, s: &Sampler, view: &wgpu::TextureView) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("lightmap_sample"),
            layout: &s.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: &s.buffer,
                        offset: 0,
                        size: None,
                    }),
                },
            ],
        })
    }

    /// PI-HOTFIX-0161-F item 1: a world replacement must leave the lighting
    /// bind group sampling an empty lightmap. World A writes lamps, the reset
    /// replaces the textures, and a bind group built before the reset would
    /// still sample the stale lamps until it is rebuilt.
    #[test]
    fn hotfix_0161_f_world_replacement_empties_lightmap_and_rebind_is_required() {
        let Some((device, queue)) = test_device() else {
            eprintln!("skipping lamp lightmap test: no wgpu adapter");
            return;
        };
        // LampLights::new compiles compute/texture_write from assets/shaders.
        std::env::set_current_dir("..").ok();

        let sampler = make_sampler(&device);
        let mut ll = LampLights::new(&device, &queue);
        assert!(
            sample_with_bg(&device, &queue, &sampler, &make_bg(&device, &sampler, &ll.lightdata.view))
                .iter()
                .all(|&x| x == 0),
            "a freshly created lightmap must be empty"
        );

        // World A: one lamp inside light chunk (1, 1).
        ll.register_update((1, 1), [geom::Vec3::new(48.0, 48.0, 8.0)].into_iter());
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        ll.apply_changes(&queue, &device, &mut encoder);
        queue.submit([encoder.finish()]);
        assert!(
            sample_with_bg(&device, &queue, &sampler, &make_bg(&device, &sampler, &ll.lightdata.view))
                .iter()
                .any(|&x| x != 0),
            "world A lamps must reach the lightmap"
        );

        // Emulate a lighting bind group built before the replacement; it keeps
        // the old textures alive exactly like the real simplelit bind group.
        let stale_bg = make_bg(&device, &sampler, &ll.lightdata.view);

        // World replacement: reset swaps in fresh textures.
        ll.reset(&device, &queue);
        assert!(
            sample_with_bg(&device, &queue, &sampler, &make_bg(&device, &sampler, &ll.lightdata.view))
                .iter()
                .all(|&x| x == 0),
            "reset must empty the lightmap for a lamp-less world"
        );

        // Without a rebind the old bind group still samples world A's lamps.
        assert!(
            sample_with_bg(&device, &queue, &sampler, &stale_bg)
                .iter()
                .any(|&x| x != 0),
            "a bind group built before the reset must still see the stale lamps"
        );
        // Rebuilding it on the fresh texture samples the empty lightmap.
        assert!(
            sample_with_bg(&device, &queue, &sampler, &make_bg(&device, &sampler, &ll.lightdata.view))
                .iter()
                .all(|&x| x == 0),
            "the rebound bind group must sample the empty lightmap"
        );
    }
}
