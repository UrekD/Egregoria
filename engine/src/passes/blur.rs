use crate::frame_profile::GpuPass;
use wgpu::{
    CommandEncoder, Device, FragmentState, PipelineLayoutDescriptor, PrimitiveState,
    RenderPassColorAttachment, RenderPassDescriptor, RenderPipeline, RenderPipelineDescriptor,
    SurfaceConfiguration, TextureUsages, TextureView, VertexState,
};

use crate::{CompiledModule, GfxContext, PipelineKey, Texture, TextureBuilder, TL};

const DOWNSCALE_PASSES: u32 = 2;

/// The blur pass to be used by the UI uses the "Dual Kawase Blur" algorithm as explained
/// in the SIGGRAPH 2015 paper "Bandwidth-efficient Rendering" by Marius Bjørge
///
/// It blurs the game color to be used as background for the UI.
/// The algorithm is as follows:
/// 1. Downsample the image to half resolution using bi-linear filtering
/// 2. Downsample then upsample using the equations from the paper
/// 3. Sample from the UI directly (bi-linearly filtered)
pub fn gen_ui_blur(gfx: &GfxContext, enc: &mut CommandEncoder, frame: &TextureView) {
    profiling::scope!("ui blur pass");

    let tex = &gfx.fbos.ui_blur;

    initial_downscale(gfx, enc, frame);

    // Visit only mip levels the texture actually allocates: tiny surfaces fit
    // fewer than DOWNSCALE_PASSES levels, and requesting unallocated mips
    // fails view creation (audit: passes/blur.rs loops).
    for &(src, dst) in &blur_view_sequence(tex.n_mips()) {
        let pipeline = if src > dst {
            if dst == 0 {
                UIBlurPipeline::UpscaleDeband
            } else {
                UIBlurPipeline::Upscale
            }
        } else {
            UIBlurPipeline::Downscale
        };
        do_pass(gfx, enc, pipeline, &tex.mip_view(src), &tex.mip_view(dst));
    }
}

// Simple downscale we can use mipmap gen (less expensive: 1 sample vs 5)
fn initial_downscale(gfx: &GfxContext, enc: &mut CommandEncoder, frame: &TextureView) {
    gfx.mipmap_gen
        .with_pipeline(&gfx.device, gfx.fbos.format, |pipe| {
            gfx.mipmap_gen.mipmap_one_with_timestamps(
                enc,
                &gfx.device,
                pipe,
                frame,
                &gfx.fbos.ui_blur.mip_view(0),
                "ui blur",
                gfx.group_timestamps(GpuPass::UiBlur, true, false),
            );
        });
}

fn do_pass(
    gfx: &GfxContext,
    enc: &mut CommandEncoder,
    pipeline: UIBlurPipeline,
    src_view: &TextureView,
    dst_view: &TextureView,
) {
    let pipe = gfx.get_pipeline(pipeline);

    let bg = gfx.device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("blur bindgroup"),
        layout: &pipe.get_bind_group_layout(0),
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(src_view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(&gfx.linear_sampler),
            },
        ],
    });

    let mut blur_pass = enc.begin_render_pass(&RenderPassDescriptor {
        label: Some(&*format!("ui blur pass {:?}", pipeline)),
        color_attachments: &[Some(RenderPassColorAttachment {
            view: dst_view,
            resolve_target: None,
            ops: wgpu::Operations {
                load: wgpu::LoadOp::Clear(wgpu::Color::RED),
                store: wgpu::StoreOp::Store,
            },
        })],
        depth_stencil_attachment: None,
        timestamp_writes: gfx.group_timestamps(
            GpuPass::UiBlur,
            false,
            matches!(pipeline, UIBlurPipeline::UpscaleDeband),
        ),
        occlusion_query_set: None,
    });

    blur_pass.set_pipeline(pipe);
    blur_pass.set_bind_group(0, &bg, &[]);

    if matches!(pipeline, UIBlurPipeline::UpscaleDeband) {
        blur_pass.set_bind_group(1, &gfx.bnoise_bg, &[]);
    }

    blur_pass.draw(0..3, 0..1);
}

pub fn gen_blur_texture(device: &Device, sc: &SurfaceConfiguration) -> Texture {
    let (w, h) = ((sc.width / 2).max(1), (sc.height / 2).max(1));
    TextureBuilder::empty(w, h, 1, sc.format)
        .with_usage(TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING)
        .with_no_anisotropy()
        .with_fixed_mipmaps(blur_mip_levels(w, h))
        .build_no_queue(device)
}

#[derive(Copy, Clone, Debug, Hash)]
pub enum UIBlurPipeline {
    Downscale,
    Upscale,
    UpscaleDeband,
}

impl PipelineKey for UIBlurPipeline {
    fn build(
        &self,
        gfx: &GfxContext,
        mut mk_module: impl FnMut(&str, &[&str]) -> CompiledModule,
    ) -> RenderPipeline {
        let bg = &mk_module("ui_blur", &[]);

        let l = Texture::bindgroup_layout(&gfx.device, [TL::Float]);

        let mut bg_layout = vec![&l];
        if matches!(self, UIBlurPipeline::UpscaleDeband) {
            bg_layout.push(&l);
        }

        let render_pipeline_layout = gfx
            .device
            .create_pipeline_layout(&PipelineLayoutDescriptor {
                label: Some("ui blur"),
                bind_group_layouts: &bg_layout,
                push_constant_ranges: &[],
            });

        let color_states = [Some(wgpu::ColorTargetState {
            format: gfx.sc_desc.format,
            blend: None,
            write_mask: wgpu::ColorWrites::COLOR,
        })];

        let render_pipeline_desc = RenderPipelineDescriptor {
            label: Some("ui blur pipeline"),
            layout: Some(&render_pipeline_layout),
            vertex: VertexState {
                module: bg,
                entry_point: "vert",
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(FragmentState {
                module: bg,
                entry_point: match self {
                    UIBlurPipeline::Downscale => "downscale",
                    UIBlurPipeline::Upscale => "upscale",
                    UIBlurPipeline::UpscaleDeband => "upscale_deband",
                },
                compilation_options: Default::default(),
                targets: &color_states,
            }),
            primitive: PrimitiveState::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
        };
        gfx.device.create_render_pipeline(&render_pipeline_desc)
    }
}

/// Blur mip levels for a (w, h) texture: never more than fit the smallest side.
fn blur_mip_levels(w: u32, h: u32) -> u32 {
    let available = w.max(1).min(h.max(1)).ilog2() + 1;
    available.min(1 + DOWNSCALE_PASSES)
}

/// Mip-view index pairs (src, dst) the downscale-then-upscale loops visit,
/// given the texture's allocated mip level count. Nothing is ever requested
/// beyond the allocation; a single-level texture produces no passes at all.
fn blur_view_sequence(allocated_mips: u32) -> Vec<(u32, u32)> {
    let passes = DOWNSCALE_PASSES.min(allocated_mips.saturating_sub(1));
    let mut seq = Vec::new();
    for i in 0..passes {
        seq.push((i, i + 1));
    }
    for i in (0..passes).rev() {
        seq.push((i + 1, i));
    }
    seq
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blur_mips_fit_tiny_surfaces() {
        // A 6x6 window yields a 3x3 blur texture: only two mip levels fit.
        assert_eq!(blur_mip_levels(3, 3), 2);
        assert_eq!(blur_mip_levels(0, 0), 1);
        assert_eq!(blur_mip_levels(512, 512), 1 + DOWNSCALE_PASSES);
    }

    #[test]
    fn blur_views_stay_within_allocated_mips() {
        // Mirror gen_blur_texture's extents for a 6x6, a 2x600 and a 512x512
        // window; every visited mip must exist on the texture.
        for (win_w, win_h) in [(6, 6), (2, 600), (512, 512)] {
            let (w, h) = ((win_w / 2).max(1), (win_h / 2).max(1));
            let mips = blur_mip_levels(w, h);
            for &(src, dst) in &blur_view_sequence(mips) {
                assert!(
                    src < mips && dst < mips,
                    "{win_w}x{win_h}: mip {src}/{dst} beyond the {mips} allocated"
                );
            }
        }
        // A 3x3 blur texture fits one pass; a 1x300 texture fits none.
        assert_eq!(blur_view_sequence(blur_mip_levels(3, 3)), vec![(0, 1), (1, 0)]);
        assert!(blur_view_sequence(blur_mip_levels(1, 300)).is_empty());
        assert_eq!(
            blur_view_sequence(blur_mip_levels(256, 256)),
            vec![(0, 1), (1, 2), (2, 1), (1, 0)]
        );
    }
}
