#include "render_params.wgsl"

// Water surface fragment shader. Compiled through compile_shader("water.frag", ...):
//   - WaterPipeline           defines: []            (live water, field atlas at group 2)
//   - WaterOverviewPipeline   defines: ["WATER_OVERVIEW"] (Water Bodies overlay highlight)
//   - GfxSettings.water == High adds ["WATER_HIGH"]: two scrolling normal maps + sun specular.
// The shared mesh vertex shader exports the NIGHT-1 emissive at location 5; the fragment
// stage declares it so wgpu does not reject the pipeline for an unconsumed vertex output.

@group(0) @binding(0) var<uniform> params: RenderParams;

#ifdef WATER_OVERVIEW

@group(2) @binding(0) var coverage: texture_2d<f32>;

fn apply_overview(color: vec3<f32>, texel: vec2<f32>) -> vec3<f32> {
    let pooled = textureLoad(coverage, vec2<i32>(floor(texel)), 0);
    let highlight = pooled.rgb * 1.65;
    return mix(color, highlight, pooled.a * 0.85);
}

// The overview keeps the pre-WATERVIS shading: two sine ripples, a fake grazing-angle
// reflection and the daylight scalar. Only the overlay highlight is added on top.
fn shade(tint: vec4<f32>, world: vec3<f32>, _texel: vec2<f32>) -> vec3<f32> {
    let time = params.time_always;
    let a = sin(dot(world.xy, vec2(0.08, 0.12)) + time * 1.3);
    let b = sin(dot(world.xy, vec2(-0.13, 0.03)) - time * 0.8);
    let view = normalize(params.cam_pos.xyz - world);
    let reflection = pow(1.0 - clamp(view.z, 0.0, 1.0), 3.0);
    let daylight = 0.42 + 0.58 * smoothstep(-0.1, 0.35, params.sun.z);
    let ripple = 0.96 + 0.04 * a * b;
    return tint.rgb * daylight * ripple + reflection * daylight * vec3(0.07, 0.10, 0.14);
}

#else

// CPU-staged water field atlas, one texel per water tile:
//   R = depth_m / 32, G = shore flag (stage 2 foam), B/A = flow vector (stage 2, zero now).
// The mesh uv runs in 64 m overview-pool units, so tile space is uv * 4.
@group(2) @binding(0) var field: texture_2d<f32>;

// Two tiling tangent-space normal maps scrolled in opposite directions (world-XY tiling).
// They share group 3 with the fog binding (binding 0/1, unused here) so the water pipeline
// stays within the device's max_bind_groups = 4 (groups 0-3).
@group(3) @binding(2) var normal_a: texture_2d<f32>;
@group(3) @binding(3) var s_normal_a: sampler;
@group(3) @binding(4) var normal_b: texture_2d<f32>;
@group(3) @binding(5) var s_normal_b: sampler;

fn apply_overview(color: vec3<f32>, _texel: vec2<f32>) -> vec3<f32> {
    return color;
}

fn shade(tint: vec4<f32>, world: vec3<f32>, texel: vec2<f32>) -> vec3<f32> {
    let time = params.time_always;
    let view = normalize(params.cam_pos.xyz - world);
    let daylight = 0.42 + 0.58 * smoothstep(-0.1, 0.35, params.sun.z);

    // Depth tint: shallow water lightens toward turquoise, deep water keeps the body color.
    let depth = textureLoad(field, vec2<i32>(floor(texel * 4.0)), 0).r;
    let shallow = 1.0 - depth;
    let base = tint.rgb * (0.85 + 0.2 * depth) + vec3(0.01, 0.06, 0.055) * shallow * shallow;

    // World-XY tiling normals: one 24 m normal-map tile, two layers scrolling apart.
    let nuv = world.xy * (1.0 / 24.0);
    let na = textureSample(normal_a, s_normal_a, nuv + vec2(time * 0.021, time * 0.013)).xyz * 2.0 - 1.0;
    var n = vec3(0.0, 0.0, 1.0) + na * 0.45;
#ifdef WATER_HIGH
    let nb = textureSample(normal_b, s_normal_b, nuv * 1.61 - vec2(time * 0.017, -time * 0.011)).xyz * 2.0 - 1.0;
    n += nb * 0.4;
#endif
    let N = normalize(n);

    // Schlick fresnel for water (F0 = 0.02); the constant sky term is the cheap stand-in
    // for a real reflection until the High quality environment-cube pass.
    let fresnel = 0.02 + 0.98 * pow(1.0 - clamp(dot(N, view), 0.0, 1.0), 5.0);
    let sky = vec3(0.07, 0.10, 0.14) * (0.15 + 0.85 * fresnel);

    var color = (base * (1.0 - 0.6 * fresnel) + sky) * daylight;

#ifdef WATER_HIGH
    // Blinn sun specular, only while the sun is up. At the horizon the sun and view can
    // be exactly opposite, making the half-vector sum zero: guard the normalization with
    // a squared-length floor instead of relying on the zero daylight contribution to
    // suppress NaNs (WATERVIS-1 review, LOW).
    let sun_up = smoothstep(0.0, 0.25, params.sun.z);
    if sun_up > 0.0 {
        let hv = params.sun + view;
        let hl = dot(hv, hv);
        if hl > 1e-8 {
            let H = normalize(hv);
            let spec = pow(max(dot(N, H), 0.0), 256.0);
            color += spec * params.sun_col.rgb * 2.0 * sun_up * daylight;
        }
    }
#endif

    return color;
}

#endif

@fragment
fn frag(
    @location(0) tint: vec4<f32>,
    @location(1) _normal: vec3<f32>,
    @location(2) _tangent: vec4<f32>,
    @location(3) world: vec3<f32>,
    @location(4) texel: vec2<f32>,
    @location(5) _in_emissive: vec3<f32>,
) -> @location(0) vec4<f32> {
    return vec4(apply_overview(shade(tint, world, texel), texel), tint.a);
}