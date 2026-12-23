#include "render_params.wgsl"
#include "window_lights.wgsl"

struct VertexOutput {
    @location(0) out_color: vec4<f32>,
    @location(1) out_normal: vec3<f32>,
    @location(2) out_tangent: vec4<f32>,
    @location(3) out_wpos: vec3<f32>,
    @location(4) out_uv: vec2<f32>,
    @location(5) out_emissive: vec3<f32>,
    @builtin(position) member: vec4<f32>,
}

@group(0) @binding(0) var<uniform> global: RenderParams;

@vertex
fn vert(@location(0) in_position: vec3<f32>,
        @location(1) in_normal: vec3<f32>,
        @location(2) in_uv: vec2<f32>,
        @location(3) in_color: vec4<f32>,
        @location(4) in_tangent: vec4<f32>,
        @location(8) in_attrs: vec4<f32>) -> VertexOutput {
    let position = global.proj * vec4(in_position, 1.0);
    let emissive = window_emissive(in_attrs, 1.0, in_position, global.sun, global.time);
    return VertexOutput(in_color, in_normal, in_tangent, in_position, in_uv, emissive, position);
}
