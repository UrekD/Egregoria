// NIGHT-1 window lights: which window panes glow at night, and how warm they glow.
//
// Deterministic by construction: integer-only hashes of the pane's world cell, the
// model's `_FLOOR` attribute and a slow time bucket, so the same building lights the
// same way on every run at the same simulation time. No textures, no extra uniforms.

/// 32-bit integer avalanche (murmur3-style finalizer), stable across drivers. WGSL
/// integer multiplication wraps, so the multiplies need no wrapping form.
fn pane_hash(x: u32, y: u32, z: u32, floor_id: u32, bucket: u32) -> f32 {
    var h: u32 = x ^ (y * 0x9e3779b1u) ^ (z * 0x85ebca6bu) ^ (floor_id * 0xc2b2ae35u) ^ (bucket * 0x27d4eb2fu);
    h ^= h >> 16u;
    h = h * 0x7feb352du;
    h ^= h >> 15u;
    h = h * 0x846ca68bu;
    h ^= h >> 16u;
    return f32(h) * (1.0 / 4294967296.0);
}

/// Emissive of the window panes at world position `wpos`, given the NIGHT-1 vertex
/// attributes `(window, floor, light, spare)`, the sun direction and the sim time.
///
/// Zero by day, on meshes without `_WINDOW` (the all-zero fallback) and on non-glass
/// vertices: `_WINDOW` is (0, 1] with 0 = not glass, so the lit test must keep the
/// `window > 0` guard, never an occupancy test alone.
fn window_emissive(attrs: vec4<f32>, wpos: vec3<f32>, sun: vec3<f32>, time: f32) -> vec3<f32> {
    // Night factor from the sun altitude: 1 deep at night, 0 in the day, fading at dusk.
    let night: f32 = 1.0 - smoothstep(-0.05, 0.15, sun.z);
    if (attrs.x <= 0.0 || night <= 0.0) {
        return vec3(0.0);
    }

    // One cell per 2 m of world space: window panes are flat quads that fit inside one
    // cell, so every vertex of a pane agrees on lit or dark (per-vertex decision, the
    // pane stays stable under zoom).
    let cell = vec3<i32>(
        i32(floor(wpos.x * 0.5)),
        i32(floor(wpos.y * 0.5)),
        i32(floor(wpos.z * 0.5)),
    );
    // Windows change over several simulation minutes, not every frame.
    let bucket: u32 = u32(floor(time / 300.0));
    let floor_id: u32 = u32(i32(attrs.y));

    let h = pane_hash(u32(cell.x), u32(cell.y), u32(cell.z), floor_id, bucket);
    // Occupancy grows with the night: a few panes at dusk, most deep at night.
    let occupancy: f32 = 0.65 * night;
    if (h >= occupancy) {
        return vec3(0.0);
    }

    // Warm interior light, varied per pane by a second hash.
    let warm = pane_hash(u32(cell.z), u32(cell.x), u32(cell.y) ^ 0x5bf03635u, floor_id, bucket);
    let tint = mix(vec3(1.0, 0.75, 0.45), vec3(1.0, 0.95, 0.85), warm);
    // Hot enough to stay bright after the x11 night autoexposure boost (pbr/render.wgsl).
    return tint * 3.0 * night;
}