// NIGHT-1 window lights: which window panes glow at night, and how warm they glow.
//
// Deterministic by construction: integer-only hashes of the pane's asset id (the
// quantised `_WINDOW` value the marker pipeline writes to every vertex of a window
// unit), its `_FLOOR` and a slow time bucket, so the same building lights the same
// way on every run at the same simulation time and identically across LODs. No
// textures, no extra uniforms.

// Input of the tonemap, which clips each channel from about 2.8: only red may come close,
// or the glass turns white. pbr/render.wgsl adds it after the night exposure.
const WINDOW_AMBER: vec3<f32> = vec3<f32>(2.7, 0.85, 0.2);
const WINDOW_PALE: vec3<f32> = vec3<f32>(2.7, 1.6, 0.75);

/// 32-bit integer avalanche (murmur3-style finalizer), stable across drivers. WGSL
/// integer multiplication wraps, so the multiplies need no wrapping form.
fn pane_hash(id: u32, floor_id: u32, bucket: u32) -> f32 {
    var h: u32 = id ^ (floor_id * 0x9e3779b1u) ^ (bucket * 0x27d4eb2fu);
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
fn window_emissive(attrs: vec4<f32>, occ: f32, _wpos: vec3<f32>, sun: vec3<f32>, time: f32) -> vec3<f32> {
    // Night factor from the sun altitude: 1 deep at night, 0 in the day, fading at dusk.
    let night: f32 = 1.0 - smoothstep(-0.05, 0.15, sun.z);
    if (attrs.x <= 0.0 || occ <= 0.0 || night <= 0.0) {
        return vec3(0.0);
    }

    // The pane id comes from the asset, not from the world cell: the marker pipeline
    // writes the same `_WINDOW` value to every vertex of a window unit (and `_FLOOR`
    // per storey), so every vertex of a pane hashes identically and the whole pane
    // agrees on lit or dark by construction. A world-cell hash cannot guarantee that -
    // one pane can straddle a cell boundary and light only half of itself (the
    // NIGHT-1 review, finding 2). The values ride with the geometry, so LODs generated
    // from the same source light the same panes.
    let pane_id: u32 = u32(round(attrs.x * 4096.0));
    let floor_id: u32 = u32(i32(attrs.y));
    // Windows change over several simulation minutes, not every frame.
    let bucket: u32 = u32(floor(time / 300.0));

    let h = pane_hash(pane_id, floor_id, bucket);
    // Occupancy grows with the night: a few panes at dusk, most deep at night.
    let occupancy: f32 = 0.65 * night * occ;
    if (h >= occupancy) {
        return vec3(0.0);
    }

    // Warm interior light, varied per pane by a second hash.
    let warm = pane_hash(pane_id ^ 0x5bf03635u, floor_id + 0x1f3b7eu, bucket);
    return mix(WINDOW_AMBER, WINDOW_PALE, warm) * night;
}