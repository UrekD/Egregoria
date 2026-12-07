#![allow(clippy::collapsible_else_if)]

use crate::meshbuild::MeshLod;
use crate::pbuffer::PBuffer;
use crate::{Drawable, GfxContext, Mesh, MeshPipeline};
use geom::{Intersect3, LinearColor, Matrix4, Vec3, AABB3};
use std::ops::Range;
use std::sync::Arc;
use wgpu::{BufferUsages, IndexFormat, RenderPass, VertexAttribute, VertexBufferLayout};

/// Cascade mask of a mesh that casts shadows in every cascade.
pub const ALL_CASCADES: u8 = {
    assert!(crate::N_CASCADES <= u8::BITS as usize);
    ((1u16 << crate::N_CASCADES) - 1) as u8
};

#[derive(Copy, Clone)]
#[repr(C)]
pub struct MeshInstance {
    pub pos: Vec3,
    pub dir: Vec3,
    pub tint: LinearColor,
}

u8slice_impl!(MeshInstance);

const ATTRS: &[VertexAttribute] =
    &wgpu::vertex_attr_array![5 => Float32x3, 6 => Float32x3, 7 => Float32x4];

impl MeshInstance {
    pub(crate) const fn desc() -> VertexBufferLayout<'static> {
        VertexBufferLayout {
            array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: ATTRS,
        }
    }
}

/// How an instanced mesh picks which of its LODs to draw.
#[derive(Clone, Debug, Default)]
pub enum LodSelect {
    /// Always the first LOD.
    #[default]
    Highest,
    /// Each instance picks its own LOD when the buffer is built (every frame for dynamic
    /// batches). Ascending distances in meters: one more LOD per distance passed.
    Instance(Vec<f32>),
    /// The whole batch picks one LOD when drawn, from its nearest point to the camera,
    /// and is frustum culled. For static batches, which are built once.
    Batch(Vec<f32>),
}

/// The LOD an instance `dist` meters from the camera draws, given ascending `thresholds`.
/// A mesh with a single LOD always gets it.
pub fn lod_for_distance(thresholds: &[f32], n_lods: usize, dist: f32) -> usize {
    thresholds
        .iter()
        .take_while(|&&threshold| dist >= threshold)
        .count()
        .min(n_lods.saturating_sub(1))
}

/// Whether a mesh whose `cascade_mask` has bit `i` set for cascade `i` is drawn in this pass.
/// `None` is not a shadow pass, which always draws.
pub fn casts_shadow(cascade_mask: u8, cascade: Option<usize>) -> bool {
    cascade.is_none_or(|cascade| {
        u32::try_from(cascade)
            .ok()
            .and_then(|cascade| cascade_mask.checked_shr(cascade))
            .is_some_and(|shifted| shifted & 1 != 0)
    })
}

/// Sorts `instances` into `out` by LOD and returns each LOD's range of `out`.
pub fn bucket_by_lod(
    instances: &[MeshInstance],
    thresholds: &[f32],
    n_lods: usize,
    cam_pos: Vec3,
    out: &mut Vec<MeshInstance>,
) -> Vec<Range<u32>> {
    let lod_of = |instance: &MeshInstance| {
        lod_for_distance(thresholds, n_lods, (instance.pos - cam_pos).mag())
    };
    let mut starts = vec![0u32; n_lods + 1];
    for instance in instances {
        starts[lod_of(instance) + 1] += 1;
    }
    for lod in 0..n_lods {
        starts[lod + 1] += starts[lod];
    }
    let ranges = (0..n_lods)
        .map(|lod| starts[lod]..starts[lod + 1])
        .collect();
    out.clear();
    out.resize(
        instances.len(),
        instances.first().copied().unwrap_or(MeshInstance {
            pos: Vec3::ZERO,
            dir: Vec3::X,
            tint: LinearColor::WHITE,
        }),
    );
    for instance in instances {
        let lod = lod_of(instance);
        out[starts[lod] as usize] = *instance;
        starts[lod] += 1;
    }
    ranges
}

/// Whether a batch `dist` meters away is drawn, given its optional `max_distance`.
pub fn within_range(dist: f32, max_distance: Option<f32>) -> bool {
    max_distance.is_none_or(|max| dist <= max)
}

/// Distance from `p` to the closest point of `bounds`, 0 inside.
pub fn distance_to_bounds(bounds: &AABB3, p: Vec3) -> f32 {
    let closest = Vec3::new(
        p.x.clamp(bounds.ll.x, bounds.ur.x),
        p.y.clamp(bounds.ll.y, bounds.ur.y),
        p.z.clamp(bounds.ll.z, bounds.ur.z),
    );
    (p - closest).mag()
}

pub struct InstancedMeshBuilder<const PERSISTENT: bool> {
    mesh: Mesh,
    ibuffer: PBuffer,
    pub instances: Vec<MeshInstance>,
    lod: LodSelect,
    shadow_cascades: u8,
    max_distance: Option<f32>,
    sorted: Vec<MeshInstance>,
}

impl<const PERSISTENT: bool> InstancedMeshBuilder<PERSISTENT> {
    pub fn new(mesh: Mesh) -> Self {
        InstancedMeshBuilder {
            mesh,
            instances: Vec::with_capacity(4),
            ibuffer: PBuffer::new(BufferUsages::VERTEX),
            lod: LodSelect::Highest,
            shadow_cascades: ALL_CASCADES,
            max_distance: None,
            sorted: Vec::new(),
        }
    }

    pub fn new_ref(mesh: &Mesh) -> Self {
        Self::new(mesh.clone())
    }

    /// Chooses the LOD of the meshes this builds. Meshes with a single LOD are unaffected.
    pub fn with_lod(mut self, lod: LodSelect) -> Self {
        self.lod = lod;
        self
    }

    /// Restricts the shadow cascades the meshes this builds are drawn in: bit `i` is cascade `i`.
    pub fn with_shadow_cascades(mut self, mask: u8) -> Self {
        self.shadow_cascades = mask;
        self
    }

    /// Skips the whole batch once its nearest point is further than `meters` from the camera,
    /// in every pass: for small static batches that are not worth drawing from afar.
    pub fn with_max_distance(mut self, meters: f32) -> Self {
        self.max_distance = Some(meters);
        self
    }

    pub fn build(&mut self, gfx: &GfxContext) -> Option<InstancedMesh> {
        if self.instances.is_empty() {
            return None;
        }

        let n_lods = self.mesh.lods.len();
        let cam_pos = gfx.render_params.value().cam_pos;
        let mut lod_ranges = vec![0..self.instances.len() as u32];
        let mut batch = None;
        let mut data = &self.instances;
        match &self.lod {
            LodSelect::Instance(distances) if n_lods > 1 => {
                lod_ranges = bucket_by_lod(
                    &self.instances,
                    distances,
                    n_lods,
                    cam_pos,
                    &mut self.sorted,
                );
                data = &self.sorted;
            }
            LodSelect::Batch(distances) if n_lods > 1 => {
                batch = Some(Batch {
                    bounds: self.batch_bounds(),
                    distances: distances.clone().into(),
                    max_distance: self.max_distance,
                });
            }
            _ if self.max_distance.is_some() => {
                batch = Some(Batch {
                    bounds: self.batch_bounds(),
                    distances: Arc::new([]),
                    max_distance: self.max_distance,
                });
            }
            _ => {}
        }

        let mut temp;
        let ibuffer;
        if PERSISTENT {
            ibuffer = &mut self.ibuffer;
        } else {
            temp = PBuffer::new(BufferUsages::VERTEX);
            ibuffer = &mut temp;
        }

        ibuffer.write(gfx, bytemuck::cast_slice(data));

        Some(InstancedMesh {
            mesh: self.mesh.clone(),
            instance_buffer: ibuffer.inner()?,
            n_instances: self.instances.len() as u32,
            lod_ranges,
            batch,
            shadow_cascades: self.shadow_cascades,
        })
    }

    /// World bounds of every instance, including the extent of the model.
    fn batch_bounds(&self) -> AABB3 {
        let sphere = self.mesh.lods[0].bounding_sphere;
        let reach = sphere.center.mag() + sphere.radius;
        let mut bounds = AABB3::centered(self.instances[0].pos, Vec3::splat(2.0 * reach));
        for instance in &self.instances[1..] {
            bounds = bounds.union(AABB3::centered(instance.pos, Vec3::splat(2.0 * reach)));
        }
        bounds
    }
}

#[derive(Clone)]
struct Batch {
    bounds: AABB3,
    distances: Arc<[f32]>,
    max_distance: Option<f32>,
}

#[derive(Clone)]
pub struct InstancedMesh {
    mesh: Mesh,
    instance_buffer: Arc<wgpu::Buffer>,
    n_instances: u32,
    /// The instances each LOD draws.
    lod_ranges: Vec<Range<u32>>,
    batch: Option<Batch>,
    shadow_cascades: u8,
}

impl InstancedMesh {
    /// The LODs to draw and the instances each draws. Culls batches outside the view when
    /// `cull`: shadow passes must not, off-screen casters shadow what is on screen.
    fn visible_lods<'a>(
        &'a self,
        gfx: &GfxContext,
        cull: bool,
    ) -> impl Iterator<Item = (&'a MeshLod, Range<u32>)> + 'a {
        let batch = self.batch.as_ref().and_then(|batch| {
            if cull && !gfx.frustrum.intersects(&batch.bounds) {
                return None;
            }
            let dist = distance_to_bounds(&batch.bounds, gfx.render_params.value().cam_pos);
            if !within_range(dist, batch.max_distance) {
                return None;
            }
            let lod = lod_for_distance(&batch.distances, self.mesh.lods.len(), dist);
            Some((&self.mesh.lods[lod], 0..self.n_instances))
        });
        let per_instance = self
            .batch
            .is_none()
            .then(|| self.mesh.lods.iter().zip(self.lod_ranges.iter().cloned()))
            .into_iter()
            .flatten()
            .filter(|(_, range)| !range.is_empty());
        batch.into_iter().chain(per_instance)
    }
}

impl Drawable for InstancedMesh {
    fn draw<'a>(&'a self, gfx: &'a GfxContext, rp: &mut RenderPass<'a>) {
        rp.set_bind_group(1, &gfx.simplelit_bg, &[]);
        rp.set_vertex_buffer(0, self.mesh.vertex_buffer.slice(..));
        rp.set_vertex_buffer(1, self.instance_buffer.slice(..));
        rp.set_index_buffer(self.mesh.index_buffer.slice(..), IndexFormat::Uint32);

        for (lod, instances) in self.visible_lods(gfx, true) {
            for (mat, indices) in &lod.primitives {
                let mat = gfx.material(*mat);
                let pipeline = gfx.get_pipeline(MeshPipeline {
                    offscreen_render: false,
                    instanced: true,
                    alpha: false,
                    smap: false,
                    depth: false,
                });
                rp.set_pipeline(pipeline);
                rp.set_bind_group(2, &mat.bg, &[]);
                rp.draw_indexed(indices.clone(), 0, instances.clone());
                gfx.perf
                    .drawcall((indices.end - indices.start) / 3 * instances.len() as u32);
            }
        }
    }

    fn draw_depth<'a>(
        &'a self,
        gfx: &'a GfxContext,
        rp: &mut RenderPass<'a>,
        shadow_cascade: Option<&Matrix4>,
    ) {
        let cascade = shadow_cascade.and_then(|proj| gfx.cascade_index(proj));
        if !casts_shadow(self.shadow_cascades, cascade) {
            return;
        }

        rp.set_vertex_buffer(0, self.mesh.vertex_buffer.slice(..));
        rp.set_vertex_buffer(1, self.instance_buffer.slice(..));
        rp.set_index_buffer(self.mesh.index_buffer.slice(..), IndexFormat::Uint32);

        for (lod, instances) in self.visible_lods(gfx, shadow_cascade.is_none()) {
            for (mat, indices) in &lod.primitives {
                let mat = gfx.material(*mat);
                rp.set_pipeline(gfx.get_pipeline(MeshPipeline {
                    offscreen_render: false,
                    instanced: true,
                    alpha: mat.transparent,
                    smap: shadow_cascade.is_some(),
                    depth: true,
                }));

                if mat.transparent {
                    rp.set_bind_group(1, &mat.bg, &[]);
                }
                rp.draw_indexed(indices.clone(), 0, instances.clone());
                gfx.perf.depth_drawcall(
                    (indices.end - indices.start) / 3 * instances.len() as u32,
                    shadow_cascade.is_some(),
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f32) -> MeshInstance {
        MeshInstance {
            pos: Vec3::new(x, 0.0, 0.0),
            dir: Vec3::X,
            tint: LinearColor::WHITE,
        }
    }

    #[test]
    fn lod_follows_the_distance_thresholds() {
        let thresholds = [150.0, 400.0];
        assert_eq!(lod_for_distance(&thresholds, 3, 0.0), 0);
        assert_eq!(lod_for_distance(&thresholds, 3, 149.9), 0);
        assert_eq!(lod_for_distance(&thresholds, 3, 150.0), 1);
        assert_eq!(lod_for_distance(&thresholds, 3, 399.9), 1);
        assert_eq!(lod_for_distance(&thresholds, 3, 400.0), 2);
        assert_eq!(lod_for_distance(&thresholds, 3, 1.0e6), 2);
    }

    #[test]
    fn a_batch_past_its_max_distance_is_not_drawn() {
        assert!(within_range(1.0e6, None));
        assert!(within_range(299.9, Some(300.0)));
        assert!(within_range(300.0, Some(300.0)));
        assert!(!within_range(300.1, Some(300.0)));
    }

    #[test]
    fn lod_never_exceeds_what_the_mesh_has() {
        assert_eq!(lod_for_distance(&[150.0], 2, 1.0e6), 1);
        assert_eq!(lod_for_distance(&[150.0, 400.0], 2, 1.0e6), 1);
        // A mesh without LODs behaves as before.
        assert_eq!(lod_for_distance(&[150.0], 1, 1.0e6), 0);
        assert_eq!(lod_for_distance(&[150.0], 0, 1.0e6), 0);
        assert_eq!(lod_for_distance(&[], 3, 1.0e6), 0);
    }

    #[test]
    fn instances_are_bucketed_by_lod_from_the_camera() {
        let instances = [at(500.0), at(10.0), at(200.0), at(120.0), at(-300.0)];
        let mut out = Vec::new();
        let ranges = bucket_by_lod(&instances, &[150.0], 2, Vec3::ZERO, &mut out);
        assert_eq!(ranges, vec![0..2, 2..5]);
        let xs: Vec<f32> = out.iter().map(|instance| instance.pos.x).collect();
        assert_eq!(&xs[..2], &[10.0, 120.0]);
        let mut far = xs[2..].to_vec();
        far.sort_by(f32::total_cmp);
        assert_eq!(far, [-300.0, 200.0, 500.0]);

        // The camera decides, not the origin.
        let ranges = bucket_by_lod(
            &instances,
            &[150.0],
            2,
            Vec3::new(500.0, 0.0, 0.0),
            &mut out,
        );
        assert_eq!(ranges, vec![0..1, 1..5]);
        assert_eq!(out[0].pos.x, 500.0);
    }

    #[test]
    fn bucketing_one_lod_keeps_every_instance() {
        let instances = [at(1.0), at(2.0), at(3.0)];
        let mut out = Vec::new();
        let ranges = bucket_by_lod(&instances, &[150.0], 1, Vec3::ZERO, &mut out);
        assert_eq!(ranges, vec![0..3]);
        assert_eq!(out.len(), 3);
        assert!(bucket_by_lod(&[], &[150.0], 2, Vec3::ZERO, &mut out) == vec![0..0, 0..0]);
        assert!(out.is_empty());
    }

    #[test]
    fn cascade_mask_selects_shadow_passes() {
        let near_only = 0b0011;
        assert!(casts_shadow(near_only, Some(0)));
        assert!(casts_shadow(near_only, Some(1)));
        assert!(!casts_shadow(near_only, Some(2)));
        assert!(!casts_shadow(near_only, Some(3)));
        // The depth prepass is not a cascade.
        assert!(casts_shadow(near_only, None));
        assert!(casts_shadow(0, None));
        for cascade in 0..crate::N_CASCADES {
            assert!(casts_shadow(ALL_CASCADES, Some(cascade)));
        }
        assert_eq!(ALL_CASCADES.count_ones() as usize, crate::N_CASCADES);
    }

    #[test]
    fn a_cascade_beyond_the_mask_width_does_not_panic() {
        assert!(!casts_shadow(ALL_CASCADES, Some(8)));
        assert!(!casts_shadow(u8::MAX, Some(usize::MAX)));
    }

    #[test]
    fn batch_distance_is_to_the_nearest_point() {
        let bounds = AABB3::new(Vec3::new(100.0, -10.0, 0.0), Vec3::new(200.0, 10.0, 5.0));
        assert_eq!(distance_to_bounds(&bounds, Vec3::new(150.0, 0.0, 1.0)), 0.0);
        assert_eq!(distance_to_bounds(&bounds, Vec3::new(0.0, 0.0, 1.0)), 100.0);
        assert_eq!(
            distance_to_bounds(&bounds, Vec3::new(203.0, 14.0, 1.0)),
            5.0
        );
    }
}
