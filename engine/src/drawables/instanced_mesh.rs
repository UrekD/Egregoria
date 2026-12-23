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
    /// Night window-light occupancy multiplier (0..=1); 0 keeps windows dark.
    pub occ: f32,
}

u8slice_impl!(MeshInstance);

const ATTRS: &[VertexAttribute] = &wgpu::vertex_attr_array![
    5 => Float32x3,
    6 => Float32x3,
    7 => Float32x4,
    // Instance step only: night window-light occupancy.
    9 => Float32,
];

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
            occ: 0.0,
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

/// What a static batch (`LodSelect::Batch`, or any mesh with a `max_distance`) needs to be
/// culled and given its LOD when drawn: the world bounds of its instances.
#[derive(Clone)]
pub struct StaticBatch {
    pub bounds: AABB3,
    pub distances: Arc<[f32]>,
    pub max_distance: Option<f32>,
}

/// How a built mesh is drawn: the instances each LOD draws, or the static batch that picks one
/// LOD for all of them.
pub struct DrawPlan {
    pub lod_ranges: Vec<Range<u32>>,
    pub batch: Option<StaticBatch>,
    /// Whether the instance buffer is `sorted` (by LOD) rather than the instances as given.
    pub sorted: bool,
}

/// Plans the draw of `instances` of a mesh with `n_lods` LODs whose farthest point from its
/// origin is `reach` away. `max_distance` only applies to a static batch: with
/// `LodSelect::Instance` on a multi-LOD mesh no batch exists and it has no effect.
pub fn plan_draw(
    lod: &LodSelect,
    max_distance: Option<f32>,
    n_lods: usize,
    instances: &[MeshInstance],
    reach: f32,
    cam_pos: Vec3,
    sorted: &mut Vec<MeshInstance>,
) -> DrawPlan {
    let mut plan = DrawPlan {
        lod_ranges: vec![0..instances.len() as u32],
        batch: None,
        sorted: false,
    };
    match lod {
        LodSelect::Instance(distances) if n_lods > 1 => {
            debug_assert!(
                max_distance.is_none(),
                "with_max_distance has no effect with LodSelect::Instance"
            );
            plan.lod_ranges = bucket_by_lod(instances, distances, n_lods, cam_pos, sorted);
            plan.sorted = true;
        }
        LodSelect::Batch(distances) if n_lods > 1 => {
            plan.batch = Some(StaticBatch {
                bounds: batch_bounds(instances, reach),
                distances: distances.clone().into(),
                max_distance,
            });
        }
        _ if max_distance.is_some() => {
            plan.batch = Some(StaticBatch {
                bounds: batch_bounds(instances, reach),
                distances: Arc::new([]),
                max_distance,
            });
        }
        _ => {}
    }
    plan
}

/// World bounds of every instance, `reach` being the extent of the model around its origin.
fn batch_bounds(instances: &[MeshInstance], reach: f32) -> AABB3 {
    let around = |instance: &MeshInstance| AABB3::centered(instance.pos, Vec3::splat(2.0 * reach));
    let mut bounds = around(&instances[0]);
    for instance in &instances[1..] {
        bounds = bounds.union(around(instance));
    }
    bounds
}

/// The LOD a static batch draws with the camera at `cam_pos`, `None` when it is skipped: out of
/// view (`in_view`, the caller's frustum test of `batch.bounds`) or past its `max_distance`.
pub fn batch_lod(
    batch: &StaticBatch,
    n_lods: usize,
    cam_pos: Vec3,
    in_view: bool,
) -> Option<usize> {
    if !in_view {
        return None;
    }
    let dist = distance_to_bounds(&batch.bounds, cam_pos);
    within_range(dist, batch.max_distance).then(|| lod_for_distance(&batch.distances, n_lods, dist))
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
    /// in every pass: for small static batches that are not worth drawing from afar. The batch
    /// is all the instances, so keep them close together. It needs a static batch
    /// (`LodSelect::Batch`, or a single LOD): with `LodSelect::Instance` on a multi-LOD mesh no
    /// batch is made and this has no effect.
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
        let sphere = self.mesh.lods[0].bounding_sphere;
        let plan = plan_draw(
            &self.lod,
            self.max_distance,
            n_lods,
            &self.instances,
            sphere.center.mag() + sphere.radius,
            cam_pos,
            &mut self.sorted,
        );
        let data = if plan.sorted {
            &self.sorted
        } else {
            &self.instances
        };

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
            lod_ranges: plan.lod_ranges,
            batch: plan.batch,
            shadow_cascades: self.shadow_cascades,
        })
    }
}

#[derive(Clone)]
pub struct InstancedMesh {
    mesh: Mesh,
    instance_buffer: Arc<wgpu::Buffer>,
    n_instances: u32,
    /// The instances each LOD draws.
    lod_ranges: Vec<Range<u32>>,
    batch: Option<StaticBatch>,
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
            let in_view = !cull || gfx.frustrum.intersects(&batch.bounds);
            let cam_pos = gfx.render_params.value().cam_pos;
            let lod = batch_lod(batch, self.mesh.lods.len(), cam_pos, in_view)?;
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
            occ: 0.0,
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

    fn plan(lod: &LodSelect, max_distance: Option<f32>, xs: &[f32]) -> DrawPlan {
        let instances: Vec<_> = xs.iter().map(|&x| at(x)).collect();
        plan_draw(
            lod,
            max_distance,
            3,
            &instances,
            1.0,
            Vec3::ZERO,
            &mut Vec::new(),
        )
    }

    fn lod_from(plan: &DrawPlan, cam_x: f32) -> Option<usize> {
        let cam = Vec3::new(cam_x, 0.0, 0.0);
        batch_lod(plan.batch.as_ref().unwrap(), 3, cam, true)
    }

    #[test]
    fn a_batch_takes_its_lod_and_range_from_its_nearest_instance() {
        let batch = LodSelect::Batch(vec![100.0, 220.0]);
        // One batch over a whole 1 km chunk: a camera near one end draws every instance at
        // LOD 0 and the far end is never out of range.
        let chunk = plan(&batch, Some(300.0), &[0.0, 500.0, 1000.0]);
        assert_eq!(lod_from(&chunk, 0.0), Some(0));
        assert_eq!(lod_from(&chunk, 1.0e4), None);
        assert_eq!(lod_from(&chunk, 600.0), Some(0));
        // Binned in cells, the same camera draws the near cell and drops the far ones.
        let near = plan(&batch, Some(300.0), &[0.0, 40.0]);
        let mid = plan(&batch, Some(300.0), &[500.0, 540.0]);
        let far = plan(&batch, Some(300.0), &[1000.0]);
        assert_eq!(lod_from(&near, 0.0), Some(0));
        assert_eq!(lod_from(&mid, 0.0), None);
        assert_eq!(lod_from(&far, 0.0), None);
        // Cell LODs follow the distance to the cell: 150 m from `near`'s nearest point.
        assert_eq!(lod_from(&near, 190.0), Some(1));
        assert_eq!(lod_from(&near, 270.0), Some(2));
        assert_eq!(lod_from(&near, 400.0), None);
    }

    #[test]
    fn a_batch_out_of_view_is_not_drawn() {
        let batch = plan(&LodSelect::Batch(vec![100.0]), None, &[0.0]);
        let batch = batch.batch.unwrap();
        assert_eq!(batch_lod(&batch, 3, Vec3::ZERO, true), Some(0));
        assert_eq!(batch_lod(&batch, 3, Vec3::ZERO, false), None);
    }

    #[test]
    fn a_max_distance_alone_makes_a_batch_without_lods() {
        let plan = plan(&LodSelect::Highest, Some(300.0), &[0.0]);
        assert_eq!(lod_from(&plan, 200.0), Some(0));
        assert_eq!(lod_from(&plan, 400.0), None);
    }

    #[test]
    fn per_instance_lods_are_bucketed_and_make_no_batch() {
        let plan = plan(&LodSelect::Instance(vec![100.0]), None, &[500.0, 10.0]);
        assert!(plan.batch.is_none() && plan.sorted);
        assert_eq!(plan.lod_ranges[..2], [0..1, 1..2]);
    }

    #[test]
    #[cfg(debug_assertions)]
    #[should_panic(expected = "no effect with LodSelect::Instance")]
    fn a_max_distance_on_per_instance_lods_is_refused() {
        plan(&LodSelect::Instance(vec![100.0]), Some(300.0), &[0.0]);
    }
}
