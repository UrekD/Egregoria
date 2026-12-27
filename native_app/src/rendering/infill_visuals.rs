//! Terrain-draped, depth-tested placeholders. The worker only sees promoted snapshots.
//! A single in-flight job bounds retained maps. Newer edits accumulate while it runs.
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

use common::ChunkID_128;
use engine::{FrameContext, Mesh, MeshBuilder, MeshVertex};
use geom::{Color, Intersect, LinearColor, Vec2, AABB, OBB};
use simulation::map::blocks::BlockKey;
use simulation::map::infill::source::{InfillDelta, InfillSource};
use simulation::map::infill::voids::{Cell, Raster};
use simulation::map::{RenderMap, SubscriberChunkID, UpdateType};

use super::building_props::ChunkProps;
use super::map_rendering::terrain::GroundCell;
use super::map_rendering::yard::chunk_exclusions;
use super::world_snapshot::ViewStamp;

const INFILL_PLACEHOLDER_HEX: u64 = 0x2E6B5E;
const SLICE: Duration = Duration::from_millis(2);
const UPLOAD_CAP: usize = 4;
const PATCH_SIDE: usize = 8;

#[derive(Default)]
struct InfillVisuals {
    quads: BTreeMap<BlockKey, (Vec2, Vec2)>,
}

impl InfillVisuals {
    fn apply_delta(&mut self, delta: &InfillDelta) {
        if delta.full {
            self.quads.clear();
        }
        for key in &delta.invalidated {
            self.quads.remove(key);
        }
        for (key, raster) in &delta.rebuilt {
            self.quads.remove(key);
            if let Some(extent) = raster_extent(&raster.raster) {
                self.quads.insert(*key, extent);
            }
        }
    }

    #[cfg(test)]
    fn len(&self) -> usize {
        self.quads.len()
    }
}

/// Pick one contiguous patch inside free world cells. For each bottom-right corner
/// try widths 1..=8, keeping the minimum free height across the columns.
fn raster_extent(raster: &Raster) -> Option<(Vec2, Vec2)> {
    let mut heights = vec![0usize; raster.w as usize];
    let mut best = None;
    let mut area = 0;
    for y in 0..raster.h as i32 {
        for x in 0..raster.w as usize {
            if raster.get(x as i32, y) != Cell::Free {
                heights[x] = 0;
                continue;
            }
            heights[x] += 1;
            let mut height = PATCH_SIDE;
            for width in 1..=PATCH_SIDE.min(x + 1) {
                height = height.min(heights[x + 1 - width]);
                if height == 0 {
                    break;
                }
                if width * height > area {
                    area = width * height;
                    let ur = raster.center(x as i32, y) + Vec2::splat(0.5);
                    best = Some((ur - Vec2::new(width as f32, height as f32), ur));
                    if area == PATCH_SIDE * PATCH_SIDE {
                        return best;
                    }
                }
            }
        }
    }
    best
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Revision {
    generation: u64,
    epoch: u64,
    zones: u64,
}

impl Revision {
    fn new(map: &RenderMap, stamp: ViewStamp) -> Self {
        Self {
            generation: stamp.generation,
            epoch: stamp.map_epoch,
            zones: map.zone_generation(),
        }
    }
}

#[derive(Default)]
struct Edits {
    full: bool,
    chunks: BTreeMap<SubscriberChunkID, UpdateType>,
    regions: Arc<Vec<AABB>>,
}

#[derive(Default)]
struct Worker {
    source: InfillSource,
    revision: Option<Revision>,
    focus: Option<ChunkID_128>,
    props: Arc<[Arc<ChunkProps>]>,
    visuals: InfillVisuals,
    ready: VecDeque<BlockKey>,
    evicted: BTreeSet<BlockKey>,
}

impl Worker {
    fn advance(
        &mut self,
        map: &RenderMap,
        rev: Revision,
        focus: ChunkID_128,
        edits: Option<Edits>,
    ) {
        let start = Instant::now();
        let mut delta = InfillDelta::default();
        if let Some(edits) = edits {
            delta = self.source.refresh_with_regions(
                map,
                &edits.chunks,
                edits.full,
                focus.center(),
                Some(&edits.regions),
            );
            self.revision = Some(rev);
        } else if self.focus != Some(focus) {
            delta.invalidated = self.source.focus(focus.center());
        }
        self.focus = Some(focus);
        if delta.full {
            self.evicted.extend(self.visuals.quads.keys().copied());
            self.ready.clear();
        }
        self.evicted.extend(delta.invalidated.iter().copied());
        self.ready.retain(|key| !delta.invalidated.contains(key));
        // Expensive individual rasters and road diffs are off the frame thread. At least
        // one face advances per job, including jobs following a large road diff.
        for n in 0..UPLOAD_CAP {
            if !self.source.has_work() || (n > 0 && start.elapsed() >= SLICE) {
                break;
            }
            let Some(key) = self.source.build_next(map) else {
                continue;
            };
            let block = self.source.index().get(key).unwrap();
            let mut face = self.source.raster(key).unwrap().clone();
            let raster = &mut face.raster;
            raster.mark_trees(&face.trees);
            // Along a diagonal curb or hole, a cell's centre alone cannot certify clearance.
            for ring in std::iter::once(&block.curb).chain(&block.holes) {
                for edge in ring.segments() {
                    raster.mark_stroke(&[edge.src, edge.dst], 0.);
                }
            }
            let bounds = block.aabb.expand(1.);
            for polygon in chunk_exclusions(map, bounds) {
                if polygon.len() < 3 {
                    continue;
                }
                let poly = geom::Polygon(polygon);
                raster.mark_inside(&poly);
                for edge in poly.segments() {
                    raster.mark_stroke(&[edge.src, edge.dst], 0.);
                }
            }
            // These are the renderer's world-space model bounds, after scaling and rotation.
            for cell in self.props.iter().flat_map(|chunk| chunk.cells.values()) {
                if !ground_bounds(cell.bounds).intersects(&bounds) {
                    continue;
                }
                for prop in &cell.picks {
                    raster.mark_obb(&OBB::from(&ground_bounds(prop.aabb)));
                }
            }
            delta.rebuilt.push((key, face));
        }
        self.visuals.apply_delta(&delta);
        self.ready.extend(
            delta
                .rebuilt
                .iter()
                .map(|(key, _)| *key)
                .filter(|k| self.visuals.quads.contains_key(k)),
        );
    }

    fn upload(
        &mut self,
        rev: Revision,
        pending: Option<&Edits>,
        mut send: impl FnMut(BlockKey, (Vec2, Vec2), AABB),
    ) {
        let Some(built) = self.revision else { return };
        // A partial promotion describes all changes since the in-flight job.
        // Without that journal even a zones-only mismatch must fail closed.
        if built.generation != rev.generation
            || pending.is_some_and(|e| e.full)
            || (built != rev && pending.is_none())
        {
            return;
        }
        let deadline = Instant::now() + SLICE;
        let mut sent = 0;
        for _ in 0..self.ready.len() {
            if sent == UPLOAD_CAP || (sent > 0 && Instant::now() >= deadline) {
                break;
            }
            let key = self.ready.pop_front().unwrap();
            let patch = self.visuals.quads[&key];
            let bounds = self
                .source
                .index()
                .get(key)
                .map_or_else(|| AABB::new_ll_ur(patch.0, patch.1), |block| block.aabb);
            if pending.is_some_and(|e| overlaps(&e.regions, bounds)) {
                // Refresh will evict stale faces. Retain conservative matches until
                // then so a false positive cannot permanently lose a queued upload.
                self.ready.push_back(key);
                continue;
            }
            send(key, patch, bounds);
            sent += 1;
        }
    }
}

fn overlaps(regions: &[AABB], bounds: AABB) -> bool {
    regions.iter().any(|area| bounds.intersects(area))
}

fn ground_bounds(bb: geom::AABB3) -> AABB {
    AABB::new_ll_ur(bb.ll.xy(), bb.ur.xy())
}

/// A rebuilt chunk can include many unchanged picks. Compare only the ground
/// projections of the model boxes, skipping chunks shared across snapshots.
fn prop_changes(before: &[Arc<ChunkProps>], after: &[Arc<ChunkProps>]) -> Vec<AABB> {
    if before.len() == after.len() && before.iter().zip(after).all(|(a, b)| Arc::ptr_eq(a, b)) {
        return Vec::new();
    }
    let boxes = |a: &[Arc<ChunkProps>], b: &[Arc<ChunkProps>]| {
        let shared: BTreeSet<_> = b.iter().map(Arc::as_ptr).collect();
        a.iter()
            .filter(|chunk| !shared.contains(&Arc::as_ptr(chunk)))
            .flat_map(|chunk| chunk.cells.values())
            .flat_map(|cell| &cell.picks)
            .map(|pick| {
                let bounds = ground_bounds(pick.aabb);
                let key = [bounds.ll.x, bounds.ll.y, bounds.ur.x, bounds.ur.y].map(f32::to_bits);
                (key, bounds)
            })
            .collect::<BTreeMap<_, _>>()
    };
    let old = boxes(before, after);
    let new = boxes(after, before);
    let mut dirty = Vec::new();
    for (a, b) in [(&old, &new), (&new, &old)] {
        dirty.extend(
            a.iter()
                .filter_map(|(key, &area)| (!b.contains_key(key)).then_some(area)),
        );
    }
    dirty
}

pub(crate) struct InfillRenderer<M = Arc<Mesh>> {
    worker: Worker,
    running: Option<mpsc::Receiver<Worker>>,
    pending: Option<Edits>,
    current: Option<(u64, Revision)>,
    in_flight: Arc<Vec<AABB>>,
    latest_props: Arc<[Arc<ChunkProps>]>,
    meshes: BTreeMap<BlockKey, (Vec2, AABB, M)>,
}

impl<M> Default for InfillRenderer<M> {
    fn default() -> Self {
        Self {
            worker: Worker::default(),
            running: None,
            pending: None,
            current: None,
            in_flight: Arc::default(),
            latest_props: Arc::default(),
            meshes: BTreeMap::new(),
        }
    }
}

impl InfillRenderer {
    pub fn set_enabled<I: Iterator<Item = Arc<ChunkProps>>>(
        slot: &mut Option<Self>,
        enabled: bool,
        props: impl FnOnce() -> I,
    ) {
        if !enabled {
            *slot = None;
        } else if slot.is_none() {
            let mut renderer = Self::default();
            renderer.promote(&BTreeMap::new(), None::<std::iter::Empty<AABB>>, props());
            *slot = Some(renderer);
        }
    }

    pub fn draw(
        &mut self,
        map: &Arc<RenderMap>,
        stamp: ViewStamp,
        camera: Vec2,
        ctx: &mut FrameContext<'_>,
    ) {
        self.prepare(
            map,
            stamp,
            camera,
            |ll, ur| build_patch(map, ll, ur, ctx).map(Arc::new),
            rayon::spawn,
        );
        for mesh in self.drawable(Revision::new(map, stamp), camera) {
            ctx.draw(mesh.clone());
        }
    }
}

impl<M> InfillRenderer<M> {
    pub fn promote(
        &mut self,
        chunks: &BTreeMap<SubscriberChunkID, UpdateType>,
        regions: Option<impl Iterator<Item = AABB>>,
        props: impl Iterator<Item = Arc<ChunkProps>>,
    ) {
        let edits = self.pending.get_or_insert_with(Edits::default);
        let props: Arc<[_]> = props.collect();
        if let Some(regions) = regions {
            if !edits.full {
                let dirty = Arc::make_mut(&mut edits.regions);
                // Pad once for the rounded raster fringe. The worker and draw path
                // share these same bounds even when several promotions coalesce.
                dirty.extend(
                    regions
                        .chain(prop_changes(&self.latest_props, &props))
                        .map(|area| area.expand(2.)),
                );
                for (&chunk, &kind) in chunks {
                    *edits.chunks.entry(chunk).or_insert(UpdateType::empty()) |= kind;
                }
            }
        } else {
            self.meshes.clear();
            edits.full = true;
        }
        self.latest_props = props;
    }

    fn prepare(
        &mut self,
        map: &Arc<RenderMap>,
        stamp: ViewStamp,
        camera: Vec2,
        mut upload: impl FnMut(Vec2, Vec2) -> Option<M>,
        spawn: impl FnOnce(Box<dyn FnOnce() + Send>),
    ) {
        let rev = Revision::new(map, stamp);
        let focus = ChunkID_128::new(camera);
        if self.current.is_some_and(|(world, old)| {
            map.identity() != world
                || old.generation != rev.generation
                || (old != rev && self.pending.is_none())
        }) {
            self.meshes.clear();
            self.pending.get_or_insert_with(Edits::default).full = true;
        }
        self.current = Some((map.identity(), rev));
        if let Some(rx) = &self.running {
            match rx.try_recv() {
                Ok(worker) => {
                    self.in_flight = Arc::default();
                    self.worker = worker;
                    self.running = None;
                }
                Err(mpsc::TryRecvError::Empty) => (),
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.running = None;
                    self.meshes.clear();
                    self.pending.get_or_insert_with(Edits::default).full = true;
                }
            }
        }
        if self.running.is_none() {
            for key in std::mem::take(&mut self.worker.evicted) {
                self.meshes.remove(&key);
            }
            self.worker
                .upload(rev, self.pending.as_ref(), |key, (ll, ur), bounds| {
                    if let Some(mesh) = upload(ll, ur) {
                        self.meshes.insert(key, ((ll + ur) * 0.5, bounds, mesh));
                    }
                });
            if self.pending.is_some()
                || self.worker.focus != Some(focus)
                || self.worker.source.has_work()
            {
                let mut worker = std::mem::take(&mut self.worker);
                worker.props = self.latest_props.clone();
                let edits = self.pending.take();
                if let Some(changes) = &edits {
                    self.in_flight = changes.regions.clone();
                }
                let map = map.clone();
                let (tx, rx) = mpsc::channel();
                self.running = Some(rx);
                spawn(Box::new(move || {
                    worker.advance(&map, rev, focus, edits);
                    let _ = tx.send(worker);
                }));
            }
        }
    }

    fn drawable(&self, rev: Revision, camera: Vec2) -> impl Iterator<Item = &M> {
        let valid = self.current.is_some_and(|(_, current)| current == rev);
        self.meshes.values().filter_map(move |(p, bounds, mesh)| {
            (valid
                && camera.distance2(*p) <= 600. * 600.
                && !overlaps(&self.in_flight, *bounds)
                && !self
                    .pending
                    .as_ref()
                    .is_some_and(|e| e.full || overlaps(&e.regions, *bounds)))
            .then_some(mesh)
        })
    }
}

fn build_patch(map: &RenderMap, ll: Vec2, ur: Vec2, ctx: &mut FrameContext<'_>) -> Option<Mesh> {
    let mut mesh = MeshBuilder::<false>::new(ctx.gfx.tess_material);
    emit_patch(map, ll, ur, &mut mesh)?;
    mesh.build(ctx.gfx)
}

fn emit_patch(map: &RenderMap, ll: Vec2, ur: Vec2, mesh: &mut MeshBuilder<false>) -> Option<()> {
    let upper = map.environment().bounds().ur - Vec2::splat(0.01);
    emit_patch_geometry(
        ll,
        ur,
        mesh,
        &|p| map.environment().true_height(p.min(upper)),
        |square| {
            map.environment()
                .intersects_water(&geom::Polygon(square.points().to_vec()))
        },
    )
}

pub(super) fn emit_patch_geometry(
    ll: Vec2,
    ur: Vec2,
    mesh: &mut MeshBuilder<false>,
    sample: &dyn Fn(Vec2) -> Option<f32>,
    wet: impl Fn(AABB) -> bool,
) -> Option<()> {
    let color: LinearColor = Color::from_hex(INFILL_PLACEHOLDER_HEX).into();
    let mut cell = None;
    // Dropping single wet squares would leave a stepped shore.
    if wet(AABB::new_ll_ur(ll, ur)) {
        return None;
    }
    for y in ll.y as i32..ur.y as i32 {
        for x in ll.x as i32..ur.x as i32 {
            let square = AABB::new_ll_size(Vec2::new(x as f32, y as f32), Vec2::splat(1.));
            let ground = GroundCell::at(&mut cell, square.ll, sample)?;
            let mut vertices = [MeshVertex::default(); 4];
            for (v, p) in vertices.iter_mut().zip(square.points()) {
                v.position = p.z(ground.height(p) + 0.03).into();
                v.color = color.into();
            }
            mesh.extend(None, &vertices, &ground.indices);
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use simulation::map::infill::voids::{Cell, Frame};
    use simulation::map::BlockRaster;

    fn key(n: u64) -> BlockKey {
        BlockKey(simulation::map::blocks::HalfEdge {
            road: simulation::map::RoadID::from(slotmapd::KeyData::from_ffi(n)),
            forward: false,
        })
    }

    fn raster_at(x: f32, y: f32) -> BlockRaster {
        BlockRaster {
            raster: Raster::new(Frame::new(Vec2::X), (x as i32, y as i32), 4, 6, Cell::Free),
            curb_runs: Vec::new(),
            trees: Vec::new(),
        }
    }

    #[test]
    fn infill_visuals_track_rebuilds_and_evictions() {
        let mut visuals = InfillVisuals::default();
        let delta = InfillDelta {
            full: false,
            invalidated: [key(1)].into_iter().collect(),
            rebuilt: vec![(key(2), raster_at(10.0, 20.0))],
        };
        visuals.apply_delta(&delta);
        assert_eq!(
            visuals.len(),
            1,
            "rebuilt faces get a quad, evicted ones none"
        );

        // Rebuilding the same face replaces its quad: no duplicates.
        let delta = InfillDelta {
            full: false,
            invalidated: Default::default(),
            rebuilt: vec![(key(2), raster_at(30.0, 40.0))],
        };
        visuals.apply_delta(&delta);
        assert_eq!(visuals.len(), 1);
        let (ll, ur) = visuals.quads[&key(2)];
        assert_eq!(
            ll,
            Vec2::new(30.0, 40.0),
            "the extent follows the new raster"
        );
        assert_eq!(ur, Vec2::new(34.0, 46.0));

        // A deletion evicts without rebuilding.
        let delta = InfillDelta {
            full: false,
            invalidated: [key(2)].into_iter().collect(),
            rebuilt: Vec::new(),
        };
        visuals.apply_delta(&delta);
        assert_eq!(visuals.len(), 0, "evicted faces lose their quad");

        // A full refresh restarts the set.
        visuals.apply_delta(&InfillDelta {
            full: true,
            ..Default::default()
        });
        assert_eq!(visuals.len(), 0);
    }

    #[test]
    fn infill_never_decorates_occupied_ground() {
        let mut face = raster_at(12., 22.);
        face.raster = Raster::new(Frame::WORLD, (12, 22), 6, 6, Cell::Occupied);
        let mut visuals = InfillVisuals::default();
        visuals.apply_delta(&InfillDelta {
            rebuilt: vec![(key(3), face)],
            ..Default::default()
        });
        assert_eq!(visuals.len(), 0);
    }

    #[test]
    fn infill_upload_checks_zone_generation_and_carries_over_fairly() {
        let rev = Revision {
            generation: 1,
            epoch: 4,
            zones: 10,
        };
        let stale = Revision { zones: 9, ..rev };
        let mut worker = Worker {
            revision: Some(stale),
            ..Default::default()
        };
        let mut expected = Vec::new();
        for n in 1..=13 {
            expected.push(key(n));
            worker.ready.push_back(key(n));
            worker
                .visuals
                .quads
                .insert(key(n), (Vec2::ZERO, Vec2::splat(1.)));
        }
        worker.upload(rev, None, |_, _, _| {
            panic!("stale zone revision reached the GPU")
        });
        assert_eq!(worker.ready.len(), expected.len());
        worker.revision = Some(rev);
        let mut uploaded = Vec::new();
        while !worker.ready.is_empty() {
            let start = uploaded.len();
            worker.upload(rev, None, |k, _, _| uploaded.push(k));
            assert!((1..=UPLOAD_CAP).contains(&(uploaded.len() - start)));
        }
        assert_eq!(uploaded, expected);
    }

    #[test]
    fn infill_patch_never_bridges_an_occupied_strip() {
        let mut face = raster_at(12., 22.);
        for y in 0..6 {
            face.raster.set(1, y, Cell::Occupied);
        }
        let (ll, ur) = raster_extent(&face.raster).unwrap();
        assert_eq!(ll, Vec2::new(14., 22.));
        assert_eq!(ur, Vec2::new(16., 28.));
    }

    /// A patch that keeps only its dry squares ends in 1 m steps at the shore.
    #[test]
    fn infill_patch_touching_water_is_left_out() {
        let patch = |shore: f32| {
            let mut mesh = MeshBuilder::<false>::new_without_mat();
            let water = AABB::new_ll_ur(Vec2::new(shore, -50.), Vec2::splat(50.));
            emit_patch_geometry(
                Vec2::ZERO,
                Vec2::splat(8.),
                &mut mesh,
                &|_| Some(0.),
                |area| area.intersects(&water),
            );
            mesh.mk_tess().indices.len() / 3
        };
        assert_eq!(patch(9.), 8 * 8 * 2);
        assert_eq!(patch(5.5), 0);
    }

    #[test]
    fn infill_disabled_drops_queues_and_enable_needs_no_map_edit() {
        let mut slot = None;
        InfillRenderer::set_enabled(&mut slot, false, || -> std::iter::Empty<_> {
            panic!("disabled infill touched props")
        });
        assert!(slot.is_none());
        InfillRenderer::set_enabled(&mut slot, true, std::iter::empty);
        assert!(slot.as_ref().unwrap().pending.as_ref().unwrap().full);
        InfillRenderer::set_enabled(&mut slot, true, || -> std::iter::Empty<_> {
            panic!("idle frame requeued")
        });
        InfillRenderer::set_enabled(&mut slot, false, std::iter::empty);
        assert!(slot.is_none());
    }

    #[test]
    fn infill_draw_survives_promotions_before_worker_completion() {
        let mut city = scenarios::ScenarioCtx::new(simulation::SimulationOptions {
            terrain_size: simulation::NewGameOptions::MIN_TERRAIN_CHUNKS,
            preset: simulation::MapPreset::Flat,
            save_replay: false,
            ..simulation::SimulationOptions::LEGACY
        });
        scenarios::builders::grid_city(&mut city, Vec2::splat(32.), 4, 4, 80.);
        use crate::rendering::map_rendering::MapStaging;
        use simulation::map::{lotfill, Density, ZoneGrid, ZoneKind};
        use simulation::world_command::WorldCommand;

        let mut changes = city.sim.map().subscribe(UpdateType::all());
        let mut previous = None;
        let camera = Vec2::splat(160.);
        let mut renderer = InfillRenderer::<usize>::default();
        let mut job: Option<Box<dyn FnOnce() + Send>> = None;
        let mut uploaded = 0;
        let mut visible = BTreeSet::new();
        let distant = Vec2::splat(900.);
        let mut painted = false;
        assert_eq!(
            SubscriberChunkID::new(camera),
            SubscriberChunkID::new(distant)
        );
        for epoch in 1..=20 {
            let full = epoch == 1 || epoch == 15;
            let paint = |pos, on: bool| WorldCommand::ZonePaint {
                area: OBB::new(pos, Vec2::X, 16., 16.),
                kind: on.then_some(ZoneKind::Residential),
                density: Density::Low,
            };
            // Change all nine faces on frame 13, then just one on frame 19.
            // Every other edit is in the same subscriber bucket, outside the view.
            let mut covered = None;
            if epoch == 13 {
                for x in [72., 152., 232.] {
                    for y in [72., 152., 232.] {
                        city.sim.apply_commands([&paint(Vec2::new(x, y), true)]);
                    }
                }
            } else if epoch == 19 {
                let &(p, _, mesh) = renderer.meshes.values().next().unwrap();
                covered = Some(mesh);
                city.sim.apply_commands([&paint(p, true)]);
            } else {
                painted = !painted;
                city.sim.apply_commands([&paint(distant, painted)]);
            }
            let (cleared, mut chunks) = changes.take_typed_changes(16);
            assert!(!cleared);
            let kind = chunks.get_mut(&SubscriberChunkID::new(camera)).unwrap();
            assert!(kind.contains(UpdateType::Yard));
            // Include the identical building notification from the regression.
            *kind |= UpdateType::Building;
            let map = {
                let map = city.sim.map();
                let zones = city.sim.read::<ZoneGrid>();
                Arc::new(
                    map.render_snapshot()
                        .with_yard(lotfill::yard_plates(&map, &zones))
                        .with_zones(Arc::new((*zones).clone())),
                )
            };
            let mut staging =
                MapStaging::new(chunks, previous.take().filter(|_| !full)).track_infill(true);
            let mut completed = BTreeMap::new();
            assert!(staging.resume(&map, &mut completed, || true, |_, _| {}));
            renderer.promote(&completed, staging.infill_regions(), std::iter::empty());
            previous = Some(map.clone());
            if let Some(run) = job.take() {
                run();
            }
            let stamp = ViewStamp {
                generation: 1,
                view_seq: epoch,
                map_epoch: epoch,
                completed_step: epoch,
                sample_time: Instant::now(),
            };
            let before = uploaded;
            renderer.prepare(
                &map,
                stamp,
                camera,
                |_, _| {
                    uploaded += 1;
                    Some(uploaded)
                },
                |run| job = Some(run),
            );
            let drawn: BTreeSet<_> = renderer
                .drawable(Revision::new(&map, stamp), camera)
                .copied()
                .collect();
            assert!(uploaded - before <= UPLOAD_CAP);
            if full || epoch == 13 {
                assert!(drawn.is_empty(), "stale geometry on frame {epoch}");
            } else {
                assert!(!drawn.is_empty(), "worker starved on frame {epoch}");
                if let Some(stale) = covered {
                    assert!(visible.remove(&stale));
                    assert!(!drawn.contains(&stale), "paint left the old patch visible");
                }
                assert!(visible.is_subset(&drawn), "distant edit blanked a mesh");
                if epoch == 12 {
                    assert!(drawn.len() >= 4, "queue must keep advancing");
                }
            }
            visible = drawn;
        }
    }

    #[test]
    fn infill_prop_changes_preserve_other_picks_in_the_rebuilt_chunk() {
        use super::super::building_props::{world_aabb, PropPick};
        use geom::{Vec3, AABB3};
        let props = |x| {
            let picks = [x, 500.].map(|x| {
                let local = AABB3::new(Vec3::ZERO, Vec3::splat(1.));
                let instance = engine::MeshInstance {
                    pos: Vec3::new(x, 100., 0.),
                    dir: Vec3::X,
                    tint: LinearColor::WHITE,
                    occ: 0.,
                };
                PropPick {
                    building: simulation::map::BuildingID::from(slotmapd::KeyData::from_ffi(1)),
                    model: "house".into(),
                    name: "bench".into(),
                    kind: 0,
                    optional: false,
                    aabb: world_aabb(&instance, &local),
                    local,
                    instance,
                }
            });
            std::iter::once(Arc::new(ChunkProps::new(picks.into(), Default::default())))
        };
        let mut renderer = InfillRenderer::<usize>::default();
        let chunks = BTreeMap::from([(SubscriberChunkID::new(Vec2::ZERO), UpdateType::Building)]);
        renderer.promote(&chunks, Some(std::iter::empty()), props(100.));
        renderer.pending.take();
        renderer.promote(&chunks, Some(std::iter::empty()), props(900.));
        let job = renderer.pending.take().unwrap();
        let changed = |x| job.regions.iter().any(|a| a.contains(Vec2::new(x, 100.)));
        assert!(changed(100.) && changed(900.));
        assert!(!changed(500.));
    }

    #[test]
    #[ignore = "manual CPU benchmark without GPU submission"]
    fn infill_frame_benchmark() {
        use simulation::{MapPreset, SimulationOptions};
        let mut city = scenarios::ScenarioCtx::new(SimulationOptions {
            terrain_size: simulation::NewGameOptions::MIN_TERRAIN_CHUNKS,
            preset: MapPreset::Flat,
            save_replay: false,
            ..SimulationOptions::LEGACY
        });
        scenarios::builders::grid_city(&mut city, Vec2::splat(32.), 25, 25, 80.);
        let map = city.sim.map().render_snapshot();
        let focus = ChunkID_128::new(Vec2::splat(600.));
        let mut worker = Worker::default();
        for epoch in 1..=2 {
            let rev = Revision {
                generation: 1,
                epoch,
                zones: 0,
            };
            let mut edits = Some(Edits {
                full: epoch == 1,
                regions: Arc::new(vec![SubscriberChunkID::new(Vec2::splat(512.)).bbox()]),
                chunks: BTreeMap::from([(
                    SubscriberChunkID::new(Vec2::splat(512.)),
                    UpdateType::Terrain,
                )]),
                ..Default::default()
            });
            let mut uploaded = BTreeSet::new();
            let mut cpu = Vec::new();
            let mut background = Vec::new();
            loop {
                let start = Instant::now();
                worker.advance(&map, rev, focus, edits.take());
                background.push(start.elapsed());
                let start = Instant::now();
                let before = uploaded.len();
                worker.upload(rev, None, |key, (ll, ur), _| {
                    assert!(uploaded.insert(key));
                    let mut mesh = MeshBuilder::<false>::new_without_mat();
                    emit_patch(&map, ll, ur, &mut mesh).unwrap();
                    std::hint::black_box(mesh);
                });
                cpu.push(start.elapsed());
                assert!(uploaded.len() - before <= UPLOAD_CAP);
                if !worker.source.has_work() && worker.ready.is_empty() {
                    break;
                }
            }
            cpu.sort();
            background.sort();
            assert!(!uploaded.is_empty());
            let n = cpu.len();
            eprintln!("infill epoch={epoch} roads={} faces={} patches={} frames={n} main_median={:?} main_max={:?} worker_median={:?} worker_max={:?}",
                map.roads().len(),worker.source.index().len(),uploaded.len(),cpu[n/2],cpu[n-1],background[n/2],background[n-1]);
        }

        // Compare invalidations for the same paint on a fully warm working set.
        use crate::rendering::map_rendering::MapStaging;
        use simulation::map::{lotfill, Density, ZoneGrid, ZoneKind};
        let pos = Vec2::splat(900.);
        let chunks = BTreeMap::from([(SubscriberChunkID::new(pos), UpdateType::Yard)]);
        let painted = {
            let city = city.sim.map();
            let mut zones = ZoneGrid::default();
            zones
                .paint_on_map(
                    &city,
                    &OBB::new(pos, Vec2::X, 16., 16.),
                    Some(ZoneKind::Residential),
                    Density::Low,
                )
                .unwrap();
            city.render_snapshot()
                .with_yard(lotfill::yard_plates(&city, &zones))
                .with_zones(Arc::new(zones))
        };
        let coarse = worker
            .source
            .refresh(&painted, &chunks, false, focus.center());
        while worker.source.has_work() {
            worker.source.build_next(&map);
        }
        let mut renderer = InfillRenderer::<()>::default();
        let map = Arc::new(map);
        let start = Instant::now();
        let mut staging = MapStaging::new(chunks, Some(map)).track_infill(true);
        let mut completed = BTreeMap::new();
        assert!(staging.resume(&painted, &mut completed, || true, |_, _| {}));
        renderer.promote(&completed, staging.infill_regions(), std::iter::empty());
        let staging_time = start.elapsed();
        let edits = renderer.pending.unwrap();
        let precise = worker.source.refresh_with_regions(
            &painted,
            &completed,
            false,
            focus.center(),
            Some(&edits.regions),
        );
        assert!(!precise.invalidated.is_empty());
        assert!(precise.invalidated.is_subset(&coarse.invalidated));
        assert!(precise.invalidated.len() < coarse.invalidated.len());
        eprintln!(
            "paint invalidated coarse={} precise={} staging={staging_time:?}",
            coarse.invalidated.len(),
            precise.invalidated.len()
        );
    }
}
