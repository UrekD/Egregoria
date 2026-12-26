//! Render-only block invalidation. The native worker owns this state and advances it against
//! promoted snapshots. Graph eligibility and physical road/deck coverage are independent.
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::map::blocks::{BlockIndex, BlockKey};
use crate::map::{BlockRaster, IntersectionID, RenderMap, RoadID, SubscriberChunkID, UpdateType};
use geom::{Intersect, Vec2, AABB};

pub const MAX_LAYOUTS: usize = 512;

#[derive(Default)]
pub struct InfillDelta {
    pub full: bool,
    pub invalidated: BTreeSet<BlockKey>,
    pub rebuilt: Vec<(BlockKey, BlockRaster)>,
}

#[derive(Default)]
pub struct InfillSource {
    index: BlockIndex,
    // Include flyovers and ineligible spans. Their geometry still masks the ground.
    footprints: BTreeMap<RoadID, (Vec<Vec2>, f32)>,
    decks: BTreeMap<IntersectionID, Vec<Vec2>>,
    rasters: BTreeMap<BlockKey, BlockRaster>,
    pending: VecDeque<BlockKey>,
    // Oversized layouts are skipped until the face changes.
    skipped: BTreeSet<BlockKey>,
}

// Query each old and new box independently. A moved stroke must not dirty every face
// between its old and new locations. Include the rounded raster fringe.
fn affected_by(index: &BlockIndex, bounds: AABB, dirty: &mut BTreeSet<BlockKey>) {
    affected_region(index, bounds.expand(2.), dirty);
}

fn affected_region(index: &BlockIndex, area: AABB, dirty: &mut BTreeSet<BlockKey>) {
    for chunk in super::super::chunks_covering([area]) {
        dirty.extend(
            index
                .blocks_in_chunk(chunk)
                .filter(|&key| index.get(key).is_some_and(|b| b.aabb.intersects(&area))),
        );
    }
}

fn diff_bounds<K: Ord, V: PartialEq>(
    old: &BTreeMap<K, V>,
    new: &BTreeMap<K, V>,
    bounds: impl Fn(&V) -> Option<AABB>,
    index: &BlockIndex,
    dirty: &mut BTreeSet<BlockKey>,
) {
    for (a, b) in [(old, new), (new, old)] {
        for (key, value) in a {
            if b.get(key) != Some(value) {
                if let Some(area) = bounds(value) {
                    affected_by(index, area, dirty);
                }
            }
        }
    }
}

impl InfillSource {
    pub fn new(map: &RenderMap) -> Self {
        let mut source = Self::default();
        source.update(map, &BTreeMap::new(), true);
        source
    }

    /// Synchronous convenience for diagnostics. Native rendering uses refresh and drain
    /// separately, so a large capture never requires building every face on one frame.
    pub fn update(
        &mut self,
        map: &RenderMap,
        affected: &BTreeMap<SubscriberChunkID, UpdateType>,
        full_refresh: bool,
    ) -> InfillDelta {
        let mut delta = self.refresh(map, affected, full_refresh, Vec2::ZERO);
        while self.has_work() {
            if let Some(key) = self.build_next(map) {
                delta.rebuilt.push((key, self.rasters[&key].clone()));
            }
        }
        delta
    }

    fn refresh_roads(&mut self, map: &RenderMap, full: bool, dirty: &mut BTreeSet<BlockKey>) {
        let edges = map.road_edges();
        if full {
            self.index = BlockIndex::from_edges(edges);
        } else {
            // Compare complete optional edges, without quantisation, including None -> Some
            // transitions after water edits. Every old graph edge also had a stroke.
            let mut changes = BTreeMap::new();
            for id in self
                .footprints
                .keys()
                .filter(|id| !edges.contains_key(*id))
                .chain(edges.keys())
            {
                let edge = edges.get(id);
                if self.index.edge(*id) != edge {
                    changes.insert(*id, edge.cloned());
                }
            }
            if !changes.is_empty() {
                self.index.update(changes);
            }
        }
        let strokes = map
            .roads()
            .iter()
            .map(|(id, road)| {
                let bold = road.boldline();
                (id, (bold.line.as_slice().to_vec(), bold.radius))
            })
            .collect();
        let decks = map
            .intersections()
            .keys()
            .map(|id| (id, map.junction_deck(id).0))
            .collect();
        if !full {
            let bounds = |pts: &[Vec2]| {
                geom::minmax(pts.iter().copied()).map(|(a, b)| AABB::new_ll_ur(a, b))
            };
            diff_bounds(
                &self.footprints,
                &strokes,
                |(line, r)| bounds(line).map(|a| a.expand(*r)),
                &self.index,
                dirty,
            );
            diff_bounds(
                &self.decks,
                &decks,
                |points| bounds(points),
                &self.index,
                dirty,
            );
        }
        self.footprints = strokes;
        self.decks = decks;
    }

    pub fn refresh(
        &mut self,
        map: &RenderMap,
        affected: &BTreeMap<SubscriberChunkID, UpdateType>,
        full_refresh: bool,
        focus: Vec2,
    ) -> InfillDelta {
        self.refresh_with_regions(map, affected, full_refresh, focus, None)
    }

    /// The renderer supplies the same padded regions used to gate draws and uploads.
    /// Diagnostics without a pair of pinned snapshots retain chunk invalidation.
    pub fn refresh_with_regions(
        &mut self,
        map: &RenderMap,
        affected: &BTreeMap<SubscriberChunkID, UpdateType>,
        full_refresh: bool,
        focus: Vec2,
        regions: Option<&[AABB]>,
    ) -> InfillDelta {
        let mut dirty = BTreeSet::new();
        if full_refresh
            || affected.is_empty()
            || affected.values().any(|k| {
                k.intersects(
                    UpdateType::Road
                        | UpdateType::RoadSupport
                        | UpdateType::Water
                        | UpdateType::Land,
                )
            })
        {
            self.refresh_roads(map, full_refresh, &mut dirty);
        }
        dirty.extend(self.index.take_dirty_faces());
        let full = self.index.take_full_invalidation() || full_refresh;
        if full {
            self.pending.clear();
            self.skipped.clear();
            dirty.extend(self.rasters.keys().copied());
        } else if let Some(regions) = regions {
            for &area in regions {
                affected_region(&self.index, area, &mut dirty);
            }
        } else {
            for (&chunk, kinds) in affected {
                if kinds.intersects(
                    UpdateType::Building
                        | UpdateType::Land
                        | UpdateType::Water
                        | UpdateType::Terrain
                        | UpdateType::Yard,
                ) {
                    // A building, service apron or a painted parcel can straddle the border.
                    if kinds.intersects(UpdateType::Building | UpdateType::Yard) {
                        affected_by(&self.index, chunk.bbox().expand(110.), &mut dirty);
                    } else {
                        dirty.extend(self.index.blocks_in_chunk(chunk));
                    }
                }
            }
        }
        let mut delta = InfillDelta {
            full,
            ..Default::default()
        };
        for key in dirty {
            if self.rasters.remove(&key).is_some() {
                delta.invalidated.insert(key);
            }
            self.skipped.remove(&key);
        }
        delta.invalidated.extend(self.focus(focus));
        delta
    }

    /// A bounded working set. Retain the queue order of survivors when edits arrive, so
    /// repeated invalidation of the same low key cannot starve the rest of the view.
    pub fn focus(&mut self, focus: Vec2) -> BTreeSet<BlockKey> {
        let mut candidates: Vec<_> = self
            .index
            .blocks()
            .filter(|(k, _)| !self.skipped.contains(k))
            .map(|(k, b)| {
                (
                    ordered_float::OrderedFloat(b.aabb.center().distance2(focus)),
                    k,
                )
            })
            .collect();
        if candidates.len() > MAX_LAYOUTS {
            candidates.select_nth_unstable(MAX_LAYOUTS);
            candidates.truncate(MAX_LAYOUTS);
        }
        candidates.sort_unstable();
        let mut wanted: BTreeSet<_> = candidates.iter().map(|&(_, k)| k).collect();
        let mut evicted = BTreeSet::new();
        self.rasters.retain(|&key, _| {
            if wanted.remove(&key) {
                true
            } else {
                evicted.insert(key);
                false
            }
        });
        self.pending.retain(|key| wanted.remove(key));
        self.pending.extend(
            candidates
                .into_iter()
                .map(|(_, k)| k)
                .filter(|k| wanted.contains(k)),
        );
        evicted
    }

    pub fn has_work(&self) -> bool {
        !self.pending.is_empty()
    }

    pub fn build_next(&mut self, map: &RenderMap) -> Option<BlockKey> {
        let key = self.pending.pop_front()?;
        let block = self.index.get(key)?;
        if let Some(raster) = map.render_block_raster(block) {
            self.rasters.insert(key, raster);
            Some(key)
        } else {
            self.skipped.insert(key);
            None
        }
    }

    pub fn cached_keys(&self) -> impl Iterator<Item = BlockKey> + '_ {
        self.rasters.keys().copied()
    }
    pub fn raster(&self, key: BlockKey) -> Option<&BlockRaster> {
        self.rasters.get(&key)
    }
    pub fn index(&self) -> &BlockIndex {
        &self.index
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{IntersectionID, LanePatternBuilder, RoadSegmentKind, WaterBasin, WaterEdit};
    use crate::Simulation;
    use geom::{vec2, vec3};

    /// A 3×3 intersection grid on a flat plain: nine intersections, twelve streets, the four
    /// interior faces composed around them.
    fn grid_fixture() -> (Simulation, Vec<geom::Vec3>, Vec<IntersectionID>) {
        grid_at(200.)
    }

    fn grid_at(center: f32) -> (Simulation, Vec<geom::Vec3>, Vec<IntersectionID>) {
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(if center > 800. { 4 } else { 2 }, 0).unwrap();
        let (corners, inter) = {
            let mut map = sim.map_mut();
            let pattern = LanePatternBuilder::default().build();
            let c = |dx: f32, dy: f32| vec3(center + dx * 176.0, center + dy * 176.0, 0.0);
            let pts = [
                c(-1.0, -1.0),
                c(0.0, -1.0),
                c(1.0, -1.0),
                c(-1.0, 0.0),
                c(0.0, 0.0),
                c(1.0, 0.0),
                c(-1.0, 1.0),
                c(0.0, 1.0),
                c(1.0, 1.0),
            ];
            let inter: Vec<_> = pts.iter().map(|&p| map.add_intersection(p)).collect();
            let at = |i: usize| inter[i];
            let roads = [
                (at(0), at(1)),
                (at(1), at(2)),
                (at(3), at(4)),
                (at(4), at(5)),
                (at(6), at(7)),
                (at(7), at(8)),
                (at(0), at(3)),
                (at(3), at(6)),
                (at(1), at(4)),
                (at(4), at(7)),
                (at(2), at(5)),
                (at(5), at(8)),
            ];
            for &(a, b) in &roads {
                map.connect(a, b, &pattern, RoadSegmentKind::Straight)
                    .unwrap();
            }
            map.finalize_import(&inter, &[]);
            (pts.to_vec(), inter)
        };
        (sim, corners, inter)
    }

    fn render(sim: &Simulation) -> std::sync::Arc<RenderMap> {
        std::sync::Arc::new(sim.map().render_snapshot())
    }

    fn pos_of(sim: &Simulation, inter: IntersectionID) -> geom::Vec2 {
        sim.map().intersections().get(inter).unwrap().pos.xy()
    }

    #[test]
    fn infill_source_noop_update_rebuilds_nothing() {
        let (sim, _, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let faces: BTreeSet<BlockKey> = source.cached_keys().collect();
        assert!(faces.len() >= 4, "the grid composes several faces");
        let delta = source.update(&map, &BTreeMap::new(), false);
        assert!(!delta.full);
        assert!(
            delta.rebuilt.is_empty(),
            "an unchanged capture rebuilds nothing"
        );
        assert!(delta.invalidated.is_empty());
    }

    #[test]
    fn infill_source_road_deletion_rebuilds_only_affected_faces() {
        let (sim, pts, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let all: BTreeSet<BlockKey> = source.cached_keys().collect();

        // Remove one interior street: the faces beside it merge.
        let middle = {
            let m = sim.map();
            m.roads()
                .iter()
                .find(|(_, r)| {
                    pos_of(&sim, r.src) == pts[3].xy() && pos_of(&sim, r.dst) == pts[4].xy()
                })
                .map(|(id, _)| id)
                .unwrap()
        };
        let before_keys: BTreeSet<BlockKey> = source.index().blocks().map(|(k, _)| k).collect();
        sim.map_mut().remove_road(middle);
        let after: BTreeMap<SubscriberChunkID, UpdateType> = BTreeMap::new();
        let delta = source.update(&render(&sim), &after, false);

        assert!(!delta.full, "one road deletion is not a full refresh");
        let rebuilt: BTreeSet<BlockKey> = delta.rebuilt.iter().map(|(k, _)| *k).collect();
        assert!(!rebuilt.is_empty(), "the merge's faces are rebuilt");
        assert!(
            rebuilt.len() < all.len(),
            "only affected faces rebuild, not all {}",
            all.len()
        );
        for key in &rebuilt {
            assert!(
                source.index().get(*key).is_some(),
                "rebuilt keys are live faces"
            );
        }
        // The deleted face is evicted and never rebuilt.
        let after_keys: BTreeSet<BlockKey> = source.index().blocks().map(|(k, _)| k).collect();
        let gone: BTreeSet<BlockKey> = before_keys.difference(&after_keys).copied().collect();
        assert!(!gone.is_empty(), "the deletion removed a face");
        for key in &gone {
            assert!(
                delta.invalidated.contains(key),
                "deleted face {key:?} is evicted"
            );
            assert!(
                !rebuilt.contains(key),
                "deleted face {key:?} is not rebuilt"
            );
        }
        // Incremental == rebuild at the source level: after the edit, the cache converges to
        // what a fresh full build produces — same faces, same rasters.
        let fresh = InfillSource::new(&render(&sim));
        assert_eq!(
            source.cached_keys().collect::<BTreeSet<_>>(),
            fresh.cached_keys().collect::<BTreeSet<_>>()
        );
        for key in fresh.cached_keys() {
            assert_eq!(source.raster(key), fresh.raster(key), "face {key:?} raster");
        }
    }

    #[test]
    fn infill_source_water_edit_rebuilds_chunk_faces_with_wet_cells() {
        let (mut sim, _, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);

        // Fill a lake inside the top-right face's curb: the Water chunk edit reaches the
        // face through `blocks_in_chunk` even though no road edge changed.
        let basin = [
            vec2(230.0, 230.0),
            vec2(346.0, 230.0),
            vec2(346.0, 346.0),
            vec2(230.0, 346.0),
        ];
        sim.edit_water(WaterEdit::FillLake {
            basin: WaterBasin::new(&basin).unwrap(),
            level_dm: 0,
            depth_m: 5.0,
        })
        .unwrap();
        let map = render(&sim);
        let chunk = SubscriberChunkID::new(vec2(288.0, 288.0));
        let mut affected = BTreeMap::new();
        affected.insert(chunk, UpdateType::Water);
        let delta = source.update(&map, &affected, false);

        assert!(!delta.full);
        assert!(
            !delta.rebuilt.is_empty(),
            "the Water chunk edit rebuilds the faces it covers"
        );
        // At least one rebuilt raster marks the lake cells inside the face.
        let wet = delta.rebuilt.iter().any(|(_, raster)| {
            basin
                .iter()
                .any(|&p| raster.raster.get_at(p) == crate::map::infill::voids::Cell::Occupied)
        });
        assert!(wet, "the rebuilt raster carries the wet cells");
    }

    #[test]
    fn infill_source_reshaped_road_evicts_footprint_faces_without_index_change() {
        let (sim, pts, inter) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let keys_before: BTreeSet<BlockKey> = source.cached_keys().collect();
        let faces_before = source.index().len();

        // Replace one street with a curved variant between the same intersections: same
        // topology (the index keeps its faces), different boldline (the hash moves), so only
        // the footprint path can rebuild.
        let road = {
            let m = sim.map();
            m.roads()
                .iter()
                .find(|(_, r)| {
                    pos_of(&sim, r.src) == pts[0].xy() && pos_of(&sim, r.dst) == pts[1].xy()
                })
                .map(|(id, _)| id)
                .unwrap()
        };
        {
            let mut m = sim.map_mut();
            m.remove_road(road);
            let pattern = LanePatternBuilder::default().build();
            m.connect(
                inter[0],
                inter[1],
                &pattern,
                RoadSegmentKind::Curved((vec2(1.0, 0.0), vec2(1.0, 0.0))),
            )
            .unwrap();
        }
        let map = render(&sim);
        let delta = source.update(&map, &BTreeMap::new(), false);

        assert_eq!(source.index().len(), faces_before, "topology unchanged");
        // The reshaped street's faces come back under new half-edge keys (its slot version
        // bumped on reconnect): old faces are evicted, new ones rebuilt, count unchanged.
        let after_keys: BTreeSet<BlockKey> = source.cached_keys().collect();
        assert_eq!(
            after_keys.len(),
            keys_before.len(),
            "the face count is stable"
        );
        assert!(
            !delta.invalidated.is_empty(),
            "the reshape evicts the faces under the old stroke"
        );
        assert!(
            !delta.rebuilt.is_empty(),
            "the reshaped street's footprint invalidates the faces it strokes"
        );
        // Incremental == rebuild: the reshaped road's strokes/decks converge to a fresh build.
        let fresh = InfillSource::new(&render(&sim));
        assert_eq!(
            source.cached_keys().collect::<BTreeSet<_>>(),
            fresh.cached_keys().collect::<BTreeSet<_>>()
        );
        for key in fresh.cached_keys() {
            assert_eq!(source.raster(key), fresh.raster(key), "face {key:?} raster");
        }
    }

    #[test]
    fn infill_source_full_refresh_rebuilds_everything() {
        let (sim, _, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let all: BTreeSet<BlockKey> = source.cached_keys().collect();
        let delta = source.update(&map, &BTreeMap::new(), true);
        assert!(delta.full);
        let rebuilt: BTreeSet<BlockKey> = delta.rebuilt.iter().map(|(k, _)| *k).collect();
        assert_eq!(rebuilt, all, "a full refresh rebuilds every face");
    }

    #[test]
    fn infill_full_refresh_drains_journal_and_seeds_footprints() {
        let (sim, _, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::default();
        assert!(source.update(&map, &BTreeMap::new(), true).full);
        let idle = source.update(&map, &BTreeMap::new(), false);
        assert!(idle.rebuilt.is_empty() && idle.invalidated.is_empty());
        assert_eq!(source.footprints.len(), map.roads().len());
    }

    #[test]
    fn infill_yard_change_rebuilds_painted_chunk() {
        let (sim, _, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let mut zones = crate::map::ZoneGrid::default();
        let p = vec2(112., 112.);
        zones.paint(
            geom::OBB::new(p, Vec2::X, 24., 24.),
            Some(crate::map::ZoneKind::Residential),
            crate::map::Density::Low,
        );
        let map = sim
            .map()
            .render_snapshot()
            .with_zones(std::sync::Arc::new(zones));
        let changes =
            BTreeMap::from([(SubscriberChunkID::new(vec2(196., 196.)), UpdateType::Yard)]);
        let delta = source.update(&map, &changes, false);
        assert_eq!(delta.rebuilt.len(), 4);
        let (key, _) = source
            .index()
            .blocks()
            .find(|(_, b)| b.curb.contains(p))
            .unwrap();
        assert_eq!(
            source.raster(key).unwrap().raster.get_at(p),
            crate::map::infill::voids::Cell::Occupied
        );
    }

    #[test]
    fn infill_reserves_rotated_committed_plate_even_without_lot() {
        let (sim, _, _) = grid_fixture();
        let p = vec2(112., 112.);
        let plate = crate::map::lotfill::YardPlate {
            shape: geom::OBB::new(p, vec2(1., 1.).normalize(), 10., 8.),
            color: geom::LinearColor::gray(0.5),
        };
        let map = sim.map().render_snapshot().with_yard(vec![plate]);
        let source = InfillSource::new(&map);
        let (key, _) = source
            .index()
            .blocks()
            .find(|(_, b)| b.curb.contains(p))
            .unwrap();
        let raster = &source.raster(key).unwrap().raster;
        for v in plate.shape.corners.into_iter().chain([p]) {
            assert_eq!(raster.get_at(v), crate::map::infill::voids::Cell::Occupied);
        }
    }

    #[test]
    #[ignore = "manual large-map CPU benchmark"]
    fn infill_large_grid_benchmark() {
        use std::time::Instant;
        crate::tests::init_test_simulation();
        let sim = Simulation::new_authored_flat(2, 0).unwrap();
        const N: usize = 25;
        {
            let mut m = sim.map_mut();
            let nodes: Vec<_> = (0..N * N)
                .map(|i| {
                    m.add_intersection(vec3(
                        32. + 80. * (i % N) as f32,
                        32. + 80. * (i / N) as f32,
                        0.,
                    ))
                })
                .collect();
            let pat = LanePatternBuilder::default().build();
            let mut ids = Vec::new();
            for i in 0..nodes.len() {
                for j in [
                    (i % N != N - 1).then_some(i + 1),
                    (i / N != N - 1).then_some(i + N),
                ]
                .into_iter()
                .flatten()
                {
                    ids.push(
                        m.connect(nodes[i], nodes[j], &pat, RoadSegmentKind::Straight)
                            .unwrap(),
                    );
                }
            }
            m.finalize_import(&nodes, &ids);
        }
        let map = render(&sim);
        let start = Instant::now();
        let mut source = InfillSource::new(&map);
        let cold = start.elapsed();
        assert_eq!(source.index().len(), (N - 1) * (N - 1));
        let changes = BTreeMap::from([(
            SubscriberChunkID::new(vec2(100., 100.)),
            UpdateType::Terrain,
        )]);
        let mut edits = Vec::new();
        let mut counts = Vec::new();
        for _ in 0..7 {
            let start = Instant::now();
            let delta = source.update(&map, &changes, false);
            edits.push(start.elapsed());
            counts.push(delta.rebuilt.len());
        }
        edits.sort();
        assert_eq!(source.cached_keys().count(), MAX_LAYOUTS);
        let original: BTreeSet<_> = source.cached_keys().collect();
        let evicted = source.focus(Vec2::splat(1900.));
        assert!(!evicted.is_empty());
        while source.has_work() {
            source.build_next(&map);
        }
        source.focus(Vec2::ZERO);
        while source.has_work() {
            source.build_next(&map);
        }
        assert_eq!(source.cached_keys().collect::<BTreeSet<_>>(), original);
        eprintln!(
            "infill grid roads={} faces={} cold={cold:?} edit_median={:?} rebuilt={counts:?}",
            map.roads().len(),
            source.index().len(),
            edits[3]
        );
    }

    #[test]
    fn infill_non_graph_stroke_tracks_addition_and_deletion() {
        let (sim, _, _) = grid_fixture();
        let mut source = InfillSource::new(&render(&sim));
        let p = vec2(112., 112.);
        let (key, _) = source
            .index()
            .blocks()
            .find(|(_, b)| b.curb.contains(p))
            .unwrap();
        let before = render(&sim);
        let id = {
            let mut m = sim.map_mut();
            let start = vec3(68., 112., 12.);
            let end = vec3(156., 112., 12.);
            let a = m.add_intersection(start);
            let b = m.add_intersection(end);
            // Pin an elevated profile independent of the fixture terrain and construction cuts.
            let id = crate::map::Road::insert_profile(
                m.roads.edit([]),
                a,
                b,
                geom::PolyLine3::new(vec![start, end]),
                10.,
                true,
            );
            let road = m.roads[id].clone();
            m.spatial_map.insert(&road);
            id
        };
        let added = render(&sim);
        assert!(!added.road_edges().contains_key(&id));
        for map in [added, before] {
            let delta = source.update(&map, &BTreeMap::new(), false);
            assert!(delta.invalidated.contains(&key));
            let fresh = InfillSource::new(&map);
            assert_eq!(source.raster(key), fresh.raster(key));
        }
    }

    #[test]
    fn infill_overflow_evicts_deleted_faces_too() {
        let (sim, _, _) = grid_fixture();
        let mut source = InfillSource::new(&render(&sim));
        source.index.set_test_journal_cap(0);
        let road = sim.map().roads().keys().next().unwrap();
        sim.map_mut().remove_road(road).unwrap();
        let map = render(&sim);
        let delta = source.update(&map, &BTreeMap::new(), false);
        assert!(delta.full);
        assert_eq!(
            source.cached_keys().collect::<Vec<_>>(),
            InfillSource::new(&map).cached_keys().collect::<Vec<_>>()
        );
    }

    #[test]
    fn infill_subcentimetre_change_is_an_edge_change() {
        let (sim, _, _) = grid_fixture();
        let mut source = InfillSource::new(&render(&sim));
        let id = sim.map().roads().keys().next().unwrap();
        sim.map_mut().roads[id].width += 0.001;
        let map = render(&sim);
        source.update(&map, &BTreeMap::new(), false);
        assert_eq!(source.index().edge(id), map.road_edges().get(&id));
    }

    #[test]
    fn infill_cross_chunk_deletion_and_sustained_edits() {
        let (sim, pts, _) = grid_at(980.);
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let all: BTreeSet<_> = source.cached_keys().collect();
        assert_eq!(all.len(), 4);
        let chunks = BTreeMap::from([
            (SubscriberChunkID::new_i16(0, 0), UpdateType::Terrain),
            (SubscriberChunkID::new_i16(1, 0), UpdateType::Terrain),
        ]);
        let mut built = BTreeSet::new();
        for _ in 0..all.len() {
            source.refresh(&map, &chunks, false, pts[4].xy());
            assert!(built.insert(source.build_next(&map).unwrap()));
        }
        assert_eq!(built, all);
        let road = map
            .roads()
            .iter()
            .find(|(_, r)| pos_of(&sim, r.src) == pts[4].xy() && pos_of(&sim, r.dst) == pts[5].xy())
            .unwrap()
            .0;
        sim.map_mut().remove_road(road).unwrap();
        let next = render(&sim);
        let delta = source.update(
            &next,
            &BTreeMap::from([(SubscriberChunkID::new_i16(1, 0), UpdateType::Road)]),
            false,
        );
        assert!(!delta.invalidated.is_empty());
        let fresh = InfillSource::new(&next);
        assert_eq!(source.index(), fresh.index());
        assert_eq!(source.rasters, fresh.rasters);
    }
}
