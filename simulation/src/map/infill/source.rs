//! INFILL-2 (stage 2, first consumer): the renderer-side invalidation source.
//!
//! Owns the [`BlockIndex`] and a per-face raster cache. Every capture the renderer stages goes
//! through [`InfillSource::update`]: it diffs the full optional road edges (endpoints and
//! water-dependent eligibility included — [`RoadEdge::from_road`] is the diff unit), refreshes
//! the index incrementally, drains the dirty-face journal, evicts cached rasters whose old or
//! new stroke/deck footprint moved (binding review H3), and rebuilds only the affected faces
//! (design §3). Pure presentation logic: nothing here writes simulation state.

use std::collections::{BTreeMap, BTreeSet};

use geom::{AABB, Vec2};
use slotmapd::Key;

use crate::map::blocks::{BlockIndex, BlockKey, RoadEdge};
use crate::map::{BlockRaster, RenderMap, RoadID, SubscriberChunkID, UpdateType};

/// One refresh's invalidation + rebuild report for the renderer.
#[derive(Default)]
pub struct InfillDelta {
    /// Every cached face must be dropped and rebuilt: a full refresh, or the block index's
    /// invalidation journal overflowed (INFILL-2, 0a).
    pub full: bool,
    /// Cached keys whose rasters went stale and were dropped — the renderer frees their
    /// visuals. A key may appear here and in `rebuilt`: replace the visual.
    pub invalidated: BTreeSet<BlockKey>,
    /// Freshly rendered rasters, in face order. Deleted faces are never rebuilt; they only
    /// appear in `invalidated`.
    pub rebuilt: Vec<(BlockKey, BlockRaster)>,
}

/// The stroke capsule and junction-deck footprints of one road, as the last update saw them.
#[derive(Clone, Copy)]
struct Footprint {
    /// Boldline bounding box grown by the stroke radius and a cell of reach.
    stroke: AABB,
    /// Union of the endpoint junction decks' boxes; `None` when neither endpoint has a deck.
    decks: Option<AABB>,
}

impl Footprint {
    fn union(self, other: Self) -> Self {
        let merge = |a: Option<AABB>, b: Option<AABB>| match (a, b) {
            (Some(a), Some(b)) => Some(a.union(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        };
        Self {
            stroke: self.stroke.union(other.stroke),
            decks: merge(self.decks, other.decks),
        }
    }

    fn intersects_face(self, face: AABB) -> bool {
        let face = face.expand(FOOTPRINT_FACE_MARGIN_M);
        aabb_touches(self.stroke, face)
            || self.decks.is_some_and(|decks| aabb_touches(decks, face))
    }
}

fn aabb_touches(a: AABB, b: AABB) -> bool {
    a.ll.x <= b.ur.x && b.ll.x <= a.ur.x && a.ll.y <= b.ur.y && b.ll.y <= a.ur.y
}

/// A face cell of margin beyond the footprint: rasters cover `floor(ll)..ceil(ur)` and marks
/// reach one cell past the queried extent, so an obstacle just outside still marks edge cells.
const FOOTPRINT_FACE_MARGIN_M: f32 = 2.0;

/// The renderer's infill state: block index + quantised edge hashes + raster cache.
#[derive(Default)]
pub struct InfillSource {
    index: BlockIndex,
    /// Quantised [`RoadEdge`] hash per live road; a mismatch means the road was added, removed
    /// or reshaped (geometry, endpoints or water eligibility).
    hashes: BTreeMap<RoadID, u64>,
    /// Footprints of the last update, keyed like the roads they came from.
    footprints: BTreeMap<RoadID, Footprint>,
    rasters: BTreeMap<BlockKey, BlockRaster>,
    pending_rebuild: Vec<(BlockKey, BlockRaster)>,
}

impl InfillSource {
    /// Full build: indexes every road edge and renders every face once.
    pub fn new(map: &RenderMap) -> Self {
        let mut this = Self {
            index: BlockIndex::from_edges(map.road_edges()),
            ..Self::default()
        };
        // The rebuild journals every face; the full build below subsumes that journal.
        this.index.take_full_invalidation();
        this.hashes = map
            .road_edges()
            .into_iter()
            .map(|(id, edge)| (id, hash_edge(Some(&edge))))
            .collect();
        this.refresh_all(map);
        // The full build subsumes the journal: `from_edges` journals every composed face, and
        // the first capture must not mistake that backlog for a pending invalidation.
        this.index.take_dirty_faces();
        this.index.take_full_invalidation();
        this
    }

    /// Processes one staged capture: diff, incremental refresh, journal drain, footprint
    /// eviction and rebuild of the affected faces only.
    pub fn update(
        &mut self,
        map: &RenderMap,
        affected: &BTreeMap<SubscriberChunkID, UpdateType>,
        full_refresh: bool,
    ) -> InfillDelta {
        if full_refresh {
            self.index = BlockIndex::from_edges(map.road_edges());
            self.index.take_full_invalidation();
            self.hashes.clear();
            self.footprints.clear();
            self.rasters.clear();
            let mut delta = InfillDelta {
                full: true,
                ..Default::default()
            };
            self.refresh_all(map);
            delta.rebuilt = std::mem::take(&mut self.pending_rebuild);
            return delta;
        }

        // 1. Diff the full optional road edges: every road is re-hashed (O(#roads) per event,
        // not per frame, design §3). The hash covers endpoints (src/dst + points) and the
        // water-dependent eligibility folded into `RoadEdge::from_road`, so Water edits that
        // flip a bridge edge show up here even without touching the road.
        let edges = map.road_edges();
        let mut changed: BTreeSet<RoadID> = BTreeSet::new();
        for (id, edge) in &edges {
            let hash = hash_edge(Some(edge));
            if self.hashes.get(id) != Some(&hash) {
                changed.insert(*id);
            }
        }
        for id in self.hashes.keys().filter(|id| !edges.contains_key(*id)) {
            changed.insert(*id);
        }
        self.hashes
            .retain(|id, _| edges.contains_key(id));
        for (id, edge) in &edges {
            self.hashes.insert(*id, hash_edge(Some(edge)));
        }

        // 2. Incremental refresh through the same edge map (`refresh`'s body: edges in, faces
        // re-walked). Roads that did not change keep their faces.
        if !changed.is_empty() {
            let changes: BTreeMap<RoadID, Option<RoadEdge>> = changed
                .iter()
                .map(|&id| (id, edges.get(&id).cloned()))
                .collect();
            self.index.update(changes);
        }

        // 3. Drain the journal (deletions included, INFILL-2 0a). An overflow drops the
        // journal and raises the flag: treat every face as dirty instead of acting on a
        // truncated set.
        let mut dirty = self.index.take_dirty_faces();
        if self.index.take_full_invalidation() {
            dirty = self.index.blocks().map(|(k, _)| k).collect();
        }

        // 4. Footprint eviction (H3): a changed road's OLD or NEW stroke/deck footprint may
        // cross faces the index never touched — non-boundary boldlines are stroked onto every
        // face they reach, and decks mark cells regardless of the face graph.
        let mut evicted: BTreeSet<BlockKey> = BTreeSet::new();
        for &id in &changed {
            let old = self.footprints.remove(&id);
            let new = footprint_of(map, id);
            let bounds = match (old, new) {
                (Some(o), Some(n)) => Some(o.union(n)),
                (Some(o), None) => Some(o),
                (None, Some(n)) => Some(n),
                (None, None) => None,
            };
            let Some(bounds) = bounds else {
                continue;
            };
            if let Some(fp) = new {
                self.footprints.insert(id, fp);
            }
            for (&key, _) in &self.rasters {
                let Some(block) = self.index.get(key) else {
                    continue;
                };
                if bounds.intersects_face(block.aabb) {
                    evicted.insert(key);
                }
            }
        }

        // 5. Chunk-driven keys: Building/Land/Water/Terrain edits change obstacles under
        // existing faces (design §3/§5) even when the road graph is untouched.
        let mut chunk_keys: BTreeSet<BlockKey> = BTreeSet::new();
        for (chunk, kinds) in affected {
            if kinds.intersects(
                UpdateType::Building
                    | UpdateType::Land
                    | UpdateType::Water
                    | UpdateType::Terrain,
            ) {
                chunk_keys.extend(self.index.blocks_in_chunk(*chunk));
            }
        }

        // 6. Rebuild the union; deleted faces are evictions only.
        let mut rebuild: BTreeSet<BlockKey> = dirty;
        rebuild.extend(evicted.iter().copied());
        rebuild.extend(chunk_keys);
        let mut delta = InfillDelta::default();
        delta.invalidated = self
            .rasters
            .keys()
            .filter(|key| rebuild.contains(key))
            .copied()
            .collect();
        for key in &rebuild {
            let Some(block) = self.index.get(*key) else {
                self.rasters.remove(key);
                continue;
            };
            match map.render_block_raster(block) {
                Some(raster) => {
                    delta.rebuilt.push((*key, raster.clone()));
                    self.rasters.insert(*key, raster);
                }
                None => {
                    // Over the raster cell cap: never cached, always "stale".
                    self.rasters.remove(key);
                    delta.invalidated.insert(*key);
                }
            }
        }
        delta
    }

    /// Renders every face of the current index (used by the full build and full refreshes).
    fn refresh_all(&mut self, map: &RenderMap) {
        self.pending_rebuild.clear();
        for (key, block) in self.index.blocks() {
            if let Some(raster) = map.render_block_raster(block) {
                self.pending_rebuild.push((key, raster.clone()));
                self.rasters.insert(key, raster);
            } else {
                self.rasters.remove(&key);
            }
        }
    }

    /// The cached rasters, for diagnostics and tests.
    pub fn cached_keys(&self) -> impl Iterator<Item = BlockKey> + '_ {
        self.rasters.keys().copied()
    }

    /// One cached raster (tests): the incremental cache must converge to what a full build
    /// produces, cell for cell.
    pub fn raster(&self, key: BlockKey) -> Option<&BlockRaster> {
        self.rasters.get(&key)
    }

    /// The block index behind the cache (diagnostics and tests).
    pub fn index(&self) -> &BlockIndex {
        &self.index
    }
}

/// 1 cm quantisation of a world coordinate into the edge hash. Sub-centimetre drift is below
/// the raster's resolution; the quantisation keeps float noise from churning the diff.
fn quantise(v: f32) -> u64 {
    (v * 100.0).round() as i64 as u64
}

const NONE_EDGE_HASH: u64 = 0x9e37_79b9_7f4a_7c15;

/// FNV-1a over the quantised edge: endpoints, points and width. `None` (a road the block graph
/// ignores — water deck, flyover over dry land, degenerate) hashes to a fixed sentinel, so an
/// eligibility flip between `None` and an edge always changes the hash.
fn hash_edge(edge: Option<&RoadEdge>) -> u64 {
    let Some(edge) = edge else {
        return NONE_EDGE_HASH;
    };
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut push = |h: &mut u64, v: u64| {
        *h ^= v;
        *h = h.wrapping_mul(0x0000_0100_0000_01b3);
    };
    push(&mut h, edge.src.data().as_ffi());
    push(&mut h, edge.dst.data().as_ffi());
    push(&mut h, quantise(edge.width));
    for p in &edge.points {
        push(&mut h, quantise(p.x));
        push(&mut h, quantise(p.y));
    }
    h
}

/// The stroke + deck footprint of one road as of this map. `None` when the road is gone.
fn footprint_of(map: &RenderMap, id: RoadID) -> Option<Footprint> {
    let road = map.roads().get(id)?;
    let bold = road.boldline();
    let radius = bold.radius.max(0.0);
    let mut lo = Vec2::splat(f32::MAX);
    let mut hi = Vec2::splat(f32::MIN);
    for &p in bold.line.iter() {
        lo = lo.min(p);
        hi = hi.max(p);
    }
    if lo.x > hi.x {
        return None; // empty boldline: nothing to invalidate
    }
    let stroke = AABB::new_ll_ur(lo - Vec2::splat(radius + 1.0), hi + Vec2::splat(radius + 1.0));
    let decks = [road.src, road.dst]
        .into_iter()
        .filter_map(|inter| {
            let deck = map.junction_deck(inter);
            let mut lo = Vec2::splat(f32::MAX);
            let mut hi = Vec2::splat(f32::MIN);
            for &p in deck.0.iter() {
                lo = lo.min(p);
                hi = hi.max(p);
            }
            (lo.x <= hi.x).then(|| AABB::new_ll_ur(lo, hi))
        })
        .reduce(|a, b| a.union(b));
    Some(Footprint { stroke, decks })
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
        crate::tests::init_test_simulation();
        let mut sim = Simulation::new_authored_flat(2, 0).unwrap();
        let (corners, inter) = {
            let mut map = sim.map_mut();
            let pattern = LanePatternBuilder::default().build();
            let c = |dx: f32, dy: f32| vec3(200.0 + dx * 176.0, 200.0 + dy * 176.0, 0.0);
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
        let (mut sim, pts, _) = grid_fixture();
        let map = render(&sim);
        let mut source = InfillSource::new(&map);
        let all: BTreeSet<BlockKey> = source.cached_keys().collect();

        // Remove one interior street: the faces beside it merge.
        let middle = {
            let m = sim.map();
            m.roads()
                .iter()
                .find(|(_, r)| pos_of(&sim, r.src) == pts[3].xy() && pos_of(&sim, r.dst) == pts[4].xy())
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
            assert!(delta.invalidated.contains(key), "deleted face {key:?} is evicted");
            assert!(!rebuilt.contains(key), "deleted face {key:?} is not rebuilt");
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
        let (mut sim, pts, inter) = grid_fixture();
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
                .find(|(_, r)| pos_of(&sim, r.src) == pts[0].xy() && pos_of(&sim, r.dst) == pts[1].xy())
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
}