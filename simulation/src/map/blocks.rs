//! Blocks: derived faces of the road graph (INFILL I0).
//!
//! A block is a face of the planar graph whose nodes are intersections and whose edges are
//! ground-level roads. Blocks are derived data: they are never saved and are rebuilt after load.
//! The face walk is a textbook half-edge (DCEL) walk. The successor order is computed here from
//! current geometry, never read from `Intersection.roads`, which is only sorted in `add_road` and
//! is stale after a bend.
use crate::map::{IntersectionID, Map, Road, RoadID, SubscriberChunkID};
use geom::{pseudo_angle, Polygon, Vec2, AABB};
use std::collections::{BTreeMap, BTreeSet};

/// A walk longer than this many half-edges is open.
pub const MAX_FACE_HALF_EDGES: usize = 512;
/// A walk (or curb) longer than this many metres is open.
pub const MAX_BLOCK_PERIMETER: f32 = 3000.0;
/// Smallest and largest curb area of a parcellable block.
pub const MIN_BLOCK_AREA: f32 = 400.0;
pub const MAX_BLOCK_AREA: f32 = 250_000.0;
/// Gap between a road's edge and the curb polygon. Matches the frontage setback of lots.
pub const FRONT_SETBACK_M: f32 = 1.0;
/// Curb polygons with more vertices than this are open: the simplicity test is O(n²).
pub const MAX_CURB_VERTICES: usize = 1024;
/// Walks enclosing at most this area (m²) are component outer boundaries, not blocks.
const DEGENERATE_WALK_AREA: f64 = 1.0;
/// A miter on a reflex corner longer than this many curb offsets becomes a bevel.
const MITER_LIMIT: f32 = 4.0;
const MIN_SEGMENT_M: f32 = 1e-3;
/// Interior road points closer than this to the line through their neighbours are dropped.
/// Roads carry extra collinear points near their ends, which would poke past the mitered curb.
const COLLINEAR_TOLERANCE_M: f32 = 0.05;

/// One side of a road, walked in a direction. `forward` is src to dst.
/// The face a half-edge bounds lies on its left.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct HalfEdge {
    pub road: RoadID,
    pub forward: bool,
}

impl HalfEdge {
    pub fn reverse(self) -> Self {
        Self {
            road: self.road,
            forward: !self.forward,
        }
    }
}

/// Names a parcellable face by its smallest half-edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BlockKey(pub HalfEdge);

/// The geometry of one ground-level road, as the block graph sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct RoadEdge {
    pub src: IntersectionID,
    pub dst: IntersectionID,
    /// From src to dst, without zero-length segments.
    pub points: Vec<Vec2>,
    pub width: f32,
}

impl RoadEdge {
    pub fn new(
        src: IntersectionID,
        dst: IntersectionID,
        points: impl IntoIterator<Item = Vec2>,
        width: f32,
    ) -> Option<Self> {
        let mut pts: Vec<Vec2> = Vec::new();
        for p in points {
            if !(p.x.is_finite() && p.y.is_finite()) {
                return None;
            }
            if pts
                .last()
                .is_none_or(|last| last.distance(p) > MIN_SEGMENT_M)
            {
                pts.push(p);
            }
        }
        let points = drop_collinear(pts);
        (points.len() >= 2 && width.is_finite() && width > 0.0).then_some(Self {
            src,
            dst,
            points,
            width,
        })
    }

    /// None for roads the block graph ignores: water decks, flyovers over dry land and
    /// degenerate geometry. A water bridge that lands on dry ground at either end is a block
    /// edge like any other road.
    pub fn from_road(map: &Map, road: &Road) -> Option<Self> {
        let wet = |id: IntersectionID| {
            map.intersections()
                .get(id)
                .is_some_and(|i| map.environment().is_water(i.pos.xy()))
        };
        let (src_wet, dst_wet) = (wet(road.src), wet(road.dst));
        let elevated = road.elevated_span();
        let deck_wet =
            elevated && !src_wet && !dst_wet && super::deck_crosses_water(road, map.environment());
        if !is_bridge_edge(elevated, src_wet, dst_wet, deck_wet) {
            return None;
        }
        Self::new(
            road.src,
            road.dst,
            road.points.flatten().iter().copied(),
            road.width,
        )
    }

    fn tail(&self, forward: bool) -> IntersectionID {
        if forward {
            self.src
        } else {
            self.dst
        }
    }

    fn head(&self, forward: bool) -> IntersectionID {
        self.tail(!forward)
    }

    /// The points in walking direction.
    fn directed(&self, forward: bool) -> Vec<Vec2> {
        let mut pts = self.points.clone();
        if !forward {
            pts.reverse();
        }
        pts
    }

    /// Unit direction leaving the tail of the half-edge.
    fn dir_out(&self, forward: bool) -> Vec2 {
        let pts = &self.points;
        let (from, to) = if forward {
            (pts[0], pts[1])
        } else {
            (pts[pts.len() - 1], pts[pts.len() - 2])
        };
        (to - from).normalize()
    }

    fn length(&self) -> f32 {
        self.points.windows(2).map(|w| w[0].distance(w[1])).sum()
    }

    /// Distance from the centreline to the curb polygon.
    fn curb_offset(&self) -> f32 {
        self.width * 0.5 + FRONT_SETBACK_M
    }
}

/// Whether an elevated span belongs to the block graph. Edges are ground-level roads plus water
/// bridges with at least one dry end: a span that touches water at an end or beneath the deck,
/// but not a deck between two water bodies. A flyover or viaduct over dry land (elevated with dry
/// ends and no water beneath) is NOT an edge: its deck never touches the ground.
pub fn is_bridge_edge(elevated_span: bool, src_wet: bool, dst_wet: bool, deck_wet: bool) -> bool {
    !elevated_span || (!(src_wet && dst_wet) && (src_wet || dst_wet || deck_wet))
}

/// A parcellable face: the area inside the curbs.
#[derive(Clone, Debug)]
pub struct Block {
    /// Counter-clockwise curb polygon, `width / 2 + FRONT_SETBACK_M` off each road centreline.
    pub curb: Polygon,
    /// Curb area in m².
    pub area: f32,
    /// Outer boundaries of road components inside this face, as walked (clockwise).
    pub holes: Vec<Polygon>,
    /// The half-edges of `holes`, in hole order. These are extra frontage runs of the block.
    pub hole_runs: Vec<HalfEdge>,
    pub aabb: AABB,
    /// The face walk, counter-clockwise. A dead-end road appears twice (a slit).
    pub edges: Vec<HalfEdge>,
}

impl PartialEq for Block {
    fn eq(&self, other: &Self) -> bool {
        self.curb.0 == other.curb.0
            && self.area == other.area
            && self.holes.len() == other.holes.len()
            && self.holes.iter().zip(&other.holes).all(|(a, b)| a.0 == b.0)
            && self.hole_runs == other.hole_runs
            && self.aabb == other.aabb
            && self.edges == other.edges
    }
}

/// The outer boundary of a connected road component, walked clockwise.
#[derive(Clone, Debug)]
struct Outer {
    edges: Vec<HalfEdge>,
    curb: Polygon,
    simple: bool,
    probe: Vec2,
}

impl PartialEq for Outer {
    fn eq(&self, other: &Self) -> bool {
        self.edges == other.edges
            && self.curb.0 == other.curb.0
            && self.simple == other.simple
            && self.probe == other.probe
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Cycle {
    Face(BlockKey),
    Outer(HalfEdge),
}

/// All blocks of a map. Index 0 of `by_road` is the backward half-edge, 1 the forward one.
#[derive(Clone, Debug)]
pub struct BlockIndex {
    edges: BTreeMap<RoadID, RoadEdge>,
    adj: BTreeMap<IntersectionID, BTreeSet<RoadID>>,
    faces: BTreeMap<BlockKey, Block>,
    outers: BTreeMap<HalfEdge, Outer>,
    owner: BTreeMap<HalfEdge, Cycle>,
    by_road: BTreeMap<RoadID, [Option<BlockKey>; 2]>,
    by_chunk: BTreeMap<SubscriberChunkID, BTreeSet<BlockKey>>,
    /// Host block of every outer boundary (`None`: open frontage), keyed like `outers`.
    hosts: BTreeMap<HalfEdge, Option<BlockKey>>,
    /// Faces and outer boundaries inserted or removed since the last `assign_holes`. Always empty
    /// between public calls.
    dirty_faces: BTreeSet<BlockKey>,
    dirty_outers: BTreeSet<HalfEdge>,
    /// Every face `assign_holes` has marked affected since the last
    /// [`BlockIndex::take_dirty_faces`] — inserted and deleted faces, and both old and new
    /// hosts of re-hosted boundaries. A render-side journal, not index state: two indexes over
    /// the same map differ only in this field, which equality ignores (INFILL-1, H3). Deleted
    /// keys are retained until drained (INFILL-2, 0a); past `journal_cap` the journal is dropped
    /// and `full_invalidate` is raised instead.
    exported_affected: BTreeSet<BlockKey>,
    /// Largest journal size kept before an overflow drops it and raises
    /// [`BlockIndex::full_invalidation_pending`] (INFILL-2, 0a).
    journal_cap: usize,
    /// Raised when the journal overflowed since the last [`BlockIndex::take_full_invalidation`]:
    /// the consumer must treat every block as dirty (INFILL-2, 0a).
    full_invalidate: bool,
}

impl Default for BlockIndex {
    fn default() -> Self {
        Self {
            edges: BTreeMap::new(),
            adj: BTreeMap::new(),
            faces: BTreeMap::new(),
            outers: BTreeMap::new(),
            owner: BTreeMap::new(),
            by_road: BTreeMap::new(),
            by_chunk: BTreeMap::new(),
            hosts: BTreeMap::new(),
            dirty_faces: BTreeSet::new(),
            dirty_outers: BTreeSet::new(),
            exported_affected: BTreeSet::new(),
            journal_cap: DIRTY_JOURNAL_MAX_KEYS,
            full_invalidate: false,
        }
    }
}

/// The invalidation journal's default size cap; see [`BlockIndex::journal_cap`].
const DIRTY_JOURNAL_MAX_KEYS: usize = 4096;

impl PartialEq for BlockIndex {
    fn eq(&self, other: &Self) -> bool {
        self.edges == other.edges
            && self.adj == other.adj
            && self.faces == other.faces
            && self.outers == other.outers
            && self.owner == other.owner
            && self.by_road == other.by_road
            && self.by_chunk == other.by_chunk
            && self.hosts == other.hosts
            && self.dirty_faces == other.dirty_faces
            && self.dirty_outers == other.dirty_outers
    }
}

impl BlockIndex {
    /// Builds the index from scratch.
    pub fn rebuild(map: &Map) -> Self {
        let edges = map
            .roads()
            .iter()
            .filter_map(|(id, road)| Some((id, RoadEdge::from_road(map, road)?)))
            .collect();
        Self::from_edges(edges)
    }

    /// Builds the index from raw road geometry.
    pub fn from_edges(edges: BTreeMap<RoadID, RoadEdge>) -> Self {
        let mut this = Self {
            edges,
            ..Self::default()
        };
        for (&id, edge) in &this.edges {
            this.adj.entry(edge.src).or_default().insert(id);
            this.adj.entry(edge.dst).or_default().insert(id);
        }
        let starts = this
            .edges
            .keys()
            .flat_map(|&road| [false, true].map(|forward| HalfEdge { road, forward }));
        let starts: Vec<_> = starts.collect();
        this.trace(starts);
        this.assign_holes();
        this
    }

    /// Re-walks only the faces that can have changed after `touched` roads were added, removed
    /// or reshaped. The result equals `rebuild`.
    pub fn refresh(&mut self, map: &Map, touched: &BTreeSet<RoadID>) {
        let changes = touched
            .iter()
            .map(|&id| {
                (
                    id,
                    map.roads()
                        .get(id)
                        .and_then(|road| RoadEdge::from_road(map, road)),
                )
            })
            .collect();
        self.update(changes);
    }

    /// Applies new geometry (`None` removes the road) and refreshes the affected faces.
    pub fn update(&mut self, changes: BTreeMap<RoadID, Option<RoadEdge>>) {
        self.update_counted(changes);
    }

    /// `update`, returning how many component boundaries had to be re-hosted.
    fn update_counted(&mut self, changes: BTreeMap<RoadID, Option<RoadEdge>>) -> usize {
        let mut dirty: BTreeSet<IntersectionID> = BTreeSet::new();
        let mut stale: BTreeSet<RoadID> = BTreeSet::new();
        for (road, new) in changes {
            stale.insert(road);
            if let Some(old) = self.edges.remove(&road) {
                for node in [old.src, old.dst] {
                    if let Some(roads) = self.adj.get_mut(&node) {
                        roads.remove(&road);
                        if roads.is_empty() {
                            self.adj.remove(&node);
                        }
                    }
                    dirty.insert(node);
                }
            }
            if let Some(edge) = new {
                for node in [edge.src, edge.dst] {
                    self.adj.entry(node).or_default().insert(road);
                    dirty.insert(node);
                }
                self.edges.insert(road, edge);
            }
        }
        // Only successors at dirty nodes changed, so only cycles through them can differ.
        for node in &dirty {
            stale.extend(self.adj.get(node).into_iter().flatten().copied());
        }
        let cycles: BTreeSet<Cycle> = stale
            .iter()
            .flat_map(|&road| [false, true].map(|forward| HalfEdge { road, forward }))
            .filter_map(|edge| self.owner.get(&edge).copied())
            .collect();
        for cycle in cycles {
            self.remove_cycle(cycle);
        }
        let mut cache = BTreeMap::new();
        let starts: Vec<HalfEdge> = dirty
            .iter()
            .flat_map(|&node| self.outgoing(node, &mut cache).clone())
            .collect();
        self.trace(starts);
        self.assign_holes()
    }

    /// The half-edges leaving `node`, counter-clockwise by current geometry, ties by `RoadID`.
    fn outgoing<'c>(
        &self,
        node: IntersectionID,
        cache: &'c mut BTreeMap<IntersectionID, Vec<HalfEdge>>,
    ) -> &'c Vec<HalfEdge> {
        cache.entry(node).or_insert_with(|| {
            let mut out: Vec<(f32, HalfEdge)> = Vec::new();
            for &road in self.adj.get(&node).into_iter().flatten() {
                let Some(edge) = self.edges.get(&road) else {
                    continue;
                };
                for forward in [true, false] {
                    if edge.tail(forward) == node {
                        out.push((
                            pseudo_angle(edge.dir_out(forward)),
                            HalfEdge { road, forward },
                        ));
                    }
                }
            }
            out.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            out.into_iter().map(|(_, edge)| edge).collect()
        })
    }

    /// The next half-edge of the face on the left: the first one clockwise from the way back.
    fn successor(
        &self,
        edge: HalfEdge,
        cache: &mut BTreeMap<IntersectionID, Vec<HalfEdge>>,
    ) -> Option<HalfEdge> {
        let node = self.edges.get(&edge.road)?.head(edge.forward);
        let out = self.outgoing(node, cache);
        let back = out.iter().position(|&e| e == edge.reverse())?;
        Some(out[(back + out.len() - 1) % out.len()])
    }

    fn walk(&self, start: HalfEdge, cache: &mut BTreeMap<IntersectionID, Vec<HalfEdge>>) -> Walk {
        let mut edges = vec![start];
        let mut visited = BTreeSet::from([start]);
        let mut length = self.edges[&start.road].length();
        let mut current = start;
        loop {
            let Some(next) = self.successor(current, cache) else {
                return Walk {
                    edges,
                    complete: false,
                };
            };
            if next == start {
                // The cap is a property of the cycle, not of where the walk started.
                return Walk {
                    edges,
                    complete: length <= MAX_BLOCK_PERIMETER,
                };
            }
            if edges.len() >= MAX_FACE_HALF_EDGES || length > MAX_BLOCK_PERIMETER {
                return Walk {
                    edges,
                    complete: false,
                };
            }
            if !visited.insert(next) {
                debug_assert!(false, "face walk revisited {next:?}");
                return Walk {
                    edges,
                    complete: false,
                };
            }
            length += self.edges[&next.road].length();
            edges.push(next);
            current = next;
        }
    }

    /// Walks every start that no cycle owns yet and records the cycles it finds.
    fn trace(&mut self, starts: Vec<HalfEdge>) {
        let mut cache = BTreeMap::new();
        let mut open = BTreeSet::new();
        for start in starts {
            if self.owner.contains_key(&start) || open.contains(&start) {
                continue;
            }
            let walk = self.walk(start, &mut cache);
            if !walk.complete {
                open.extend(walk.edges);
                continue;
            }
            // Start at the smallest half-edge, so the cycle does not depend on where the walk began.
            let mut edges = walk.edges;
            let first = edges
                .iter()
                .enumerate()
                .min_by_key(|(_, e)| **e)
                .map_or(0, |(i, _)| i);
            edges.rotate_left(first);
            let area = signed_area(&self.walk_points(&edges));
            if area > DEGENERATE_WALK_AREA {
                match self.make_block(edges.clone()) {
                    Some(block) => self.insert_face(block),
                    None => open.extend(edges),
                }
            } else {
                self.insert_outer(edges);
            }
        }
    }

    fn walk_points(&self, edges: &[HalfEdge]) -> Vec<Vec2> {
        let mut points = Vec::new();
        for edge in edges {
            let pts = self.edges[&edge.road].directed(edge.forward);
            points.extend_from_slice(&pts[..pts.len() - 1]);
        }
        points
    }

    /// The curb polygon of the face on the left of `edges`. Consecutive offsets are joined at
    /// each vertex: a miter where they cross, a miter on a reflex corner up to `MITER_LIMIT`
    /// offsets, otherwise a bevel.
    fn curb_points(&self, edges: &[HalfEdge]) -> Vec<Vec2> {
        let directed: Vec<(Vec<Vec2>, f32)> = edges
            .iter()
            .map(|e| {
                let edge = &self.edges[&e.road];
                (edge.directed(e.forward), edge.curb_offset())
            })
            .collect();
        let dir = |a: Vec2, b: Vec2| (b - a).normalize();
        let mut curb = Vec::new();
        for (i, (pts, offset)) in directed.iter().enumerate() {
            let (prev, prev_offset) = &directed[(i + directed.len() - 1) % directed.len()];
            let a = dir(prev[prev.len() - 2], prev[prev.len() - 1]);
            push_join(
                &mut curb,
                pts[0],
                a,
                *prev_offset,
                dir(pts[0], pts[1]),
                *offset,
            );
            for k in 1..pts.len() - 1 {
                let (u, v) = (dir(pts[k - 1], pts[k]), dir(pts[k], pts[k + 1]));
                push_join(&mut curb, pts[k], u, *offset, v, *offset);
            }
        }
        curb
    }

    fn make_block(&self, edges: Vec<HalfEdge>) -> Option<Block> {
        let curb = self.curb_points(&edges);
        if curb.len() > MAX_CURB_VERTICES || !is_simple(&curb) {
            return None;
        }
        let area = signed_area(&curb);
        if !(f64::from(MIN_BLOCK_AREA)..=f64::from(MAX_BLOCK_AREA)).contains(&area) {
            return None;
        }
        let perimeter: f32 = (0..curb.len())
            .map(|i| curb[i].distance(curb[(i + 1) % curb.len()]))
            .sum();
        if perimeter > MAX_BLOCK_PERIMETER {
            return None;
        }
        let (ll, ur) = geom::minmax(curb.iter().copied())?;
        Some(Block {
            curb: Polygon(curb),
            area: area as f32,
            holes: Vec::new(),
            hole_runs: Vec::new(),
            aabb: AABB::new_ll_ur(ll, ur),
            edges,
        })
    }

    fn insert_face(&mut self, block: Block) {
        let key = BlockKey(*block.edges.iter().min().expect("a walk has half-edges"));
        for &edge in &block.edges {
            self.owner.insert(edge, Cycle::Face(key));
            self.set_by_road(edge, Some(key));
        }
        for chunk in chunks_of(block.aabb) {
            self.by_chunk.entry(chunk).or_default().insert(key);
        }
        self.faces.insert(key, block);
        self.dirty_faces.insert(key);
    }

    fn insert_outer(&mut self, edges: Vec<HalfEdge>) {
        let key = *edges.iter().min().expect("a walk has half-edges");
        let curb = self.curb_points(&edges);
        let simple = curb.len() <= MAX_CURB_VERTICES && is_simple(&curb);
        let probe = self.walk_points(&edges)[0];
        for &edge in &edges {
            self.owner.insert(edge, Cycle::Outer(key));
        }
        self.dirty_outers.insert(key);
        self.outers.insert(
            key,
            Outer {
                edges,
                curb: Polygon(curb),
                simple,
                probe,
            },
        );
    }

    fn remove_cycle(&mut self, cycle: Cycle) {
        match cycle {
            Cycle::Face(key) => {
                let Some(block) = self.faces.remove(&key) else {
                    return;
                };
                self.dirty_faces.insert(key);
                for edge in &block.edges {
                    self.owner.remove(edge);
                    self.set_by_road(*edge, None);
                }
                // The hole boundaries are still owned by their own cycles.
                for edge in &block.hole_runs {
                    self.set_by_road(*edge, None);
                }
                for chunk in chunks_of(block.aabb) {
                    if let Some(keys) = self.by_chunk.get_mut(&chunk) {
                        keys.remove(&key);
                        if keys.is_empty() {
                            self.by_chunk.remove(&chunk);
                        }
                    }
                }
            }
            Cycle::Outer(key) => {
                let Some(outer) = self.outers.remove(&key) else {
                    return;
                };
                for edge in outer.edges {
                    self.owner.remove(&edge);
                    self.set_by_road(edge, None);
                }
            }
        }
    }

    fn set_by_road(&mut self, edge: HalfEdge, key: Option<BlockKey>) {
        let slot = usize::from(edge.forward);
        match key {
            Some(key) => self.by_road.entry(edge.road).or_default()[slot] = Some(key),
            None => {
                if let Some(entry) = self.by_road.get_mut(&edge.road) {
                    entry[slot] = None;
                    if entry.iter().all(Option::is_none) {
                        self.by_road.remove(&edge.road);
                    }
                }
            }
        }
    }

    /// The smallest block whose curb contains the outer boundary's probe point.
    fn host_of(&self, outer: &Outer) -> Option<BlockKey> {
        if !outer.simple {
            return None;
        }
        self.by_chunk
            .get(&SubscriberChunkID::new(outer.probe))?
            .iter()
            .filter_map(|&key| {
                let block = &self.faces[&key];
                (block.aabb.contains(outer.probe) && block.curb.contains(outer.probe))
                    .then_some((block.area, key))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
            .map(|(_, key)| key)
    }

    /// Gives every component boundary to the block that contains it, or leaves it open.
    ///
    /// Local: only boundaries that are new, whose host changed, or that lie inside a face that was
    /// just (re)built are re-hosted, and only the blocks involved get their hole lists rewritten.
    /// The scan over all boundaries is an AABB test per fresh face, no polygon work.
    fn assign_holes(&mut self) -> usize {
        let dirty_faces = std::mem::take(&mut self.dirty_faces);
        let dirty_outers = std::mem::take(&mut self.dirty_outers);
        let mut affected: BTreeSet<BlockKey> = dirty_faces.clone();
        let gone: Vec<HalfEdge> = self
            .hosts
            .keys()
            .filter(|key| !self.outers.contains_key(key))
            .copied()
            .collect();
        for key in gone {
            if let Some(Some(old)) = self.hosts.remove(&key) {
                affected.insert(old);
            }
        }
        let fresh: Vec<AABB> = dirty_faces
            .iter()
            .filter_map(|key| self.faces.get(key))
            .map(|block| block.aabb)
            .collect();
        let rehost: Vec<HalfEdge> = self
            .outers
            .iter()
            .filter(|(key, outer)| {
                let old = self.hosts.get(key).copied();
                old.is_none()
                    || dirty_outers.contains(key)
                    || old
                        .flatten()
                        .is_some_and(|host| dirty_faces.contains(&host))
                    || fresh.iter().any(|aabb| aabb.contains(outer.probe))
            })
            .map(|(&key, _)| key)
            .collect();
        let rehosted = rehost.len();
        for key in rehost {
            let host = self.host_of(&self.outers[&key]);
            if let Some(Some(old)) = self.hosts.insert(key, host) {
                affected.insert(old);
            }
            affected.extend(host);
            let edges = self.outers[&key].edges.clone();
            for edge in edges {
                self.set_by_road(edge, host);
            }
        }
        // INFILL-1 (H3): journal the complete affected set — deleted keys included, both hole
        // hosts included — before the loop below consumes it. Accumulates across refreshes until
        // `take_dirty_faces` drains it.
        self.exported_affected.extend(affected.iter().copied());
        // INFILL-2 (0a): the journal is never pruned while undrained — a deletion from an
        // earlier refresh must survive until the consumer sees it. Past the cap the journal is
        // dropped whole and the full-invalidation flag raised: the consumer invalidates every
        // cached raster instead of acting on a truncated set.
        if self.exported_affected.len() > self.journal_cap {
            self.exported_affected.clear();
            self.full_invalidate = true;
        }
        for key in affected {
            let Some(block) = self.faces.get_mut(&key) else {
                continue;
            };
            block.holes.clear();
            block.hole_runs.clear();
            for (outer_key, host) in &self.hosts {
                if *host == Some(key) {
                    let outer = &self.outers[outer_key];
                    block.holes.push(outer.curb.clone());
                    block.hole_runs.extend(outer.edges.iter().copied());
                }
            }
        }
        rehosted
    }

    pub fn get(&self, key: BlockKey) -> Option<&Block> {
        self.faces.get(&key)
    }

    pub fn blocks(&self) -> impl Iterator<Item = (BlockKey, &Block)> + '_ {
        self.faces.iter().map(|(&key, block)| (key, block))
    }

    pub fn len(&self) -> usize {
        self.faces.len()
    }

    pub fn is_empty(&self) -> bool {
        self.faces.is_empty()
    }

    /// The block a half-edge bounds, including hole runs. None for open frontage.
    pub fn key_of(&self, edge: HalfEdge) -> Option<BlockKey> {
        self.by_road.get(&edge.road)?[usize::from(edge.forward)]
    }

    pub fn blocks_in_chunk(&self, chunk: SubscriberChunkID) -> impl Iterator<Item = BlockKey> + '_ {
        self.by_chunk.get(&chunk).into_iter().flatten().copied()
    }

    /// The graph edge for a road, if the block graph includes it.
    pub fn edge(&self, road: RoadID) -> Option<&RoadEdge> {
        self.edges.get(&road)
    }

    /// The complete set of block keys affected since the last call: inserted and deleted faces,
    /// and both old and new hosts of every re-hosted component boundary (INFILL-1, H3). Keys
    /// accumulate until drained — a deletion survives undrained refreshes (INFILL-2, 0a) — past
    /// [`BlockIndex::journal_cap`] the journal is dropped and the full-invalidation flag raised.
    /// The render path invalidates cached rasters, strokes and decks for these keys; each key is
    /// reported once, and the journal is empty again after the call.
    pub fn take_dirty_faces(&mut self) -> BTreeSet<BlockKey> {
        std::mem::take(&mut self.exported_affected)
    }

    /// True while the invalidation journal has overflowed since the last
    /// [`BlockIndex::take_full_invalidation`]: the journal was dropped rather than truncated, so
    /// the consumer must invalidate every cached block raster (INFILL-2, 0a).
    pub fn full_invalidation_pending(&self) -> bool {
        self.full_invalidate
    }

    #[cfg(test)]
    pub(crate) fn set_test_journal_cap(&mut self, cap: usize) {
        self.journal_cap = cap;
    }

    /// Takes the full-invalidation flag; drains like [`BlockIndex::take_dirty_faces`].
    pub fn take_full_invalidation(&mut self) -> bool {
        std::mem::take(&mut self.full_invalidate)
    }
}

struct Walk {
    edges: Vec<HalfEdge>,
    complete: bool,
}

fn drop_collinear(points: Vec<Vec2>) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(points.len());
    for p in points {
        while out.len() >= 2 {
            let (a, b) = (out[out.len() - 2], out[out.len() - 1]);
            let (ab, ap) = (b - a, p - a);
            let len = ap.mag();
            let along = ab.dot(ap);
            if len <= MIN_SEGMENT_M
                || along <= 0.0
                || along >= len * len
                || (cross(ap, ab) / len).abs() >= COLLINEAR_TOLERANCE_M
            {
                break;
            }
            out.pop();
        }
        out.push(p);
    }
    out
}

fn cross(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}

/// Shoelace area, positive for counter-clockwise rings.
fn signed_area(points: &[Vec2]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            f64::from(a.x) * f64::from(b.y) - f64::from(b.x) * f64::from(a.y)
        })
        .sum::<f64>()
        * 0.5
}

/// Appends the curb vertices at `p`, where the face boundary turns from direction `a` (offset
/// `da` to its left) to direction `b` (offset `db`).
fn push_join(out: &mut Vec<Vec2>, p: Vec2, a: Vec2, da: f32, b: Vec2, db: f32) {
    let pa = p + Vec2::new(-a.y, a.x) * da;
    let pb = p + Vec2::new(-b.y, b.x) * db;
    let turn = cross(a, b);
    if turn.abs() < 1e-4 {
        out.push(pa);
        if a.dot(b) < 0.0 || pa.distance(pb) > MIN_SEGMENT_M {
            out.push(pb);
        }
        return;
    }
    let miter = pa + a * (cross(pb - pa, b) / turn);
    // A left turn is a convex corner of the face, where the offsets must cross.
    if turn > 0.0 || miter.distance(p) <= MITER_LIMIT * da.max(db) {
        out.push(miter);
    } else {
        out.push(pa);
        out.push(pb);
    }
}

fn chunks_of(aabb: AABB) -> impl Iterator<Item = SubscriberChunkID> {
    let (a, b) = (
        SubscriberChunkID::new(aabb.ll),
        SubscriberChunkID::new(aabb.ur),
    );
    (a.0..=b.0).flat_map(move |x| (a.1..=b.1).map(move |y| SubscriberChunkID::new_i16(x, y)))
}

fn on_segment(a: Vec2, b: Vec2, p: Vec2) -> bool {
    p.x >= a.x.min(b.x) && p.x <= a.x.max(b.x) && p.y >= a.y.min(b.y) && p.y <= a.y.max(b.y)
}

/// Closed segment intersection: touching counts.
fn segments_meet(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let d1 = cross(d - c, a - c);
    let d2 = cross(d - c, b - c);
    let d3 = cross(b - a, c - a);
    let d4 = cross(b - a, d - a);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }
    (d1 == 0.0 && on_segment(c, d, a))
        || (d2 == 0.0 && on_segment(c, d, b))
        || (d3 == 0.0 && on_segment(a, b, c))
        || (d4 == 0.0 && on_segment(a, b, d))
}

/// No two non-adjacent edges meet, and no edge doubles back on its neighbour.
fn is_simple(points: &[Vec2]) -> bool {
    let n = points.len();
    if n < 3 {
        return false;
    }
    let seg = |i: usize| (points[i % n], points[(i + 1) % n]);
    for i in 0..n {
        let (a, b) = seg(i);
        if a.distance(b) <= MIN_SEGMENT_M {
            return false;
        }
        let (_, c) = seg(i + 1);
        let (u, v) = ((b - a).normalize(), (c - b).normalize());
        if cross(u, v).abs() < 1e-4 && u.dot(v) < 0.0 {
            return false;
        }
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (c, d) = seg(j);
            if segments_meet(a, b, c, d) {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
impl BlockIndex {
    /// Every half-edge has exactly one predecessor and one successor.
    fn successor_is_permutation(&self) -> bool {
        let mut cache = BTreeMap::new();
        let mut successors = BTreeSet::new();
        for &road in self.edges.keys() {
            for forward in [false, true] {
                match self.successor(HalfEdge { road, forward }, &mut cache) {
                    Some(next) => successors.insert(next),
                    None => return false,
                };
            }
        }
        successors.len() == 2 * self.edges.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{
        Environment, IntersectionID, LanePatternBuilder, MapProject, RoadSegmentKind,
    };
    use geom::{vec2, vec3};
    use slotmapd::HopSlotMap;

    // ---------------------------------------------------------------- synthetic fixtures

    struct Fixture {
        nodes: HopSlotMap<IntersectionID, ()>,
        roads: HopSlotMap<RoadID, ()>,
        pos: BTreeMap<IntersectionID, Vec2>,
        edges: BTreeMap<RoadID, RoadEdge>,
        index: BlockIndex,
    }

    const W: f32 = 14.0;

    impl Fixture {
        fn new() -> Self {
            Self {
                nodes: HopSlotMap::with_key(),
                roads: HopSlotMap::with_key(),
                pos: BTreeMap::new(),
                edges: BTreeMap::new(),
                index: BlockIndex::default(),
            }
        }

        fn node(&mut self, x: f32, y: f32) -> IntersectionID {
            let id = self.nodes.insert(());
            self.pos.insert(id, vec2(x, y));
            id
        }

        fn road(&mut self, a: IntersectionID, b: IntersectionID) -> RoadID {
            self.road_via(a, b, &[], W)
        }

        fn road_via(
            &mut self,
            a: IntersectionID,
            b: IntersectionID,
            via: &[Vec2],
            w: f32,
        ) -> RoadID {
            let id = self.roads.insert(());
            let pts = std::iter::once(self.pos[&a])
                .chain(via.iter().copied())
                .chain(std::iter::once(self.pos[&b]));
            let edge = RoadEdge::new(a, b, pts, w).unwrap();
            self.edges.insert(id, edge.clone());
            self.index.update([(id, Some(edge))].into());
            id
        }

        fn remove(&mut self, id: RoadID) {
            self.edges.remove(&id);
            self.index.update([(id, None)].into());
        }

        /// A new road id and its edge, not yet in the index (for batched updates).
        fn new_edge(
            &mut self,
            a: IntersectionID,
            b: IntersectionID,
            via: &[Vec2],
            w: f32,
        ) -> (RoadID, Option<RoadEdge>) {
            let id = self.roads.insert(());
            let pts = std::iter::once(self.pos[&a])
                .chain(via.iter().copied())
                .chain(std::iter::once(self.pos[&b]));
            (id, RoadEdge::new(a, b, pts, w))
        }

        /// One `update` call for several changes, as `split_road` or a merge emits them.
        fn apply(&mut self, changes: Vec<(RoadID, Option<RoadEdge>)>) {
            for (id, edge) in &changes {
                match edge {
                    Some(edge) => self.edges.insert(*id, edge.clone()),
                    None => self.edges.remove(id),
                };
            }
            self.index.update(changes.into_iter().collect());
        }

        /// A closed polygon of straight roads through `pts`.
        fn ring(&mut self, pts: &[Vec2]) -> Vec<RoadID> {
            let ids: Vec<_> = pts.iter().map(|p| self.node(p.x, p.y)).collect();
            (0..ids.len())
                .map(|i| self.road(ids[i], ids[(i + 1) % ids.len()]))
                .collect()
        }

        fn assert_consistent(&self) {
            let rebuilt = BlockIndex::from_edges(self.edges.clone());
            let (a, b) = (&self.index, &rebuilt);
            assert_eq!(a.edges, b.edges, "edges");
            assert_eq!(a.adj, b.adj, "adj");
            assert_eq!(a.faces, b.faces, "faces");
            assert_eq!(a.outers, b.outers, "outers");
            assert_eq!(a.owner, b.owner, "owner");
            assert_eq!(a.by_road, b.by_road, "by_road");
            assert_eq!(a.by_chunk, b.by_chunk, "by_chunk");
            assert_eq!(a.hosts, b.hosts, "hosts");
        }
    }

    fn rect(x0: f32, y0: f32, x1: f32, y1: f32) -> [Vec2; 4] {
        [vec2(x0, y0), vec2(x1, y0), vec2(x1, y1), vec2(x0, y1)]
    }

    fn only_block(index: &BlockIndex) -> (BlockKey, &Block) {
        assert_eq!(index.len(), 1, "expected exactly one block");
        index.blocks().next().unwrap()
    }

    // ---------------------------------------------------------------- map fixtures

    fn grid_map(n: usize, spacing: f32) -> (Map, Vec<Vec<IntersectionID>>) {
        let mut map = Map::empty();
        let nodes: Vec<Vec<IntersectionID>> = (0..n)
            .map(|y| {
                (0..n)
                    .map(|x| {
                        map.add_intersection(vec3(x as f32 * spacing, y as f32 * spacing, 0.3))
                    })
                    .collect()
            })
            .collect();
        let pattern = LanePatternBuilder::new().build();
        for y in 0..n {
            for x in 0..n {
                if x + 1 < n {
                    map.connect(
                        nodes[y][x],
                        nodes[y][x + 1],
                        &pattern,
                        RoadSegmentKind::Straight,
                    )
                    .unwrap();
                }
                if y + 1 < n {
                    map.connect(
                        nodes[y][x],
                        nodes[y + 1][x],
                        &pattern,
                        RoadSegmentKind::Straight,
                    )
                    .unwrap();
                }
            }
        }
        (map, nodes)
    }

    fn snapshot(map: &Map) -> BTreeMap<RoadID, RoadEdge> {
        map.roads()
            .iter()
            .filter_map(|(id, road)| Some((id, RoadEdge::from_road(map, road)?)))
            .collect()
    }

    /// The roads whose graph geometry differs between two snapshots.
    fn touched(before: &BTreeMap<RoadID, RoadEdge>, map: &Map) -> BTreeSet<RoadID> {
        let after = snapshot(map);
        before
            .keys()
            .chain(after.keys())
            .filter(|id| before.get(id) != after.get(id))
            .copied()
            .collect()
    }

    // ---------------------------------------------------------------- tests

    #[test]
    fn six_by_six_grid_has_25_blocks_and_an_open_outer_face() {
        let (map, _) = grid_map(6, 120.0);
        let index = BlockIndex::rebuild(&map);
        assert_eq!(
            index.edges.len(),
            map.roads().len(),
            "every road is a graph edge"
        );
        assert_eq!(index.len(), 25);
        let w = map.roads().values().next().unwrap().width;
        let inner = 120.0 - w - 2.0 * FRONT_SETBACK_M;
        for (key, block) in index.blocks() {
            assert_eq!(block.edges.len(), 4);
            assert_eq!(key.0, *block.edges.iter().min().unwrap());
            assert!((block.area - inner * inner).abs() < 1.0, "{}", block.area);
            assert!(block.holes.is_empty());
        }
        let mut keyed = 0;
        let mut open = 0;
        for (id, _) in map.roads() {
            for forward in [false, true] {
                match index.key_of(HalfEdge { road: id, forward }) {
                    Some(key) => {
                        keyed += 1;
                        assert!(index
                            .get(key)
                            .unwrap()
                            .edges
                            .contains(&HalfEdge { road: id, forward }));
                    }
                    None => open += 1,
                }
            }
        }
        assert_eq!(keyed, 25 * 4);
        assert_eq!(
            open, 20,
            "the outer face has one open half-edge per boundary road"
        );
    }

    #[test]
    fn t_junction_splits_a_rectangle_in_two() {
        let mut f = Fixture::new();
        let a = f.node(0.0, 0.0);
        let b = f.node(120.0, 0.0);
        let c = f.node(240.0, 0.0);
        let d = f.node(240.0, 120.0);
        let e = f.node(120.0, 120.0);
        let g = f.node(0.0, 120.0);
        for (p, q) in [(a, b), (b, c), (c, d), (d, e), (e, g), (g, a), (b, e)] {
            f.road(p, q);
        }
        assert_eq!(f.index.len(), 2);
        let stub_end = f.node(120.0, 200.0);
        f.road(e, stub_end);
        assert_eq!(
            f.index.len(),
            2,
            "a stub into the open does not change the blocks"
        );
        f.assert_consistent();
    }

    #[test]
    fn dead_end_road_is_a_slit_of_its_block() {
        let mut plain = Fixture::new();
        plain.ring(&rect(0.0, 0.0, 200.0, 200.0));
        let (_, plain_block) = only_block(&plain.index);

        let mut f = Fixture::new();
        let pts = [
            vec2(0.0, 0.0),
            vec2(200.0, 0.0),
            vec2(200.0, 200.0),
            vec2(100.0, 200.0),
            vec2(0.0, 200.0),
        ];
        let ids: Vec<_> = pts.iter().map(|p| f.node(p.x, p.y)).collect();
        for i in 0..ids.len() {
            f.road(ids[i], ids[(i + 1) % ids.len()]);
        }
        let tip = f.node(100.0, 120.0);
        let stub = f.road(ids[3], tip);
        let (_, block) = only_block(&f.index);
        assert_eq!(
            block.edges.len(),
            5 + 2,
            "five ring roads plus the stub twice"
        );
        assert!(block.edges.contains(&HalfEdge {
            road: stub,
            forward: true
        }));
        assert!(block.edges.contains(&HalfEdge {
            road: stub,
            forward: false
        }));
        assert!(block.area < plain_block.area);
        assert!(super::is_simple(&block.curb.0));
        f.assert_consistent();
    }

    #[test]
    fn curved_side_keeps_a_simple_block() {
        let mut f = Fixture::new();
        let a = f.node(0.0, 0.0);
        let b = f.node(200.0, 0.0);
        let c = f.node(200.0, 200.0);
        let d = f.node(0.0, 200.0);
        let arc: Vec<Vec2> = (1..16)
            .map(|i| {
                let t = i as f32 / 16.0 * std::f32::consts::PI;
                vec2(100.0 - 100.0 * t.cos(), -30.0 * t.sin())
            })
            .collect();
        f.road_via(a, b, &arc, W);
        f.road(b, c);
        f.road(c, d);
        f.road(d, a);
        let (_, block) = only_block(&f.index);
        assert!(block.area > 20_000.0);
        assert!(super::is_simple(&block.curb.0));
        f.assert_consistent();
    }

    #[test]
    fn triangle_and_parallelogram_are_blocks() {
        let mut f = Fixture::new();
        f.ring(&[vec2(0.0, 0.0), vec2(150.0, 0.0), vec2(75.0, 130.0)]);
        let (_, tri) = only_block(&f.index);
        assert!(tri.area > 1500.0 && tri.area < 9700.0, "{}", tri.area);
        let mut g = Fixture::new();
        g.ring(&[
            vec2(0.0, 0.0),
            vec2(150.0, 0.0),
            vec2(200.0, 100.0),
            vec2(50.0, 100.0),
        ]);
        let (_, par) = only_block(&g.index);
        assert!(par.area > 3000.0 && par.area < 15000.0, "{}", par.area);
    }

    #[test]
    fn thin_face_is_open() {
        let mut f = Fixture::new();
        f.ring(&rect(0.0, 0.0, 200.0, 12.0));
        assert!(f.index.is_empty(), "the curbs of a 12 m wide strip cross");
        f.assert_consistent();
    }

    #[test]
    fn simplicity_test_rejects_bowties_and_spikes() {
        let bowtie = [
            vec2(0.0, 0.0),
            vec2(10.0, 10.0),
            vec2(10.0, 0.0),
            vec2(0.0, 10.0),
        ];
        assert!(!super::is_simple(&bowtie));
        let spike = [
            vec2(0.0, 0.0),
            vec2(10.0, 0.0),
            vec2(20.0, 0.0),
            vec2(5.0, 0.0),
            vec2(5.0, 10.0),
        ];
        assert!(!super::is_simple(&spike));
        assert!(super::is_simple(&rect(0.0, 0.0, 5.0, 5.0)));
    }

    #[test]
    fn island_component_is_a_hole_of_its_block() {
        let mut f = Fixture::new();
        f.ring(&rect(0.0, 0.0, 400.0, 400.0));
        let island = f.ring(&rect(150.0, 150.0, 250.0, 250.0));
        let blocks: Vec<_> = f.index.blocks().map(|(k, b)| (k, b.holes.len())).collect();
        assert_eq!(blocks.len(), 2, "the big face and the island's own face");
        let (host, holes) = *blocks.iter().find(|(_, h)| *h > 0).unwrap();
        assert_eq!(holes, 1);
        let block = f.index.get(host).unwrap();
        assert_eq!(block.hole_runs.len(), 4);
        for &run in &block.hole_runs {
            assert_eq!(f.index.key_of(run), Some(host));
            assert!(island.contains(&run.road));
        }
        f.assert_consistent();
        // Removing an island road removes the hole and keeps the index consistent.
        f.remove(island[0]);
        let host = f.index.get(host).unwrap();
        assert_eq!(host.holes.len(), 1, "a path is still a component boundary");
        assert_eq!(host.hole_runs.len(), 6);
        f.assert_consistent();
    }

    #[test]
    fn block_keys_are_stable_under_unrelated_edits() {
        let mut f = Fixture::new();
        let nodes: Vec<Vec<_>> = (0..4)
            .map(|y| {
                (0..4)
                    .map(|x| f.node(x as f32 * 120.0, y as f32 * 120.0))
                    .collect()
            })
            .collect();
        for y in 0..4 {
            for x in 0..4 {
                if x < 3 {
                    f.road(nodes[y][x], nodes[y][x + 1]);
                }
                if y < 3 {
                    f.road(nodes[y][x], nodes[y + 1][x]);
                }
            }
        }
        let before: Vec<_> = f.index.blocks().map(|(k, _)| k).collect();
        assert_eq!(before.len(), 9);
        let far_a = f.node(2000.0, 2000.0);
        let far_b = f.node(2200.0, 2000.0);
        f.road(far_a, far_b);
        let after: Vec<_> = f.index.blocks().map(|(k, _)| k).collect();
        assert_eq!(before, after);
        // A road through one block splits it and leaves the other eight keys alone.
        let cross_a = f.node(60.0, 0.0);
        let cross_b = f.node(60.0, 120.0);
        f.road(cross_a, cross_b);
        f.assert_consistent();
        let kept = f.index.blocks().filter(|(k, _)| before.contains(k)).count();
        assert!(
            kept >= 8,
            "only the crossed block may change key, {kept} kept"
        );
    }

    #[test]
    fn successor_order_ignores_the_stored_intersection_road_order() {
        let (mut map, nodes) = grid_map(3, 120.0);
        let reference = BlockIndex::rebuild(&map);
        for row in &nodes {
            for &id in row {
                map.intersections[id].roads.reverse();
            }
        }
        assert_eq!(BlockIndex::rebuild(&map), reference);
        assert_eq!(reference.len(), 4);
    }

    #[test]
    fn equal_angle_overlap_pair_terminates() {
        let mut f = Fixture::new();
        let o = f.node(0.0, 0.0);
        let far = f.node(100.0, 0.0);
        let near = f.node(50.0, 0.0);
        let up = f.node(0.0, 100.0);
        f.road(o, far);
        f.road(o, near);
        f.road(o, up);
        f.road(far, up);
        f.assert_consistent();
        assert!(f.index.successor_is_permutation());
    }

    #[test]
    fn walks_over_the_half_edge_cap_are_open() {
        let mut f = Fixture::new();
        let n = MAX_FACE_HALF_EDGES + 1;
        let r = 320.0;
        let pts: Vec<Vec2> = (0..n)
            .map(|i| {
                let t = i as f32 / n as f32 * std::f32::consts::TAU;
                vec2(r * t.cos(), r * t.sin())
            })
            .collect();
        let ring = f.ring(&pts);
        assert!(f.index.is_empty());
        let start = HalfEdge {
            road: ring[0],
            forward: true,
        };
        assert!(!f.index.walk(start, &mut BTreeMap::new()).complete);
        f.assert_consistent();
    }

    /// Deterministic xorshift, so fuzz failures replay.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            self.0
        }
        fn below(&mut self, n: usize) -> usize {
            (self.next() % n as u64) as usize
        }
    }

    #[test]
    fn fuzz_add_remove_split_bend_merge_terminates_and_matches_rebuild() {
        for seed in 1..=6u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
            let mut f = Fixture::new();
            let nodes: Vec<_> = (0..14)
                .map(|_| f.node(rng.below(8) as f32 * 80.0, rng.below(8) as f32 * 80.0))
                .collect();
            let mut live: Vec<RoadID> = Vec::new();
            for _ in 0..120 {
                match rng.below(9) {
                    0 | 1 => {
                        let (a, b) = (nodes[rng.below(nodes.len())], nodes[rng.below(nodes.len())]);
                        if f.pos[&a] != f.pos[&b] {
                            let w = 8.0 + rng.below(8) as f32;
                            let bend = vec2(
                                rng.below(8) as f32 * 80.0 + 40.0,
                                rng.below(8) as f32 * 80.0,
                            );
                            let via: &[Vec2] = if rng.below(3) == 0 { &[bend][..] } else { &[] };
                            live.push(f.road_via(a, b, via, w));
                        }
                    }
                    2 if !live.is_empty() => {
                        let id = live.swap_remove(rng.below(live.len()));
                        f.remove(id);
                    }
                    3 if !live.is_empty() => {
                        // Bend: replace the geometry of a road in place.
                        let id = live[rng.below(live.len())];
                        let old = f.edges[&id].clone();
                        let mid = (f.pos[&old.src] + f.pos[&old.dst]) * 0.5
                            + vec2(
                                rng.below(5) as f32 * 10.0 - 20.0,
                                rng.below(5) as f32 * 10.0 - 20.0,
                            );
                        let edge = RoadEdge::new(
                            old.src,
                            old.dst,
                            [f.pos[&old.src], mid, f.pos[&old.dst]],
                            old.width,
                        );
                        if let Some(edge) = edge {
                            f.edges.insert(id, edge.clone());
                            f.index.update([(id, Some(edge))].into());
                        }
                    }
                    4 if !live.is_empty() => {
                        // Split a road at a new node, then sometimes merge it back.
                        let id = live.swap_remove(rng.below(live.len()));
                        let old = f.edges[&id].clone();
                        let mid = (f.pos[&old.src] + f.pos[&old.dst]) * 0.5;
                        let m = f.node(mid.x, mid.y);
                        f.remove(id);
                        live.push(f.road_via(old.src, m, &[], old.width));
                        live.push(f.road_via(m, old.dst, &[], old.width));
                    }
                    5 if !live.is_empty() => {
                        // Batched split, as `split_road` emits it: 1 removal + 2 additions in
                        // one update.
                        let id = live.swap_remove(rng.below(live.len()));
                        let old = f.edges[&id].clone();
                        let mid = (f.pos[&old.src] + f.pos[&old.dst]) * 0.5;
                        let m = f.node(mid.x, mid.y);
                        let (a, ea) = f.new_edge(old.src, m, &[], old.width);
                        let (b, eb) = f.new_edge(m, old.dst, &[], old.width);
                        f.apply(vec![(id, None), (a, ea), (b, eb)]);
                        live.extend([a, b]);
                    }
                    6 => {
                        // Merge: a node with exactly two roads is dissolved into one road.
                        let mut degree: BTreeMap<IntersectionID, Vec<RoadID>> = BTreeMap::new();
                        for (&id, e) in &f.edges {
                            degree.entry(e.src).or_default().push(id);
                            degree.entry(e.dst).or_default().push(id);
                        }
                        let pairs: Vec<_> = degree
                            .values()
                            .filter(|v| v.len() == 2 && v[0] != v[1])
                            .cloned()
                            .collect();
                        if !pairs.is_empty() {
                            let pair = &pairs[rng.below(pairs.len())];
                            let (e0, e1) = (f.edges[&pair[0]].clone(), f.edges[&pair[1]].clone());
                            let other = |e: &RoadEdge, shared: IntersectionID| {
                                if e.src == shared {
                                    e.dst
                                } else {
                                    e.src
                                }
                            };
                            let shared = [e0.src, e0.dst]
                                .into_iter()
                                .find(|n| *n == e1.src || *n == e1.dst)
                                .unwrap();
                            let (a, b) = (other(&e0, shared), other(&e1, shared));
                            if a != b && f.pos[&a] != f.pos[&b] {
                                let (m, em) = f.new_edge(a, b, &[], e0.width);
                                f.apply(vec![(pair[0], None), (pair[1], None), (m, em)]);
                                live.retain(|r| *r != pair[0] && *r != pair[1]);
                                live.push(m);
                            }
                        }
                    }
                    7 => {
                        // An island ring (a hole candidate) in one update.
                        let (cx, cy) = (rng.below(8) as f32 * 80.0, rng.below(8) as f32 * 80.0);
                        let ids: Vec<_> = rect(cx - 15.0, cy - 15.0, cx + 15.0, cy + 15.0)
                            .iter()
                            .map(|p| f.node(p.x, p.y))
                            .collect();
                        let changes: Vec<_> = (0..4)
                            .map(|i| f.new_edge(ids[i], ids[(i + 1) % 4], &[], 6.0))
                            .collect();
                        live.extend(changes.iter().map(|c| c.0));
                        f.apply(changes);
                    }
                    8 if live.len() >= 2 => {
                        // A mixed batch: remove two roads and add one in one update.
                        let a = live.swap_remove(rng.below(live.len()));
                        let b = live.swap_remove(rng.below(live.len()));
                        let (n0, n1) =
                            (nodes[rng.below(nodes.len())], nodes[rng.below(nodes.len())]);
                        let mut changes = vec![(a, None), (b, None)];
                        if f.pos[&n0] != f.pos[&n1] {
                            let (id, edge) = f.new_edge(n0, n1, &[], 10.0);
                            live.push(id);
                            changes.push((id, edge));
                        }
                        f.apply(changes);
                    }
                    _ => {}
                }
                f.assert_consistent();
                assert!(f.index.successor_is_permutation());
            }
        }
    }

    #[test]
    fn real_map_edits_match_rebuild() {
        let (mut map, nodes) = grid_map(3, 120.0);
        let mut index = BlockIndex::rebuild(&map);
        assert_eq!(index.len(), 4);
        let pattern = LanePatternBuilder::new().build();

        // Remove a middle road: two blocks merge.
        let before = snapshot(&map);
        let middle = map
            .roads()
            .iter()
            .find(|(_, r)| r.src == nodes[1][0] && r.dst == nodes[1][1])
            .map(|(id, _)| id)
            .unwrap();
        map.remove_road(middle);
        index.refresh(&map, &touched(&before, &map));
        assert_eq!(index, BlockIndex::rebuild(&map));
        assert_eq!(index.len(), 3);

        // Add a diagonal: one block splits.
        let before = snapshot(&map);
        map.connect(
            nodes[0][0],
            nodes[1][1],
            &pattern,
            RoadSegmentKind::Straight,
        )
        .unwrap();
        index.refresh(&map, &touched(&before, &map));
        assert_eq!(index, BlockIndex::rebuild(&map));
        assert_eq!(index.len(), 4);

        // Remove the centre junction with all its roads.
        let before = snapshot(&map);
        map.remove_intersection(nodes[1][1]);
        index.refresh(&map, &touched(&before, &map));
        assert_eq!(index, BlockIndex::rebuild(&map));
        assert_eq!(index.len(), 1, "only the outer ring is left");

        // Reload equality: a clone rebuilds to the same index.
        assert_eq!(BlockIndex::rebuild(&map.clone()), index);
    }

    #[test]
    fn ground_roads_and_dry_ended_water_bridges_are_edges() {
        // Ground-level roads are always edges.
        assert!(is_bridge_edge(false, false, false, false));
        assert!(is_bridge_edge(false, true, true, true));
        // Elevated: a water bridge (wet end or water beneath the deck) with at least one dry end.
        assert!(
            is_bridge_edge(true, true, false, false),
            "land-ended at dst"
        );
        assert!(
            is_bridge_edge(true, false, true, false),
            "land-ended at src"
        );
        assert!(
            is_bridge_edge(true, false, false, true),
            "dry-bank bridge over water"
        );
        // A deck between two water bodies bounds nothing.
        assert!(!is_bridge_edge(true, true, true, true));
        assert!(!is_bridge_edge(true, true, true, false));
        // A flyover or viaduct over dry land is not an edge.
        assert!(
            !is_bridge_edge(true, false, false, false),
            "a flyover over dry land"
        );
    }

    #[test]
    fn hole_assignment_only_touches_boundaries_near_the_edit() {
        // A 4 x 4 grid of separate rings, each with a small island inside.
        let mut f = Fixture::new();
        let mut centres = Vec::new();
        for gy in 0..4 {
            for gx in 0..4 {
                let (x, y) = (gx as f32 * 200.0, gy as f32 * 200.0);
                f.ring(&rect(x, y, x + 180.0, y + 180.0));
                centres.push((x + 90.0, y + 90.0));
            }
        }
        let n_islands = centres.len();
        for (cx, cy) in centres {
            f.ring(&rect(cx - 15.0, cy - 15.0, cx + 15.0, cy + 15.0));
        }
        f.assert_consistent();
        assert_eq!(f.index.outers.len(), 2 * n_islands);
        // Add an unconnected road outside every ring: at most a few boundaries may be re-hosted.
        let a = f.node(850.0, 850.0);
        let b = f.node(790.0, 790.0);
        let (id, edge) = f.new_edge(a, b, &[], 8.0);
        f.edges.insert(id, edge.clone().unwrap());
        let rehosted = f.index.update_counted([(id, edge)].into());
        f.assert_consistent();
        assert!(
            rehosted <= 3,
            "{rehosted} of {} boundaries re-hosted",
            f.index.outers.len()
        );
    }

    #[test]
    fn land_ended_water_bridges_are_graph_edges() {
        let mut environment = Environment::new(1, 1);
        environment.terrain_apply(environment.bounds(), |_| 4.0);
        environment
            .carve_river(&[vec2(256.0, 16.0), vec2(256.0, 496.0)], 48.0, 6.0)
            .unwrap();
        let mut map = Map::empty();
        assert!(map.install_environment(environment));
        let pattern = LanePatternBuilder::default().build();
        let (_, bridge) = map
            .make_connection(
                MapProject::ground(vec3(80.0, 256.0, 4.0)),
                MapProject::ground(vec3(432.0, 256.0, 4.0)),
                None,
                &pattern,
            )
            .unwrap();
        assert!(map.roads()[bridge].elevated_span());
        let index = BlockIndex::rebuild(&map);
        assert!(
            index.edge(bridge).is_some(),
            "a bridge between dry banks bounds blocks"
        );
        for (id, _) in map.roads() {
            assert!(index.edge(id).is_some());
        }
    }

    #[test]
    fn a_dry_bank_bridge_crosses_water_between_its_vertices() {
        let mut environment = Environment::new(1, 1);
        environment.terrain_apply(environment.bounds(), |_| 4.0);
        environment
            .carve_river(&[vec2(256.0, 16.0), vec2(256.0, 496.0)], 32.0, 6.0)
            .unwrap();
        let mut map = Map::empty();
        assert!(map.install_environment(environment));
        let a = map.add_intersection(vec3(180.0, 256.0, 10.0));
        let b = map.add_intersection(vec3(330.0, 256.0, 10.0));
        let pattern = LanePatternBuilder::default().build();
        let road = map
            .connect(a, b, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        let bridge = &map.roads()[road];
        assert!(bridge.elevated_span());
        assert!(map.environment().is_water(vec2(256.0, 256.0)));
        assert!(bridge
            .points()
            .flatten()
            .iter()
            .all(|&p| !map.environment().is_water(p)));
        assert!(BlockIndex::rebuild(&map).edge(road).is_some());
    }

    #[test]
    fn flyovers_over_dry_land_are_not_edges() {
        let mut environment = Environment::new(1, 1);
        environment.terrain_apply(environment.bounds(), |_| 0.5);
        let mut map = Map::empty();
        assert!(map.install_environment(environment));
        // Two junctions 6 m above flat dry terrain: a grade-separated span over land.
        let a = map.add_intersection(vec3(100.0, 100.0, 6.5));
        let b = map.add_intersection(vec3(140.0, 100.0, 6.5));
        let pattern = LanePatternBuilder::default().build();
        let road = map
            .connect(a, b, &pattern, RoadSegmentKind::Straight)
            .unwrap();
        assert!(
            map.roads()[road].elevated_span(),
            "the fixture must be an elevated span"
        );
        let index = BlockIndex::rebuild(&map);
        assert!(
            index.edge(road).is_none(),
            "a flyover over dry land is not a block edge"
        );
    }

    #[test]
    fn chunks_cover_each_block() {
        let (map, _) = grid_map(3, 120.0);
        let index = BlockIndex::rebuild(&map);
        for (key, block) in index.blocks() {
            for p in [block.aabb.ll, block.aabb.ur] {
                let chunk = SubscriberChunkID::new(p);
                assert!(index.blocks_in_chunk(chunk).any(|k| k == key));
            }
        }
    }

    #[test]
    fn take_dirty_faces_reports_every_edit_and_drains() {
        let (mut map, nodes) = grid_map(3, 120.0);
        let mut index = BlockIndex::rebuild(&map);
        // A rebuild journals every face, then the journal drains.
        let all: BTreeSet<BlockKey> = index.blocks().map(|(k, _)| k).collect();
        assert_eq!(index.take_dirty_faces(), all);
        assert!(index.take_dirty_faces().is_empty(), "the journal drains");

        // Remove a middle road: the deleted face and the faces replacing it are reported.
        let before = snapshot(&map);
        let before_keys: BTreeSet<BlockKey> = index.blocks().map(|(k, _)| k).collect();
        let middle = map
            .roads()
            .iter()
            .find(|(_, r)| r.src == nodes[1][0] && r.dst == nodes[1][1])
            .map(|(id, _)| id)
            .unwrap();
        map.remove_road(middle);
        index.refresh(&map, &touched(&before, &map));
        let dirty = index.take_dirty_faces();
        let after_keys: BTreeSet<BlockKey> = index.blocks().map(|(k, _)| k).collect();
        for key in before_keys.difference(&after_keys) {
            assert!(dirty.contains(key), "deleted face {key:?} is reported");
        }
        for key in after_keys.difference(&before_keys) {
            assert!(dirty.contains(key), "new face {key:?} is reported");
        }
        assert!(index.take_dirty_faces().is_empty());
    }

    #[test]
    fn dirty_face_journal_retains_deletions_until_drained() {
        let (mut map, nodes) = grid_map(3, 120.0);
        let mut index = BlockIndex::rebuild(&map);
        index.take_dirty_faces(); // start from a drained journal
        let road_between = |map: &Map, a: IntersectionID, b: IntersectionID| {
            map.roads()
                .iter()
                .find(|(_, r)| (r.src == a && r.dst == b) || (r.src == b && r.dst == a))
                .map(|(id, _)| id)
                .unwrap()
        };

        // First refresh deletes a face; remember one deleted key.
        let before1 = snapshot(&map);
        let faces1: BTreeSet<BlockKey> = index.blocks().map(|(k, _)| k).collect();
        let r1 = road_between(&map, nodes[1][0], nodes[1][1]);
        map.remove_road(r1);
        index.refresh(&map, &touched(&before1, &map));
        let after1: BTreeSet<BlockKey> = index.blocks().map(|(k, _)| k).collect();
        let gone = *faces1
            .difference(&after1)
            .next()
            .expect("a deleted face");

        // Second refresh, still undrained, touching a different road. The consumer has not
        // consumed the journal yet, so the first deletion's key must survive: pruning it would
        // silently lose the invalidation of the deleted face's cached raster (INFILL-2, 0a).
        let before2 = snapshot(&map);
        let r2 = road_between(&map, nodes[0][0], nodes[0][1]);
        map.remove_road(r2);
        index.refresh(&map, &touched(&before2, &map));

        let journal = index.take_dirty_faces();
        assert!(
            journal.contains(&gone),
            "deleted key {gone:?} must be retained until the journal is drained"
        );
        assert!(index.take_dirty_faces().is_empty(), "and drains again");
    }

    #[test]
    fn dirty_journal_overflow_raises_full_invalidation() {
        let (mut map, nodes) = grid_map(3, 120.0);
        let mut index = BlockIndex::rebuild(&map);
        index.take_dirty_faces(); // start from a drained journal
        // Test-only cap: a refresh that journals two or more keys overflows it.
        index.journal_cap = 1;

        let before = snapshot(&map);
        let middle = map
            .roads()
            .iter()
            .find(|(_, r)| r.src == nodes[1][0] && r.dst == nodes[1][1])
            .map(|(id, _)| id)
            .unwrap();
        map.remove_road(middle);
        index.refresh(&map, &touched(&before, &map));

        // The overflowed journal is dropped and replaced by the explicit flag: the consumer
        // rebuilds every block raster instead of acting on a truncated set (INFILL-2, 0a).
        assert!(index.full_invalidation_pending());
        assert!(
            index.take_dirty_faces().is_empty(),
            "an overflowed journal is cleared, not partially reported"
        );
        assert!(index.take_full_invalidation());
        assert!(!index.full_invalidation_pending(), "the flag drains with take");

        // Later edits journal normally again while the consumer keeps draining.
        index.journal_cap = usize::MAX;
        let before = snapshot(&map);
        let r2 = map
            .roads()
            .iter()
            .find(|(_, r)| r.src == nodes[0][0] && r.dst == nodes[0][1])
            .map(|(id, _)| id)
            .unwrap();
        map.remove_road(r2);
        index.refresh(&map, &touched(&before, &map));
        assert!(!index.full_invalidation_pending());
        assert!(!index.take_dirty_faces().is_empty());
    }

    #[test]
    fn take_dirty_faces_reports_both_hole_hosts_of_a_rehost() {
        // Outer ring split into a left face A and a right face B; an island inside A makes a
        // hole. Removing the split road deletes A and re-hosts the island boundary on the
        // merged face M: the old host (A, deleted) and the new host (M) must both be reported.
        let mut f = Fixture::new();
        // Ring through the midpoints so the chord below joins two ring vertices and really splits.
        let p = [
            f.node(0.0, 0.0),
            f.node(200.0, 0.0),
            f.node(400.0, 0.0),
            f.node(400.0, 400.0),
            f.node(200.0, 400.0),
            f.node(0.0, 400.0),
        ];
        for i in 0..6 {
            f.road(p[i], p[(i + 1) % 6]);
        }
        f.road(p[1], p[4]); // the chord mid-south to mid-north: splits into A (left) and B (right)
        let _island = f.ring(&rect(50.0, 150.0, 150.0, 250.0)); // a hole inside A
        assert_eq!(f.index.len(), 3, "A, B and the island's own face");
        let key_of = |index: &BlockIndex, at: Vec2| {
            index
                .blocks()
                .find(|(_, b)| b.curb.contains(at))
                .map(|(k, _)| k)
                .unwrap()
        };
        let a_key = key_of(&f.index, vec2(100.0, 350.0)); // left of the chord, above the island
        assert_eq!(
            f.index.get(a_key).unwrap().holes.len(),
            1,
            "A hosts the island"
        );
        f.assert_consistent();

        // Remove the chord: A and B merge into M, which re-hosts the island boundary.
        let chord_id = f
            .edges
            .iter()
            .find(|(_, e)| (e.src == p[1] && e.dst == p[4]) || (e.src == p[4] && e.dst == p[1]))
            .map(|(id, _)| *id)
            .unwrap();
        f.remove(chord_id);
        assert_eq!(f.index.len(), 2, "A and B merged; the island face remains");
        let m_key = key_of(&f.index, vec2(300.0, 200.0)); // inside B, away from the island
        assert_eq!(
            f.index.get(m_key).unwrap().holes.len(),
            1,
            "M hosts the island"
        );
        f.assert_consistent();

        let dirty = f.index.take_dirty_faces();
        assert!(dirty.contains(&a_key), "the old host A must be reported");
        assert!(dirty.contains(&m_key), "the new host M must be reported");
    }

    #[test]
    fn dirty_faces_cover_every_face_an_edit_changes() {
        let (mut map, nodes) = grid_map(3, 120.0);
        let mut index = BlockIndex::rebuild(&map);
        index.take_dirty_faces(); // start from a drained journal
        let pattern = LanePatternBuilder::new().build();
        let faces = |index: &BlockIndex| -> BTreeMap<BlockKey, Block> {
            index.blocks().map(|(k, b)| (k, b.clone())).collect()
        };

        // Remove a middle road: two blocks merge and one face disappears.
        let before = snapshot(&map);
        let before_faces = faces(&index);
        let middle = map
            .roads()
            .iter()
            .find(|(_, r)| r.src == nodes[1][0] && r.dst == nodes[1][1])
            .map(|(id, _)| id)
            .unwrap();
        map.remove_road(middle);
        index.refresh(&map, &touched(&before, &map));
        let journal = index.take_dirty_faces();
        let after_faces = faces(&index);
        for (key, after) in &after_faces {
            if before_faces.get(key) != Some(after) {
                assert!(
                    journal.contains(key),
                    "changed face {key:?} is not journalled"
                );
            }
        }
        for key in before_faces
            .keys()
            .filter(|k| !after_faces.contains_key(*k))
        {
            assert!(
                journal.contains(key),
                "deleted face {key:?} is not journalled"
            );
        }
        assert_eq!(
            index,
            BlockIndex::rebuild(&map),
            "the incremental state still matches"
        );

        // Add a diagonal: a block splits and new faces appear.
        let before = snapshot(&map);
        let before_faces = faces(&index);
        map.connect(
            nodes[0][0],
            nodes[1][1],
            &pattern,
            RoadSegmentKind::Straight,
        )
        .unwrap();
        index.refresh(&map, &touched(&before, &map));
        let journal = index.take_dirty_faces();
        let after_faces = faces(&index);
        let mut appeared = 0;
        for (key, after) in &after_faces {
            if before_faces.get(key) != Some(after) {
                assert!(
                    journal.contains(key),
                    "changed face {key:?} is not journalled"
                );
                if !before_faces.contains_key(key) {
                    appeared += 1;
                }
            }
        }
        assert!(appeared > 0, "the split must create new faces");
        assert_eq!(index, BlockIndex::rebuild(&map));
    }
}
