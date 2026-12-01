#![allow(clippy::ptr_arg)]

use crate::{vec2, vec2d, Rayd, Segmentd, Vec2, Vec2d, Vec3};
use ordered_float::OrderedFloat;
use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

/// The wavefront trace below is only wanted when debugging a single polygon
/// (`SKELETON_TRACE=1`); captured test output would otherwise dwarf the skeleton's own heap.
#[cfg(test)]
macro_rules! println {
    ($($arg:tt)*) => {
        if std::env::var_os("SKELETON_TRACE").is_some() {
            std::println!($($arg)*)
        }
    };
}

type FastMap<K, V> = fnv::FnvHashMap<K, V>;
type FastSet<V> = fnv::FnvHashSet<V>;

const EPSILON: f64 = 0.00001;

/// Coordinates beyond this (or non-finite ones) are rejected up front.
const MAX_COORD: f64 = 1e7;
/// A straight skeleton of `n` vertices needs about `n` edge events and at most `n` split events
/// (two new vertices each). The event and vertex caps leave room for obsolete events.
const EVENTS_PER_VERTEX: usize = 64;
const VERTICES_PER_VERTEX: usize = 16;
// Cap repeated scans of original edges and wavefront rings, including event setup.
const CHECKS_PER_VERTEX: usize = 256;
const BUDGET_SLACK: usize = 256;

/// Why [`try_skeleton`] gave up on a polygon.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SkeletonError {
    /// Fewer than three distinct corners, or a non-finite / absurdly large coordinate.
    InvalidInput,
    /// The event loop ran past its bound without emptying the wavefront.
    EventBudget,
    /// The wavefront grew past its vertex bound.
    VertexBudget,
    /// Scheduling events or scanning the wavefront exceeded the work budget.
    WorkBudget,
    /// The wavefront had invalid links, or its rings could not finish collapsing.
    CorruptWavefront,
}

/// Work done by one skeleton run, for tests.
#[derive(Copy, Clone, Debug, Default)]
struct Stats {
    events: usize,
    vertices: usize,
    checks: usize,
}

struct Work<'a> {
    stats: &'a mut Stats,
    max_checks: usize,
    max_vertices: usize,
}

impl Work<'_> {
    fn charge(&mut self, checks: usize) -> Result<(), SkeletonError> {
        if checks > self.max_checks - self.stats.checks {
            return Err(SkeletonError::WorkBudget);
        }
        self.stats.checks += checks;
        Ok(())
    }

    fn add_vertices(&mut self, count: usize) -> Result<(), SkeletonError> {
        if count > self.max_vertices - self.stats.vertices {
            return Err(SkeletonError::VertexBudget);
        }
        self.stats.vertices += count;
        Ok(())
    }
}

pub fn window<T>(lst: &[T]) -> impl Iterator<Item = (&T, &T, &T)> {
    let prevs = lst.iter().cycle().skip(lst.len().saturating_sub(1));
    let items = lst.iter();
    let nexts = lst.iter().cycle().skip(1);
    prevs.zip(items).zip(nexts).map(|((a, b), c)| (a, b, c))
}

fn approx_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < f64::EPSILON || ((a - b).abs() <= f64::max(a.abs(), b.abs()) * 0.001)
}

fn approx_equal_vec(a: Vec2d, b: Vec2d) -> bool {
    approx_equal(a.x, b.x) && approx_equal(a.y, b.y)
}

fn normalize_contour(contour: impl DoubleEndedIterator<Item = Vec2d> + Sized) -> Vec<Vec2d> {
    window(&contour.rev().collect::<Vec<_>>())
        .filter(|&(&prev, &point, &next)| {
            !approx_equal_vec(point, next)
                && !approx_equal_vec((point - prev).normalize(), (next - point).normalize())
        })
        .map(|(_, p, _)| *p)
        .collect()
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct VertexID(pub usize);

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct LavID(pub usize);

type Vertices = Vec<LAVertex>;
type Lavs = Vec<LAV>;

#[derive(Debug)]
struct SplitEvent {
    distance: f64,
    intersection_point: Vec2d,
    vertex: VertexID,
    opposite_edge: Segmentd,
}

impl SplitEvent {
    pub fn new(
        distance: f64,
        intersection_point: Vec2d,
        vertex: VertexID,
        opposite_edge: Segmentd,
    ) -> Self {
        SplitEvent {
            distance,
            intersection_point,
            vertex,
            opposite_edge,
        }
    }
}

#[derive(Debug)]
struct EdgeEvent {
    distance: f64,
    intersection_point: Vec2d,
    vertex_a: VertexID,
    vertex_b: VertexID,
}

impl EdgeEvent {
    pub fn new(
        distance: f64,
        intersection_point: Vec2d,
        vertex_a: VertexID,
        vertex_b: VertexID,
    ) -> Self {
        EdgeEvent {
            distance,
            intersection_point,
            vertex_a,
            vertex_b,
        }
    }
}

#[derive(Debug)]
enum Event {
    Split(SplitEvent),
    Edge(EdgeEvent),
}

impl Event {
    fn distance(&self) -> f64 {
        match self {
            Event::Split(s) => s.distance,
            Event::Edge(e) => e.distance,
        }
    }

    fn intersection_point(&self) -> Vec2d {
        match self {
            Event::Split(s) => s.intersection_point,
            Event::Edge(e) => e.intersection_point,
        }
    }
}

impl PartialEq for Event {
    fn eq(&self, other: &Self) -> bool {
        self.distance() == other.distance()
    }
}

impl Eq for Event {}

impl PartialOrd for Event {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Event {
    fn cmp(&self, other: &Self) -> Ordering {
        self.distance()
            .partial_cmp(&other.distance())
            .unwrap_or(Ordering::Equal)
    }
}

#[derive(Debug)]
struct OriginalEdge {
    edge: Segmentd,
    bisector_left: Rayd,
    bisector_right: Rayd,
}

impl OriginalEdge {
    pub fn new(edge: Segmentd, bisector_left: Rayd, bisector_right: Rayd) -> Self {
        OriginalEdge {
            edge,
            bisector_left,
            bisector_right,
        }
    }
}

#[derive(Debug)]
pub struct Subtree {
    pub source: Vec2,
    pub height: f32,
    pub sinks: Vec<Vec2>,
}

impl Subtree {
    pub fn new(source: Vec2d, height: f64, sinks: Vec<Vec2d>) -> Self {
        Subtree {
            source: vec2(source.x as f32, source.y as f32),
            height: height as f32,
            sinks: sinks
                .into_iter()
                .map(|v| vec2(v.x as f32, v.y as f32))
                .collect(),
        }
    }
}

#[derive(Clone)]
struct LAVertex {
    pub(crate) id: VertexID,
    pub(crate) point: Vec2d,
    pub(crate) edge_left: Segmentd,
    pub(crate) edge_right: Segmentd,
    pub(crate) prev: Option<VertexID>,
    pub(crate) next: Option<VertexID>,
    pub(crate) lav: Option<LavID>,
    pub(crate) valid: bool,
    pub(crate) is_reflex: bool,
    pub(crate) bisector: Rayd,
}

impl LAVertex {
    #[allow(clippy::let_and_return)]
    fn next_event(
        &self,
        slav: &SLAV,
        vs: &Vertices,
        work: &mut Work<'_>,
    ) -> Result<Option<Event>, SkeletonError> {
        let (prev, next) = self.links(vs)?;
        let mut events = vec![];
        if self.is_reflex {
            work.charge(slav.original_edges.len())?;
            // a reflex vertex may generate a split event
            // split events happen when a vertex hits an opposite edge, splitting the polygon in two.
            #[cfg(test)]
            {
                println!("looking for split candidates for vertex {:?}", self.point);
                println!("edge_left {:?}", self.edge_left);
                println!("edge_right {:?}", self.edge_right);
            }

            for edge in &slav.original_edges {
                if edge.edge == self.edge_left || edge.edge == self.edge_right {
                    continue;
                }
                #[cfg(test)]
                println!("\t considering EDGE {:?}", edge.edge);

                // a potential b is at the intersection of between our own bisector and the bisector of the
                // angle between the tested edge and any one of our own edges.
                // we choose the "less parallel" edge (in order to exclude a potentially parallel edge)

                let left_dot = self
                    .edge_left
                    .vec()
                    .normalize()
                    .dot(edge.edge.vec().normalize())
                    .abs();
                let right_dot = self
                    .edge_right
                    .vec()
                    .normalize()
                    .dot(edge.edge.vec().normalize())
                    .abs();
                let self_edge = if left_dot < right_dot {
                    self.edge_left
                } else {
                    self.edge_right
                };

                // println!("\t\t trying {:?} against {:?}", self_edge, &edge.edge);

                if let Some(i) = self_edge.as_line().intersection_point(&edge.edge.as_line()) {
                    if approx_equal_vec(i, self.point) {
                        continue;
                    }
                    #[cfg(test)]
                    println!("\t\t found intersection {:?}", i);

                    let lin_vec = (self.point - i).normalize();
                    let mut ed_vec = edge.edge.vec().normalize();
                    if lin_vec.dot(ed_vec) < 0.0 {
                        ed_vec = -ed_vec;
                    }

                    let bisect_vec = ed_vec + lin_vec;
                    if approx_equal_vec(bisect_vec, Vec2d::ZERO) {
                        continue;
                    }
                    let bisector = Rayd::new(i, bisect_vec);
                    let Some(b) = bisector.intersection_point(&self.bisector) else {
                        #[cfg(test)]
                        println!("\t\t no bisec");
                        continue;
                    };

                    let left = edge
                        .bisector_left
                        .dir
                        .normalize()
                        .cross((b - edge.bisector_left.from).normalize())
                        > -EPSILON;
                    let right = edge
                        .bisector_right
                        .dir
                        .normalize()
                        .cross((b - edge.bisector_right.from).normalize())
                        < EPSILON;
                    let b_edge = edge
                        .edge
                        .vec()
                        .normalize()
                        .cross((b - edge.edge.src).normalize())
                        < EPSILON;

                    if !(left && right && b_edge) {
                        #[cfg(test)]
                        println!(
                            "\t\tDiscarded candidate {:?} ({}-{}-{})",
                            b, left, right, b_edge
                        );
                        continue;
                    }

                    #[cfg(test)]
                    println!("\t\tFound valid candidate {:?}", b);
                    events.push(Event::Split(SplitEvent::new(
                        edge.edge.as_line().project(b).distance(b),
                        b,
                        self.id,
                        edge.edge,
                    )));
                }
            }
        }

        let i_prev = self.bisector.intersection_point(&prev.bisector);
        let i_next = self.bisector.intersection_point(&next.bisector);

        if let Some(i_prev) = i_prev {
            events.push(Event::Edge(EdgeEvent::new(
                self.edge_left.as_line().project(i_prev).distance(i_prev),
                i_prev,
                prev.id,
                self.id,
            )));
        }

        if let Some(i_next) = i_next {
            events.push(Event::Edge(EdgeEvent::new(
                self.edge_right.as_line().project(i_next).distance(i_next),
                i_next,
                self.id,
                next.id,
            )));
        }

        if events.is_empty() {
            return Ok(None);
        }

        #[cfg(test)]
        println!(
            "choosing events between ({:?}-{:?}-{:?})",
            prev.bisector, self.bisector, next.bisector
        );

        let mut min_ev = None;
        let mut min_v: f64 = f64::INFINITY;
        for ev in events {
            #[cfg(test)]
            println!("    {:?}", &ev);
            let d = self.point.distance2(ev.intersection_point());
            if d < min_v {
                min_v = d;
                min_ev = Some(ev);
            }
        }
        #[cfg(test)]
        if let Some(ref e) = min_ev {
            println!("Generated new event for {:?}: {:?}", self.id, e)
        }
        Ok(min_ev)
    }

    fn links<'a>(&self, vs: &'a Vertices) -> Result<(&'a Self, &'a Self), SkeletonError> {
        let prev = self.prev.and_then(|id| vs.get(id.0));
        let next = self.next.and_then(|id| vs.get(id.0));
        let (Some(prev), Some(next)) = (prev, next) else {
            return Err(SkeletonError::CorruptWavefront);
        };
        if !self.valid
            || !prev.valid
            || !next.valid
            || prev.next != Some(self.id)
            || next.prev != Some(self.id)
        {
            return Err(SkeletonError::CorruptWavefront);
        }
        Ok((prev, next))
    }

    fn invalidate(&mut self) {
        #[cfg(test)]
        println!("invalidating {:?}", self.point);
        self.valid = false;
        self.lav = None;
    }
}

impl LAVertex {
    pub fn new(
        id: VertexID,
        point: Vec2d,
        edge_left: Segmentd,
        edge_right: Segmentd,
        direction_vectors: Option<(Vec2d, Vec2d)>,
    ) -> Self {
        let creator_vectors = (-edge_left.vec().normalize(), edge_right.vec().normalize());
        let direction_vectors = if let Some(v) = direction_vectors {
            v
        } else {
            creator_vectors
        };

        let is_reflex = direction_vectors.0.cross(direction_vectors.1) < 0.0;
        let bisector = Rayd {
            from: point,
            dir: (creator_vectors.0 + creator_vectors.1) * if is_reflex { -1.0 } else { 1.0 },
        };
        #[cfg(test)]
        println!(
            "created vertex ({}) {:?} {:?} {:?} {:?} {:?}",
            if is_reflex { "reflex" } else { "convex" },
            id,
            point,
            bisector,
            edge_left,
            edge_right,
        );

        LAVertex {
            id,
            point,
            edge_left,
            edge_right,
            prev: None,
            next: None,
            lav: None,
            valid: true,
            is_reflex,
            bisector,
        }
    }
}

#[allow(clippy::upper_case_acronyms)]
struct SLAV {
    lavs: Vec<LavID>,
    original_edges: Vec<OriginalEdge>,
}

impl SLAV {
    pub fn handle_edge_event(
        &mut self,
        vs: &mut Vertices,
        lavs: &mut Lavs,
        event: EdgeEvent,
        work: &mut Work<'_>,
    ) -> Result<(Subtree, Vec<Event>), SkeletonError> {
        let mut sinks = vec![];
        let mut events = vec![];

        let va = &vs[event.vertex_a.0];
        let vb = &vs[event.vertex_b.0];
        let vap = va.point;
        let vbp = vb.point;

        let lav_id = va.lav.ok_or(SkeletonError::CorruptWavefront)?;
        let lav = lavs
            .get_mut(lav_id.0)
            .ok_or(SkeletonError::CorruptWavefront)?;
        let (prev, _) = va.links(vs)?;
        let (_, next) = vb.links(vs)?;
        if prev.lav != Some(lav_id) || next.lav != Some(lav_id) {
            return Err(SkeletonError::CorruptWavefront);
        }

        if prev.id == next.id {
            #[cfg(test)]
            println!(
                "{} Peak event at intersection {:?} from <{:?},{:?},{:?}> in {:?}",
                event.distance,
                event.intersection_point,
                event.vertex_a,
                event.vertex_b,
                va.prev,
                lav.id
            );
            let ring = lav.keys(vs)?;
            self.remove_lav(lav.id)?;
            for vertex in ring {
                let vertex = &mut vs[vertex.0];
                sinks.push(vertex.point);
                vertex.invalidate();
            }
        } else {
            #[cfg(test)]
            println!(
                "{} Edge event at intersection {:?} from <{:?},{:?}> in {:?}",
                event.distance, event.intersection_point, event.vertex_a, event.vertex_b, lav.id
            );

            if lav.len <= 3 {
                return Err(SkeletonError::CorruptWavefront);
            }
            work.add_vertices(1)?;
            let new_vertex = lav.unify(
                vs,
                event.vertex_a,
                event.vertex_b,
                prev.id,
                next.id,
                event.intersection_point,
            );
            sinks.push(vap);
            sinks.push(vbp);
            if let Some(next_event) = vs[new_vertex.0].next_event(self, vs, work)? {
                events.push(next_event);
            }
        }

        Ok((
            Subtree::new(event.intersection_point, event.distance, sinks),
            events,
        ))
    }

    pub fn handle_split_event(
        &mut self,
        vs: &mut Vertices,
        lavs: &mut Lavs,
        event: SplitEvent,
        work: &mut Work<'_>,
    ) -> Result<(Option<Subtree>, Vec<Event>), SkeletonError> {
        let v = vs[event.vertex.0].clone();
        let v_lav = v.lav.ok_or(SkeletonError::CorruptWavefront)?;
        let (prev, next) = v.links(vs)?;
        if prev.lav != Some(v_lav) || next.lav != Some(v_lav) {
            return Err(SkeletonError::CorruptWavefront);
        }
        let (prev, next) = (prev.id, next.id);
        #[cfg(test)]
        println!(
            "{} Split event at intersection {:?} from vertex {:?}, for edge {:?} in {:?}",
            event.distance, event.intersection_point, event.vertex, event.opposite_edge, v.lav,
        );

        let mut sinks = vec![v.point];
        let mut holder = None;

        let norm = event.opposite_edge.vec().normalize();

        // An edge cut by earlier splits can be held by vertices of several lavs: the first valid
        // holder wins.
        'search: for &l in &self.lavs {
            let lav = &lavs[l.0];
            work.charge(lav.len)?;
            for id in lav.keys(vs)? {
                let candidate = &vs[id.0];
                #[cfg(test)]
                println!("{:?} in {:?}", candidate.id, candidate.lav);

                let (x, y) = if approx_equal_vec(norm, candidate.edge_left.vec().normalize())
                    && approx_equal_vec(event.opposite_edge.src, candidate.edge_left.src)
                {
                    (Some(id), candidate.prev)
                } else if approx_equal_vec(norm, candidate.edge_right.vec().normalize())
                    && approx_equal_vec(event.opposite_edge.src, candidate.edge_right.src)
                {
                    (candidate.next, Some(id))
                } else {
                    continue;
                };
                let (Some(x), Some(y)) = (x, y) else {
                    return Err(SkeletonError::CorruptWavefront);
                };
                if x == v.id || y == v.id {
                    continue;
                }

                let xx = &vs[x.0];
                let yy = &vs[y.0];
                let left = yy
                    .bisector
                    .dir
                    .normalize()
                    .cross((event.intersection_point - yy.point).normalize())
                    >= -EPSILON;
                let right = xx
                    .bisector
                    .dir
                    .normalize()
                    .cross((event.intersection_point - xx.point).normalize())
                    <= EPSILON;

                #[cfg(test)]
                println!(
                    "Vertex {:?} holds edge as {} edge ({}, {})",
                    id,
                    if x == id { "left" } else { "right" },
                    left,
                    right
                );

                if left && right {
                    holder = Some((x, y, l));
                    break 'search;
                }
            }
        }

        let Some((x, y, edge_lav)) = holder else {
            #[cfg(test)]
            println!(
                "Failed split event {:?} (equivalent edge event is expected to follow)",
                event
            );
            return Ok((None, vec![]));
        };
        let joined = v_lav != edge_lav;
        let mut new_len = lavs[v_lav.0].len + 1;
        if joined {
            new_len += lavs[edge_lav.0].len;
        }
        work.charge(new_len)?;
        work.add_vertices(2)?;

        let v1 = VertexID(vs.len());
        vs.push(LAVertex::new(
            v1,
            event.intersection_point,
            v.edge_left,
            event.opposite_edge,
            None,
        ));

        vs[v1.0].prev = Some(prev);
        vs[v1.0].next = Some(x);
        vs[prev.0].next = Some(v1);
        vs[x.0].prev = Some(v1);

        let v2 = VertexID(vs.len());
        vs.push(LAVertex::new(
            v2,
            event.intersection_point,
            event.opposite_edge,
            v.edge_right,
            None,
        ));

        vs[v2.0].prev = Some(y);
        vs[v2.0].next = Some(next);
        vs[next.0].prev = Some(v2);
        vs[y.0].next = Some(v2);

        #[cfg(test)]
        println!("v1:{:?} v2:{:?}", vs[v1.0].point, vs[v2.0].point);

        let first = LAV::walk(vs, v1, new_len)?;
        let second = if joined {
            if first.len() != new_len || !first.contains(&v2) {
                return Err(SkeletonError::CorruptWavefront);
            }
            None
        } else {
            if first.contains(&v2) {
                return Err(SkeletonError::CorruptWavefront);
            }
            let remaining = new_len - first.len();
            let ring = LAV::walk(vs, v2, remaining)?;
            if ring.len() != remaining {
                return Err(SkeletonError::CorruptWavefront);
            }
            Some(ring)
        };

        self.remove_lav(v_lav)?;
        if joined {
            self.remove_lav(edge_lav)?;
        }
        vs[event.vertex.0].invalidate();

        let mut vertices = vec![];
        for ring in std::iter::once(first).chain(second) {
            let [head, next, rest @ ..] = ring.as_slice() else {
                return Err(SkeletonError::CorruptWavefront);
            };
            if rest.is_empty() {
                sinks.push(vs[next.0].point);
                for id in ring {
                    vs[id.0].invalidate();
                }
            } else {
                self.lavs.push(LAV::from_ring(lavs, vs, *head, &ring));
                vertices.push(*head);
            }
        }

        let mut events = vec![];
        for vertex in vertices {
            events.extend(vs[vertex.0].next_event(self, vs, work)?);
        }

        Ok((
            Some(Subtree::new(
                event.intersection_point,
                event.distance,
                sinks,
            )),
            events,
        ))
    }

    fn remove_lav(&mut self, id: LavID) -> Result<(), SkeletonError> {
        let index = self
            .lavs
            .iter()
            .position(|&x| x == id)
            .ok_or(SkeletonError::CorruptWavefront)?;
        self.lavs.remove(index);
        Ok(())
    }
}

impl SLAV {
    fn new(
        vs: &mut Vertices,
        lavs: &mut Lavs,
        polygon: &[Vec2],
        holes: &[&[Vec2]],
    ) -> Result<Self, SkeletonError> {
        let rings = std::iter::once(polygon).chain(holes.iter().copied());
        let mut active = Vec::new();
        for ring in rings {
            let contour = normalize_contour(ring.iter().map(|v| vec2d(v.x as f64, v.y as f64)));
            if contour.len() < 3 {
                return Err(SkeletonError::InvalidInput);
            }
            active.push(LAV::from_polygon(lavs, vs, &contour));
        }

        let mut original_edges = Vec::with_capacity(vs.len());
        for vertex in vs.iter() {
            let (prev, _) = vertex.links(vs)?;
            original_edges.push(OriginalEdge::new(
                vertex.edge_left,
                prev.bisector,
                vertex.bisector,
            ));
        }

        Ok(SLAV {
            lavs: active,
            original_edges,
        })
    }
}

#[allow(clippy::upper_case_acronyms)]
struct LAV {
    id: LavID,
    head: VertexID,
    len: usize,
}

impl LAV {
    fn walk(vs: &Vertices, head: VertexID, limit: usize) -> Result<Vec<VertexID>, SkeletonError> {
        let mut ring = Vec::new();
        let mut cursor = head;
        for _ in 0..limit {
            let vertex = vs.get(cursor.0).ok_or(SkeletonError::CorruptWavefront)?;
            let (_, next) = vertex.links(vs)?;
            ring.push(cursor);
            cursor = next.id;
            if cursor == head {
                return Ok(ring);
            }
        }
        Err(SkeletonError::CorruptWavefront)
    }

    fn keys(&self, vs: &Vertices) -> Result<Vec<VertexID>, SkeletonError> {
        let ring = Self::walk(vs, self.head, self.len)?;
        if ring.len() != self.len || ring.iter().any(|id| vs[id.0].lav != Some(self.id)) {
            return Err(SkeletonError::CorruptWavefront);
        }
        Ok(ring)
    }

    fn from_polygon(lavs: &mut Lavs, vs: &mut Vertices, polygon: &[Vec2d]) -> LavID {
        let id = LavID(lavs.len());
        let len = polygon.len();
        let start = vs.len();
        for (i, (&prev, &point, &next)) in window(polygon).enumerate() {
            let mut vertex = LAVertex::new(
                VertexID(start + i),
                point,
                Segmentd::new(prev, point),
                Segmentd::new(point, next),
                None,
            );
            vertex.prev = Some(VertexID(start + (i + len - 1) % len));
            vertex.next = Some(VertexID(start + (i + 1) % len));
            vertex.lav = Some(id);
            vs.push(vertex);
        }
        lavs.push(LAV {
            id,
            head: VertexID(start),
            len,
        });
        id
    }

    fn from_ring(lavs: &mut Lavs, vs: &mut Vertices, head: VertexID, ring: &[VertexID]) -> LavID {
        let id = LavID(lavs.len());
        for vertex in ring {
            vs[vertex.0].lav = Some(id);
        }
        lavs.push(LAV {
            id,
            head,
            len: ring.len(),
        });
        id
    }

    fn unify(
        &mut self,
        vs: &mut Vertices,
        vertex_a: VertexID,
        vertex_b: VertexID,
        prev: VertexID,
        next: VertexID,
        point: Vec2d,
    ) -> VertexID {
        let va = &vs[vertex_a.0];
        let vb = &vs[vertex_b.0];

        let replacement = VertexID(vs.len());
        let mut vertex = LAVertex::new(
            replacement,
            point,
            va.edge_left,
            vb.edge_right,
            Some((vb.bisector.dir.normalize(), va.bisector.dir.normalize())),
        );
        vertex.lav = Some(self.id);
        vertex.prev = Some(prev);
        vertex.next = Some(next);
        vs.push(vertex);

        if self.head == vertex_a || self.head == vertex_b {
            self.head = replacement;
        }
        vs[prev.0].next = Some(replacement);
        vs[next.0].prev = Some(replacement);

        vs[vertex_a.0].invalidate();
        vs[vertex_b.0].invalidate();

        self.len -= 1;

        replacement
    }
}

/// In highly symmetrical shapes with reflex vertices multiple sources may share the same
/// location. This function merges those sources.
fn merge_sources(skeleton: &mut Vec<Subtree>) {
    let mut sources: FastMap<Vec2, usize> = FastMap::default();
    let mut to_remove = vec![];
    let mut to_add = vec![];
    for (i, p) in skeleton.iter().enumerate() {
        if let Some(&source_index) = sources.get(&p.source) {
            for &sink in &p.sinks {
                if !skeleton[source_index].sinks.contains(&sink) {
                    to_add.push((source_index, sink));
                }
            }
            to_remove.push(i);
        } else {
            sources.insert(p.source, i);
        }
    }
    for (i, sink) in to_add {
        skeleton[i].sinks.push(sink);
    }
    for i in to_remove.into_iter().rev() {
        skeleton.swap_remove(i);
    }
}

/// Compute the straight skeleton of a polygon.
///
/// The polygon should be given as a list of vertices in counter-clockwise order.
///
/// Please note that the y-axis goes upwards, so specify your ordering accordingly.
///
/// Returns the straight skeleton as a list of "subtrees", which are in the form of (source, height, sinks),
/// where source is the highest points, height is its height, and sinks are the point connected to the source.
///
/// Returns an empty skeleton when [`try_skeleton`] gives up.
pub fn skeleton(polygon: &[Vec2], holes: &[&[Vec2]]) -> Vec<Subtree> {
    try_skeleton(polygon, holes).unwrap_or_default()
}

/// Like [`skeleton`], but reports failure instead of an empty skeleton.
///
/// Runs in bounded time and memory for any input: degenerate or self-intersecting polygons that
/// would send the wavefront into a loop come back as an error.
pub fn try_skeleton(polygon: &[Vec2], holes: &[&[Vec2]]) -> Result<Vec<Subtree>, SkeletonError> {
    run(polygon, holes, &mut Stats::default())
}

fn run(
    polygon: &[Vec2],
    holes: &[&[Vec2]],
    stats: &mut Stats,
) -> Result<Vec<Subtree>, SkeletonError> {
    #[cfg(test)]
    println!("beginning skeleton {:?}", polygon);

    let valid = |ring: &[Vec2]| {
        ring.iter().all(|v| {
            v.x.is_finite()
                && v.y.is_finite()
                && v.x.abs() < MAX_COORD as f32
                && v.y.abs() < MAX_COORD as f32
        })
    };
    if std::iter::once(polygon)
        .chain(holes.iter().copied())
        .any(|ring| ring.len() < 3 || !valid(ring))
    {
        return Err(SkeletonError::InvalidInput);
    }

    let mut vs = vec![];
    let mut lavs = vec![];
    let mut output = vec![];
    let mut queue = BinaryHeap::new();

    let mut slav = SLAV::new(&mut vs, &mut lavs, polygon, holes)?;
    let n = vs.len();
    let max_events = EVENTS_PER_VERTEX * n + BUDGET_SLACK;
    stats.vertices = n;
    let mut work = Work {
        stats,
        max_checks: CHECKS_PER_VERTEX * n + BUDGET_SLACK,
        max_vertices: VERTICES_PER_VERTEX * n + BUDGET_SLACK,
    };

    for vertex in &vs {
        if let Some(ev) = vertex.next_event(&slav, &vs, &mut work)? {
            queue.push(Reverse(ev));
        }
    }

    while !slav.lavs.is_empty() {
        if work.stats.events == max_events {
            return Err(SkeletonError::EventBudget);
        }
        let Reverse(event) = queue.pop().ok_or(SkeletonError::CorruptWavefront)?;
        work.stats.events += 1;
        #[cfg(test)]
        {
            println!("---- round {}", work.stats.events);
            println!(
                "queue is {:?}",
                queue
                    .iter()
                    .map(|Reverse(x)| {
                        (
                            x.distance(),
                            if matches!(x, Event::Edge(_)) {
                                "edge"
                            } else {
                                "split"
                            },
                        )
                    })
                    .collect::<Vec<_>>()
            );
        }

        #[cfg(test)]
        println!("managing event {:?}", event);
        let (arc, events) = match event {
            Event::Edge(e) => {
                let a = &vs[e.vertex_a.0];
                let b = &vs[e.vertex_b.0];
                // A split can leave both endpoints live after separating them.
                if !a.valid
                    || !b.valid
                    || a.lav != b.lav
                    || a.next != Some(b.id)
                    || b.prev != Some(a.id)
                {
                    #[cfg(test)]
                    println!("{} Discarded outdated event {:?}", e.distance, e);
                    continue;
                }
                let (arc, events) = slav.handle_edge_event(&mut vs, &mut lavs, e, &mut work)?;
                (Some(arc), events)
            }
            Event::Split(s) => {
                if !vs[s.vertex.0].valid {
                    #[cfg(test)]
                    println!("{} Discarded outdated event {:?}", s.distance, s);
                    continue;
                }
                slav.handle_split_event(&mut vs, &mut lavs, s, &mut work)?
            }
        };

        queue.extend(events.into_iter().map(Reverse));
        output.extend(arc.into_iter());
    }

    merge_sources(&mut output);

    let finite = |v: Vec2| v.x.is_finite() && v.y.is_finite();
    if !output
        .iter()
        .all(|t| t.height.is_finite() && finite(t.source) && t.sinks.iter().all(|&v| finite(v)))
    {
        return Err(SkeletonError::CorruptWavefront);
    }

    Ok(output)
}

pub fn faces_from_skeleton(
    poly: &[Vec2],
    skeleton: &[Subtree],
    merge_triangles: bool,
) -> Option<(Vec<Vec<Vec3>>, Vec<Vec3>)> {
    let poly = normalize_contour(poly.iter().map(|v| vec2d(v.x as f64, v.y as f64)));
    let mut graph: FastMap<Vec2, Vec<_>> = FastMap::default();
    let mut heights: FastMap<Vec2, f32> = FastMap::default();

    for (&prev, &p, _) in window(&poly) {
        let p = vec2(p.x as f32, p.y as f32);
        let prev = vec2(prev.x as f32, prev.y as f32);
        graph.entry(p).or_default().push(prev);
        graph.entry(prev).or_default().push(p);
        heights.insert(p, 0.0);
    }

    for tree in skeleton {
        if tree.source.mag2() > 1e10 {
            return None;
        }
        heights.insert(tree.source, tree.height);
        for &v in &tree.sinks {
            if v == tree.source {
                continue;
            }
            if v.mag2() > 1e10 {
                return None;
            }
            graph.entry(tree.source).or_default().push(v);
            graph.entry(v).or_default().push(tree.source);
        }
    }

    if merge_triangles {
        let mut triangles = vec![];
        for (_, cur, next) in window(&poly) {
            let cur = &vec2(cur.x as f32, cur.y as f32);
            let next = &vec2(next.x as f32, next.y as f32);

            let top = *graph.get(cur)?.last()?;
            let top_next = *graph.get(next)?.last()?;

            if top == top_next {
                triangles.push((top, *cur, *next));
            }
        }

        for (top, cur, next) in triangles {
            let new_pos = (cur + next) * 0.5;

            graph.get_mut(&cur)?.retain(|&x| x != next);
            graph.get_mut(&next)?.retain(|&x| x != cur);

            let neighs = graph.remove(&top)?;

            for nei in &neighs {
                for p in graph.get_mut(nei)? {
                    if *p == top {
                        *p = new_pos;
                    }
                }
            }

            graph.insert(new_pos, neighs);
            heights.insert(new_pos, *heights.get(&top)?);
        }
    }

    // Keep the original angular tie order and FNV walk for overlapping ridges.
    // Changing the starting edge of a walk can change how it splits at revisited vertices.
    #[allow(clippy::iter_over_hash_type)]
    for (&r, l) in &mut graph {
        l.sort_unstable_by_key(|&p| OrderedFloat((r - p).angle(Vec2::X)));
        if l.len() <= 1 {
            return None;
        }
    }

    let mut faces = vec![];
    let mut visited = FastSet::default();

    fn explore(
        graph: &FastMap<Vec2, Vec<Vec2>>,
        visited: &mut FastSet<(Vec2, Vec2)>,
        heights: &FastMap<Vec2, f32>,
        start: Vec2,
        mut next: Vec2,
    ) -> Option<Vec<Vec3>> {
        let mut face = vec![start.z(*heights.get(&start)?)];
        let mut cur = start;
        while next != start {
            if !visited.insert((cur, next)) {
                return Some(face);
            }
            let neighbors = graph.get(&next)?;
            let i = neighbors.iter().position(|&x| x == cur)?;
            let previous = if i == 0 { neighbors.len() - 1 } else { i - 1 };
            cur = next;
            next = neighbors[previous];
            face.push(cur.z(*heights.get(&cur)?));
        }
        visited.insert((cur, next));
        Some(face)
    }

    let mut contour = None;

    #[allow(clippy::iter_over_hash_type)]
    for (&node, l) in &graph {
        for &edge in l {
            if !visited.contains(&(node, edge)) {
                let face = explore(&graph, &mut visited, &heights, node, edge)?;

                let mut sum = 0.0;
                for (_, cur, next) in window(&face) {
                    sum += (next.x - cur.x) * (next.y + cur.y);
                }

                // The counter-clockwise exterior bounds the clockwise roof faces.
                if sum <= 0.0 {
                    contour = Some(face);
                    continue;
                }

                faces.push(face);
            }
        }
    }

    if visited.len() != graph.values().map(|x| x.len()).sum() {
        return None;
    }

    // Canonicalize only finished rings so serialization order cannot affect the walk.
    let mut contour = contour?;
    canonicalize_ring(&mut contour, false);
    for face in &mut faces {
        canonicalize_ring(face, true);
    }
    faces.sort_unstable_by(|a, b| a.iter().map(vertex_key).cmp(b.iter().map(vertex_key)));
    Some((faces, contour))
}

fn vertex_key(v: &Vec3) -> (OrderedFloat<f32>, OrderedFloat<f32>, OrderedFloat<f32>) {
    (OrderedFloat(v.x), OrderedFloat(v.y), OrderedFloat(v.z))
}

fn canonicalize_ring(ring: &mut [Vec3], is_roof: bool) {
    let vertices = |start: usize| ring[start..].iter().chain(&ring[..start]).map(vertex_key);
    let can_project = |start: usize| {
        let middle = ring[(start + 1) % ring.len()];
        let next = ring[(start + 2) % ring.len()];
        (ring[start] - middle)
            .try_normalize()
            .zip((next - middle).try_normalize())
            .is_some_and(|(u, v)| u.cross(v).mag2() > 1e-10)
    };
    // The native mesh projection uses the first three vertices of each roof face.
    let (start, _) = (0..ring.len())
        .map(|start| (start, is_roof && can_project(start)))
        .min_by(|&(a, a_has_basis), &(b, b_has_basis)| {
            b_has_basis
                .cmp(&a_has_basis)
                .then_with(|| vertices(a).cmp(vertices(b)))
        })
        .unwrap();
    ring.rotate_left(start);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::cell::Cell;

    /// Per-thread heap accounting for the skeleton tests. A runaway allocation hits `HEAP_CAP`
    /// and fails fast instead of taking the host with it.
    struct BoundedAlloc;

    const HEAP_CAP: usize = 512 << 20;

    thread_local! {
        static LIVE: Cell<usize> = const { Cell::new(0) };
        static PEAK: Cell<usize> = const { Cell::new(0) };
    }

    // SAFETY: forwards to `System`; the counters are only bookkeeping.
    unsafe impl GlobalAlloc for BoundedAlloc {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let over = LIVE
                .try_with(|live| {
                    let now = live.get() + layout.size();
                    if now > HEAP_CAP {
                        return true;
                    }
                    live.set(now);
                    let _ = PEAK.try_with(|peak| peak.set(peak.get().max(now)));
                    false
                })
                .unwrap_or(false);
            if over {
                return std::ptr::null_mut();
            }
            System.alloc(layout)
        }

        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            let _ = LIVE.try_with(|live| live.set(live.get().saturating_sub(layout.size())));
            System.dealloc(ptr, layout)
        }
    }

    #[global_allocator]
    static ALLOC: BoundedAlloc = BoundedAlloc;

    /// Runs `f` and returns its result with the peak heap it held above its starting point.
    fn peak_heap<R>(f: impl FnOnce() -> R) -> (R, usize) {
        let start = LIVE.with(Cell::get);
        PEAK.with(|peak| peak.set(start));
        let out = f();
        (out, PEAK.with(Cell::get) - start)
    }

    #[test]
    fn split_event_matching_an_edge_held_by_two_lavs_keeps_the_ring_closed() {
        // Footprint of the 30 m house at (15967, 6525.5), seed 1052063316. The split event
        // finds its opposite edge in two lavs; taking the later match joined the vertices
        // into a ring that never returned to its head, and `iter_keys` collected forever.
        let poly = [
            vec2(-8.900793, -11.708179),
            vec2(3.702797, -11.708179),
            vec2(3.702797, -6.458436),
            vec2(6.379321, -6.458436),
            vec2(6.379321, -4.4443297),
            vec2(8.900793, -4.4443297),
            vec2(8.900793, -1.2761087),
            vec2(6.379321, -1.2761087),
            vec2(6.379321, -0.14834404),
            vec2(7.315447, -0.14834404),
            vec2(7.315447, 7.957962),
            vec2(6.379321, 7.957962),
            vec2(6.379321, 11.708179),
            vec2(-4.8427734, 11.708179),
            vec2(-4.8427734, 6.374954),
            vec2(-8.900793, 6.374954),
        ];
        let (subtrees, peak) = peak_heap(|| skeleton(&poly, &[]));
        assert!(peak < 8 << 20, "skeleton held {peak} bytes");
        assert!(!subtrees.is_empty());
        assert!(faces_from_skeleton(&poly, &subtrees, false).is_some());
    }

    /// xorshift64*, enough for reproducible fuzz inputs without a dependency.
    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }

        fn unit(&mut self) -> f32 {
            (self.next() >> 40) as f32 / (1u64 << 24) as f32
        }

        fn range(&mut self, a: f32, b: f32) -> f32 {
            a + self.unit() * (b - a)
        }

        fn below(&mut self, n: usize) -> usize {
            (self.next() % n as u64) as usize
        }
    }

    /// Footprints built like the house generator: a rectangle with random bays pushed out of it.
    fn house_footprint(rng: &mut Rng) -> Vec<Vec2> {
        let mut p = crate::Polygon::rect(rng.range(15.0, 20.0), rng.range(20.0, 28.0));
        for _ in 0..rng.below(5) + 1 {
            let seg = rng.below(p.len());
            let origlen = p.segment(seg).vec().mag();
            if origlen < 8.0 {
                continue;
            }
            let l = rng.range(-0.2, 0.5);
            let r = rng.range(l + 0.4, l + 1.0);
            if r <= 1.0 {
                p.split_segment(seg, r);
            }
            let newlen = p.segment(seg).vec().mag();
            if l >= 0.0 {
                p.split_segment(seg, l * origlen / newlen);
                p.extrude(seg + 1, rng.range(1.0, 8.0));
            } else {
                p.extrude(seg, rng.range(1.0, 8.0));
            }
            p.simplify();
        }
        let scale = rng.range(10.0, 40.0) / 40.0;
        p.0.into_iter().map(|v| v * scale).collect()
    }

    /// Star-shaped polygon: simple, counter-clockwise, with plenty of reflex corners.
    fn star(rng: &mut Rng) -> Vec<Vec2> {
        let n = rng.below(14) + 3;
        let mut angles: Vec<f32> = (0..n)
            .map(|_| rng.range(0.0, std::f32::consts::TAU))
            .collect();
        angles.sort_by(f32::total_cmp);
        angles
            .into_iter()
            .map(|a| vec2(a.cos(), a.sin()) * rng.range(1.0, 30.0))
            .collect()
    }

    /// Rectilinear polygon from a random staircase, so many edges are parallel or collinear.
    fn staircase(rng: &mut Rng) -> Vec<Vec2> {
        let steps = rng.below(6) + 1;
        let mut upper = vec![];
        let (mut x, mut y) = (0.0, 0.0);
        for _ in 0..steps {
            upper.push(vec2(x, y));
            x += rng.range(1.0, 6.0).round();
            upper.push(vec2(x, y));
            y += rng.range(-5.0, 5.0).round();
        }
        upper.push(vec2(x, y));
        let floor = upper.iter().map(|v| v.y).fold(f32::MAX, f32::min) - 3.0;
        let mut poly = vec![vec2(0.0, floor), vec2(x, floor)];
        poly.extend(upper.iter().rev());
        poly.dedup();
        poly
    }

    /// Anything goes: random points in random order (self-intersecting), repeated points,
    /// collinear runs, tiny or huge scales, non-finite coordinates, too few corners.
    fn degenerate(rng: &mut Rng) -> Vec<Vec2> {
        let n = rng.below(12);
        let mut poly: Vec<Vec2> = (0..n)
            .map(|_| vec2(rng.range(-20.0, 20.0), rng.range(-20.0, 20.0)).round())
            .collect();
        for _ in 0..rng.below(4) {
            if poly.is_empty() {
                break;
            }
            let i = rng.below(poly.len());
            match rng.below(5) {
                0 => poly.insert(i, poly[i]),
                1 => {
                    let next = poly[(i + 1) % poly.len()];
                    poly.insert(i + 1, (poly[i] + next) * 0.5);
                }
                2 => poly[i] = vec2(f32::NAN, 0.0),
                3 => poly[i] = vec2(f32::INFINITY, 1.0),
                _ => poly[i] *= 1e6,
            }
        }
        let scale = [1.0, 1e-6, 1e-3, 1e3, 1e5][rng.below(5)];
        poly.into_iter().map(|v| v * scale).collect()
    }

    /// Heap an input may hold while being skeletonised: linear in the corner count.
    /// A ring of `n` corners needs a few hundred bytes per wavefront vertex and the vertex
    /// count is capped at `VERTICES_PER_VERTEX * n`; the bound leaves an order of magnitude on top.
    fn heap_bound(n: usize) -> usize {
        (1 << 20) + n * (64 << 10)
    }

    fn assert_bounded(
        name: &str,
        poly: &[Vec2],
        holes: &[&[Vec2]],
    ) -> (Result<Vec<Subtree>, SkeletonError>, Stats) {
        let n = poly.len() + holes.iter().map(|hole| hole.len()).sum::<usize>();
        let mut stats = Stats::default();
        let (result, peak) = peak_heap(|| run(poly, holes, &mut stats));
        assert!(
            peak <= heap_bound(n),
            "{name}: skeleton held {peak} bytes for {poly:?}"
        );
        assert!(
            stats.events <= EVENTS_PER_VERTEX * n + BUDGET_SLACK,
            "{name}: {poly:?}"
        );
        assert!(
            stats.vertices <= VERTICES_PER_VERTEX * n + BUDGET_SLACK,
            "{name}: {poly:?}"
        );
        assert!(
            stats.checks <= CHECKS_PER_VERTEX * n + BUDGET_SLACK,
            "{name}: {poly:?}"
        );
        (result, stats)
    }

    fn fuzz(name: &str, seed: u64, cases: usize, gen: fn(&mut Rng) -> Vec<Vec2>) -> (usize, usize) {
        let mut rng = Rng(seed);
        let mut ok = 0;
        let mut worst = 0;
        for _ in 0..cases {
            let poly = gen(&mut rng);
            let (result, stats) = assert_bounded(name, &poly, &[]);
            if result.is_ok() {
                ok += 1;
                worst = worst.max(stats.events * 100 / poly.len().max(1));
            }
        }
        std::println!("{name}: {ok}/{cases} skeletons, worst {worst}% events per corner");
        (ok, worst)
    }

    #[test]
    fn house_footprints_finish_within_the_budget() {
        let (ok, worst) = fuzz("house", 0x5eed_0001, 3000, house_footprint);
        // Ordinary footprints are what the generator feeds in: nearly all must succeed, with
        // far fewer events than the cap allows.
        assert!(
            ok >= 2900,
            "only {ok}/3000 house footprints produced a skeleton"
        );
        assert!(
            worst < EVENTS_PER_VERTEX * 100 / 4,
            "worst {worst}% events per corner"
        );
    }

    #[test]
    fn star_and_staircase_polygons_finish_within_the_budget() {
        fuzz("star", 0x5eed_0002, 3000, star);
        fuzz("staircase", 0x5eed_0003, 3000, staircase);
    }

    #[test]
    fn degenerate_polygons_finish_within_the_budget() {
        fuzz("degenerate", 0x5eed_0004, 6000, degenerate);
    }

    #[test]
    fn bow_tie_does_not_return_a_partial_skeleton() {
        let poly = [
            vec2(0.0, 0.0),
            vec2(4.0, 4.0),
            vec2(0.0, 4.0),
            vec2(4.0, 0.0),
        ];
        assert_eq!(
            try_skeleton(&poly, &[]).unwrap_err(),
            SkeletonError::CorruptWavefront
        );
        assert!(skeleton(&poly, &[]).is_empty());
    }

    #[test]
    fn reflex_edge_search_has_a_work_budget() {
        let n = 1024;
        let poly: Vec<_> = (0..n)
            .map(|i| {
                let angle = std::f32::consts::TAU * i as f32 / n as f32;
                let radius = if i % 2 == 0 { 20.0 } else { 10.0 };
                vec2(angle.cos(), angle.sin()) * radius
            })
            .collect();
        let (result, stats) = assert_bounded("large star", &poly, &[]);
        assert_eq!(result.unwrap_err(), SkeletonError::WorkBudget);
        assert_eq!(stats.events, 0, "event setup must share the work budget");
    }

    #[test]
    fn polygons_with_holes_finish_within_the_budget() {
        let outer = crate::Polygon::rect(80.0, 60.0);
        let mut rng = Rng(0x5eed_0005);
        for _ in 0..100 {
            let mut hole = crate::Polygon::rect(rng.range(5.0, 20.0), rng.range(5.0, 15.0)).0;
            let offset = vec2(rng.range(15.0, 45.0), rng.range(10.0, 35.0));
            for corner in &mut hole {
                *corner += offset;
            }
            hole.reverse();
            let (result, _) = assert_bounded("rectangular hole", outer.as_slice(), &[&hole]);
            assert!(!result.unwrap().is_empty());
        }

        assert_eq!(
            assert_bounded("invalid hole", outer.as_slice(), &[&[Vec2::ZERO; 3]])
                .0
                .unwrap_err(),
            SkeletonError::InvalidInput
        );
    }

    #[test]
    fn faces_reject_an_ambiguous_triangle_merge() {
        let poly = crate::Polygon::rect(20.0, 20.0);
        let skeleton = try_skeleton(poly.as_slice(), &[]).unwrap();
        assert!(faces_from_skeleton(poly.as_slice(), &skeleton, false).is_some());
        assert!(faces_from_skeleton(poly.as_slice(), &skeleton, true).is_none());
    }

    #[test]
    fn unusable_input_is_rejected_without_work() {
        let nan = vec2(f32::NAN, 0.0);
        let square = [
            vec2(0.0, 0.0),
            vec2(1.0, 0.0),
            vec2(1.0, 1.0),
            vec2(0.0, 1.0),
        ];
        assert_eq!(
            try_skeleton(&[], &[]).unwrap_err(),
            SkeletonError::InvalidInput
        );
        assert_eq!(
            try_skeleton(&square[..2], &[]).unwrap_err(),
            SkeletonError::InvalidInput
        );
        assert_eq!(
            try_skeleton(&[square[0], square[1], nan], &[]).unwrap_err(),
            SkeletonError::InvalidInput
        );
        let same = [vec2(3.0, 3.0); 5];
        assert_eq!(
            try_skeleton(&same, &[]).unwrap_err(),
            SkeletonError::InvalidInput
        );
        assert!(skeleton(&same, &[]).is_empty());
        assert!(try_skeleton(&square, &[&same]).is_err());
    }

    #[test]
    fn test_weird() {
        let poly = &mut [
            vec2(179.62842, 0.0),
            vec2(179.62842, 82.743164),
            vec2(231.11676, 82.743164),
            vec2(231.11676, 169.94154),
            vec2(179.62842, 169.94154),
            vec2(179.62842, 202.74478),
            vec2(0.0, 202.74478),
            vec2(0.0, 132.03107),
            vec2(-28.707237, 132.03107),
            vec2(-28.707237, 0.0),
        ];

        let skeleton = skeleton(poly, &[]);
        let faces = faces_from_skeleton(poly, &skeleton, false).unwrap().0;
        assert_eq!(faces.len(), 10);
    }

    #[test]
    fn test_box() {
        let poly = &[
            vec2(0.0, 0.0),
            vec2(20.0, 0.0),
            vec2(20.0, 10.0),
            vec2(0.0, 10.0),
        ];
        let skeleton = skeleton(poly, &[]);
        assert!(!skeleton.is_empty());
        let faces = faces_from_skeleton(poly, &skeleton, false).unwrap().0;
        assert_eq!(faces.len(), 4);
    }

    #[test]
    fn faces_and_contour_are_stable_when_graph_insertion_order_changes() {
        let mut poly = [
            vec2(0.0, 0.0),
            vec2(20.0, 0.0),
            vec2(20.0, 10.0),
            vec2(0.0, 10.0),
        ];
        let mut skeleton = skeleton(&poly, &[]);
        let expected = faces_from_skeleton(&poly, &skeleton, false).unwrap();

        poly.rotate_left(1);
        skeleton.reverse();
        let reordered = faces_from_skeleton(&poly, &skeleton, false).unwrap();
        assert_eq!(reordered, expected);
    }

    #[test]
    fn house_roof_keeps_separate_faces_at_an_overlapping_ridge() {
        // Footprint of the 30 m house at (101, 150), seed 1064894988.
        let mut poly = [
            vec2(-6.0806627, -9.8620205),
            vec2(7.291275, -9.8620205),
            vec2(7.291275, 5.378315),
            vec2(3.0666075, 5.378315),
            vec2(3.0666075, 9.8620205),
            vec2(-6.0806627, 9.8620205),
            vec2(-6.0806627, 1.0569401),
            vec2(-7.2912755, 1.0569401),
            vec2(-7.2912755, -6.855057),
            vec2(-6.0806627, -6.855057),
        ];
        let mut subtrees = skeleton(&poly, &[]);
        let expected = faces_from_skeleton(&poly, &subtrees, false).unwrap();
        let mut face_lengths: Vec<_> = expected.0.iter().map(Vec::len).collect();
        face_lengths.sort_unstable();
        assert_eq!(face_lengths, [3, 3, 4, 4, 4, 4, 4, 4, 5, 7]);
        for face in &expected.0 {
            for (i, v) in face.iter().enumerate() {
                assert!(!face[..i].contains(v), "repeated vertex in {face:?}");
            }
        }

        subtrees.reverse();
        for _ in 0..poly.len() {
            poly.rotate_left(1);
            let reordered = faces_from_skeleton(&poly, &subtrees, false).unwrap();
            assert_eq!(reordered, expected);
        }
    }

    #[test]
    fn rotated_merged_house_roof_keeps_a_projection_basis() {
        // Footprint of the 30 m house at (131, 150), seed 1041579720.
        let poly = [
            vec2(-8.926127, -7.912329),
            vec2(7.647176, -7.912329),
            vec2(7.647176, -5.2901745),
            vec2(12.36518, -5.2901745),
            vec2(12.36518, 1.2069125),
            vec2(7.647176, 1.2069125),
            vec2(7.647176, 1.4767318),
            vec2(3.557994, 1.4767318),
            vec2(3.557994, 7.912329),
            vec2(-8.926127, 7.912329),
            vec2(-8.926127, 7.1972136),
            vec2(-12.36518, 7.1972136),
            vec2(-12.36518, 0.684669),
            vec2(-8.926127, 0.684669),
        ];
        let subtrees = skeleton(&poly, &[]);
        let (faces, _) = faces_from_skeleton(&poly, &subtrees, true).unwrap();
        for face in &faces {
            let u = (face[0] - face[1]).normalize();
            let v = (face[2] - face[1]).normalize();
            assert!(
                u.cross(v).mag() > 1e-5,
                "degenerate projection for {face:?}"
            );
            for shift in 1..face.len() {
                let mut rotated = face.clone();
                rotated.rotate_left(shift);
                canonicalize_ring(&mut rotated, true);
                assert_eq!(&rotated, face);
            }
        }
    }

    #[test]
    fn test_half_cross() {
        let poly = &[
            vec2(100.0, 50.0),
            vec2(150.0, 150.0),
            vec2(50.0, 100.0),
            vec2(50.0, 350.0),
            vec2(350.0, 350.0),
            vec2(350.0, 100.0),
            vec2(250.0, 150.0),
            vec2(300.0, 50.0),
        ]
        .iter()
        .copied()
        .rev()
        .collect::<Vec<_>>();
        let skeleton = skeleton(poly, &[]);
        let _ = faces_from_skeleton(poly, &skeleton, false).unwrap().0;
    }

    #[test]
    fn test_big() {
        let mut polygon = [
            vec2(208.0, 131.0),
            vec2(213.0, 142.0),
            vec2(168.0, 141.0),
            vec2(260.0, 168.0),
            vec2(246.0, 149.0),
            vec2(277.0, 142.0),
            vec2(271.0, 163.0),
            vec2(302.0, 180.0),
            vec2(268.0, 173.0),
            vec2(305.0, 196.0),
            vec2(319.0, 225.0),
            vec2(367.0, 214.0),
            vec2(423.0, 169.0),
            vec2(471.0, 160.0),
            vec2(540.0, 208.0),
            vec2(588.0, 268.0),
            vec2(616.0, 270.0),
            vec2(644.0, 308.0),
            vec2(630.0, 446.0),
            vec2(647.0, 472.0),
            vec2(641.0, 459.0),
            vec2(656.0, 467.0),
            vec2(660.0, 450.0),
            vec2(646.0, 423.0),
            vec2(687.0, 447.0),
            vec2(666.0, 495.0),
            vec2(651.0, 495.0),
            vec2(711.0, 580.0),
            vec2(728.0, 584.0),
            vec2(714.0, 557.0),
            vec2(746.0, 560.0),
            vec2(735.0, 569.0),
            vec2(744.0, 617.0),
            vec2(769.0, 594.0),
            vec2(753.0, 624.0),
            vec2(771.0, 628.0),
            vec2(793.0, 700.0),
            vec2(842.0, 708.0),
            vec2(871.0, 759.0),
            vec2(902.0, 780.0),
            vec2(891.0, 788.0),
            vec2(871.0, 773.0),
            vec2(887.0, 799.0),
            vec2(947.0, 774.0),
            vec2(964.0, 782.0),
            vec2(978.0, 689.0),
            vec2(985.0, 678.0),
            vec2(990.0, 695.0),
            vec2(984.0, 555.0),
            vec2(868.0, 338.0),
            vec2(854.0, 294.0),
            vec2(869.0, 316.0),
            vec2(887.0, 314.0),
            vec2(892.0, 366.0),
            vec2(895.0, 322.0),
            vec2(805.0, 196.0),
            vec2(747.0, 61.0),
            vec2(759.0, 59.0),
            vec2(753.0, 43.0),
            vec2(691.0, 33.0),
            vec2(683.0, 98.0),
            vec2(661.0, 72.0),
            vec2(355.0, 83.0),
            vec2(333.0, 46.0),
            vec2(35.0, 70.0),
            vec2(70.0, 144.0),
            vec2(50.0, 165.0),
            vec2(77.0, 154.0),
            vec2(87.0, 125.0),
            vec2(99.0, 139.0),
            vec2(106.0, 118.0),
            vec2(122.0, 139.0),
            vec2(89.0, 152.0),
            vec2(169.0, 124.0),
        ];
        assert_eq!(
            try_skeleton(&polygon, &[]).unwrap_err(),
            SkeletonError::CorruptWavefront
        );
        polygon.reverse();
        assert!(!try_skeleton(&polygon, &[]).unwrap().is_empty());
    }
}
