//! Blocks: derived faces of the road graph (INFILL I0).
use crate::map::RoadID;

/// One side of a road, walked in a direction. `forward` is src to dst.
/// The face a half-edge bounds lies on its left.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct HalfEdge {
    pub road: RoadID,
    pub forward: bool,
}

/// Names a parcellable face by its smallest half-edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BlockKey(pub HalfEdge);
