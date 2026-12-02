use geom::OBB;

/// A mover's footprint relative to its collider centre.
#[derive(Clone, Copy, Debug)]
pub enum Footprint {
    Disc(f32),
    /// The front, middle, and rear body sections follow four anchors on the track.
    Sections([OBB; 3]),
}
