use geom::{Intersect, Vec2, OBB};

use super::TransportState;

pub(super) const BUS_RADIUS: f32 = 4.5;
pub(super) const TRAM_HALF_WIDTH: f32 = 1.5;

#[derive(Clone, Copy)]
pub(crate) enum Footprint {
    Disc(f32),
    Oriented {
        half_len: f32,
        half_width: f32,
        dir: Vec2,
    },
}

impl Footprint {
    pub(crate) fn bound(self) -> f32 {
        match self {
            Self::Disc(radius) => radius,
            Self::Oriented {
                half_len,
                half_width,
                ..
            } => half_len.hypot(half_width),
        }
    }

    pub(crate) fn extent(self, axis: Vec2) -> f32 {
        match self {
            Self::Disc(radius) => radius,
            Self::Oriented {
                half_len,
                half_width,
                dir,
            } => half_len * dir.dot(axis).abs() + half_width * dir.perp_dot(axis).abs(),
        }
    }

    pub(crate) fn rectangle(self, pos: Vec2) -> Option<OBB> {
        match self {
            Self::Disc(_) => None,
            Self::Oriented {
                half_len,
                half_width,
                dir,
            } => Some(OBB::new(pos, dir, 2.0 * half_len, 2.0 * half_width)),
        }
    }
}

pub(crate) fn footprint(state: &TransportState) -> Footprint {
    if state.radius > BUS_RADIUS {
        Footprint::Oriented {
            half_len: state.radius,
            half_width: TRAM_HALF_WIDTH,
            dir: state.dir.try_normalize().unwrap_or(Vec2::X),
        }
    } else {
        Footprint::Disc(state.radius)
    }
}

pub(crate) fn footprints_overlap(a: (Vec2, Footprint), b: (Vec2, Footprint)) -> bool {
    match (a.1, b.1) {
        (Footprint::Disc(ra), Footprint::Disc(rb)) => a.0.is_close(b.0, ra + rb),
        (Footprint::Disc(r), obb) => obb.rectangle(b.0).unwrap().is_close(a.0, r),
        (obb, Footprint::Disc(r)) => obb.rectangle(a.0).unwrap().is_close(b.0, r),
        (ra, rb) => ra
            .rectangle(a.0)
            .unwrap()
            .intersects(&rb.rectangle(b.0).unwrap()),
    }
}
