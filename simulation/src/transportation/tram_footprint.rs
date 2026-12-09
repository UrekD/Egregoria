use geom::{Intersect, PolyLine3, Vec2, Vec3, OBB};

use crate::map::{Map, TraverseKind, TurnID};
use crate::map_dynamic::{distance_on_path, Itinerary};

use super::TransportState;

pub(super) const BUS_RADIUS: f32 = 4.5;
pub(super) const TRAM_HALF_WIDTH: f32 = 1.5;

#[derive(Clone, Copy, Debug)]
pub enum Footprint {
    Disc(f32),
    Sections([OBB; 3]),
}

impl Footprint {
    pub(crate) fn along(center: Vec2, half_len: f32, point: impl Fn(f32) -> Vec2) -> Self {
        let span = half_len * (2.0 / 3.0);
        let anchors = [-half_len, -half_len + span, half_len - span, half_len]
            .map(|offset| point(offset) - center);
        Self::Sections(std::array::from_fn(|i| {
            let from = anchors[i];
            let to = anchors[i + 1];
            let delta = to - from;
            let (dir, length) = delta.dir_dist().unwrap_or((Vec2::X, 0.001));
            OBB::new((from + to) * 0.5, dir, length, TRAM_HALF_WIDTH * 2.0)
        }))
    }

    pub(crate) fn extent(self, axis: Vec2) -> f32 {
        match self {
            Self::Disc(radius) => radius,
            Self::Sections(sections) => sections
                .iter()
                .flat_map(|section| section.corners)
                .map(|corner| corner.dot(axis))
                .fold(f32::NEG_INFINITY, f32::max),
        }
    }

    pub(crate) fn bound(self) -> f32 {
        match self {
            Self::Disc(radius) => radius,
            Self::Sections(sections) => sections
                .iter()
                .flat_map(|section| section.corners)
                .map(Vec2::mag2)
                .fold(0.0, f32::max)
                .sqrt(),
        }
    }

    pub(crate) fn sections(self, pos: Vec2) -> Option<[OBB; 3]> {
        match self {
            Self::Disc(_) => None,
            Self::Sections(sections) => Some(sections.map(|section| section + pos)),
        }
    }
}

pub fn footprint(state: &TransportState) -> Footprint {
    if state.radius > BUS_RADIUS {
        let dir = state.dir.try_normalize().unwrap_or(Vec2::X);
        Footprint::along(Vec2::ZERO, state.radius, |offset| dir * offset)
    } else {
        Footprint::Disc(state.radius)
    }
}

pub fn footprints_overlap(a: (Vec2, Footprint), b: (Vec2, Footprint)) -> bool {
    match (a.1, b.1) {
        (Footprint::Disc(ra), Footprint::Disc(rb)) => a.0.is_close(b.0, ra + rb),
        (Footprint::Disc(r), body) => body
            .sections(b.0)
            .unwrap()
            .iter()
            .any(|section| section.is_close(a.0, r)),
        (body, Footprint::Disc(r)) => body
            .sections(a.0)
            .unwrap()
            .iter()
            .any(|section| section.is_close(b.0, r)),
        (a_body, b_body) => {
            let b_sections = b_body.sections(b.0).unwrap();
            a_body
                .sections(a.0)
                .unwrap()
                .iter()
                .any(|a| b_sections.iter().any(|b| a.intersects(b)))
        }
    }
}

fn extended_point(path: &PolyLine3, offset: f32) -> Vec3 {
    if offset < 0.0 {
        path.first() + path.first_dir().unwrap_or(Vec3::X) * offset
    } else if offset > path.length() {
        path.last() + path.last_dir().unwrap_or(Vec3::X) * (offset - path.length())
    } else {
        path.point_along(offset)
    }
}

pub(crate) struct TurnPath<'a> {
    approach: &'a PolyLine3,
    turn: &'a PolyLine3,
    exit: &'a PolyLine3,
}

impl<'a> TurnPath<'a> {
    pub(crate) fn new(map: &'a Map, id: TurnID) -> Option<Self> {
        let paths = Self {
            approach: &map.get(id.src)?.points,
            turn: &map.get(id.parent)?.find_turn(id)?.points,
            exit: &map.get(id.dst)?.points,
        };
        (paths.approach.len() >= 2 && paths.turn.len() >= 2 && paths.exit.len() >= 2)
            .then_some(paths)
    }

    pub(crate) fn turn_length(&self) -> f32 {
        self.turn.length()
    }

    pub(crate) fn point(&self, offset: f32) -> Vec3 {
        if offset < 0.0 {
            extended_point(self.approach, self.approach.length() + offset)
        } else if offset > self.turn.length() {
            extended_point(self.exit, offset - self.turn.length())
        } else {
            self.turn.point_along(offset)
        }
    }

    pub(crate) fn body(&self, offset: f32, half_len: f32) -> Footprint {
        Footprint::along(self.point(offset).xy(), half_len, |relative| {
            self.point(offset + relative).xy()
        })
    }

    fn progress(&self, id: TurnID, current: TraverseKind, position: Vec3) -> Option<f32> {
        match current {
            TraverseKind::Turn(turn) if turn == id => Some(distance_on_path(self.turn, position)),
            TraverseKind::Lane(lane) if lane == id.src => {
                Some(distance_on_path(self.approach, position) - self.approach.length())
            }
            TraverseKind::Lane(lane) if lane == id.dst => {
                Some(self.turn.length() + distance_on_path(self.exit, position))
            }
            _ => None,
        }
    }
}

pub(super) fn footprint_on_route(
    map: &Map,
    it: &Itinerary,
    position: Vec3,
    state: &TransportState,
    claimed_turn: Option<TurnID>,
) -> Footprint {
    if state.radius <= BUS_RADIUS {
        return footprint(state);
    }
    if let Some(traversal) = it.get_travers() {
        let turn = claimed_turn
            .filter(|turn| traversal.kind == TraverseKind::Lane(turn.dst))
            .or_else(|| super::tram_grant::approaching_turn(it));
        return footprint_on_traversal(map, traversal, position, state, turn);
    }
    footprint(state)
}

pub(crate) fn footprint_on_traversal(
    map: &Map,
    traversal: &crate::map::Traversable,
    position: Vec3,
    state: &TransportState,
    turn: Option<TurnID>,
) -> Footprint {
    if state.radius <= BUS_RADIUS {
        return footprint(state);
    }
    let current = traversal.kind;
    let turn = match current {
        TraverseKind::Turn(turn) => Some(turn),
        TraverseKind::Lane(_) => turn,
    };
    if let Some((path, offset)) = turn.and_then(|id| {
        let path = TurnPath::new(map, id)?;
        let offset = path.progress(id, current, position)?;
        Some((path, offset))
    }) {
        return path.body(offset, state.radius);
    }
    if let Some(path) = traversal.raw_points(map).filter(|path| path.len() >= 2) {
        let offset = distance_on_path(path, position);
        return Footprint::along(path.point_along(offset).xy(), state.radius, |relative| {
            extended_point(path, offset + relative).xy()
        });
    }
    footprint(state)
}
