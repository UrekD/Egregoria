use crate::map::{Map, TraverseDirection};
use crate::map_dynamic::Itinerary;
use crate::transportation::{Footprint, Sweep, VehicleKind};
use geom::{Segment3, Vec3};
use prototypes::DELTA;

const DECK_TOLERANCE: f32 = 1.25;
const SAMPLE_STEP: f32 = 0.75;
const CAR_RADIUS: f32 = 2.25;
const TRACK_CLEARANCE: f32 = CAR_RADIUS + super::tram_footprint::TRAM_HALF_WIDTH;
const BRAKING_MARGIN: f32 = 1.0;

pub(super) fn stopping_distance(speed: f32) -> f32 {
    speed * DELTA + speed * speed / (2.0 * VehicleKind::Tram.deceleration())
}

pub(super) fn arrival_distance(speed: f32, seconds: f32) -> f32 {
    let arrival_speed = speed + VehicleKind::Tram.acceleration() * seconds;
    (speed + arrival_speed) * 0.5 * seconds + stopping_distance(arrival_speed)
}

/// Collect only the part of the itinerary that can enter the crossing window. Local
/// waypoints include the directed terminal point, so a stopped tram at the end of
/// its itinerary has no approach until it receives another leg.
pub(super) fn approach(map: &Map, it: &Itinerary, pos: Vec3, mut reach: f32) -> Vec<Segment3> {
    let mut segments = Vec::new();
    let mut from = pos;
    let mut add_point = |to: Vec3| {
        let delta = to - from;
        let length = delta.mag();
        if length > 0.0 && reach > 0.0 {
            segments.push(Segment3::new(
                from,
                from + delta * (reach / length).min(1.0),
            ));
            reach -= length;
        }
        from = to;
        reach > 0.0
    };
    if it.local_path().iter().rev().copied().all(&mut add_point) {
        if let Some(route) = it.get_route() {
            for step in route.reversed_route.iter().rev() {
                let Some(points) = step.raw_points(map) else {
                    break;
                };
                let more = match step.dir {
                    TraverseDirection::Forward => points.iter().copied().all(&mut add_point),
                    TraverseDirection::Backward => points.iter().rev().copied().all(&mut add_point),
                };
                if !more {
                    break;
                }
            }
        }
    }
    segments
}

fn nearby(a: Vec3, b: Vec3, radius: f32) -> bool {
    (a.z - b.z).abs() <= DECK_TOLERANCE && a.xy().distance2(b.xy()) <= radius * radius
}

pub(super) fn body_on_sweep(sweep: &Sweep, pos: Vec3, body: Footprint) -> bool {
    if !sweep
        .bounds()
        .expand(body.bound() + CAR_RADIUS)
        .contains(pos.xy())
    {
        return false;
    }
    match body {
        Footprint::Disc(radius) => sweep
            .segments()
            .any(|segment| nearby(pos, segment.project(pos), radius + CAR_RADIUS)),
        Footprint::Sections(_) => body.sections(pos.xy()).unwrap().iter().any(|section| {
            let [a, b, c, d] = section.corners;
            let from = ((a + b) * 0.5).z(pos.z);
            let to = ((c + d) * 0.5).z(pos.z);
            let span = Segment3::new(from, to);
            sweep.segments().any(|segment| {
                segment_samples(span)
                    .any(|p| nearby(p, segment.project(p), TRACK_CLEARANCE + SAMPLE_STEP * 0.5))
            })
        }),
    }
}

fn segment_samples(segment: Segment3) -> impl Iterator<Item = Vec3> {
    let count = (segment.vec().mag() / SAMPLE_STEP).ceil().max(1.0) as usize;
    (0..=count).map(move |i| segment.src + segment.vec() * (i as f32 / count as f32))
}

/// Distance the tram's nose can travel before its track meets the driveway.
/// Checking the directed path lets a departing tram release the crossing with
/// its tail, even when its centre is still close to the driveway.
pub(super) fn distance(sweep: &Sweep, path: &[Segment3], half_length: f32) -> Option<f32> {
    let mut travelled = 0.0;
    let bounds = sweep.bounds().expand(TRACK_CLEARANCE + SAMPLE_STEP);
    for &segment in path {
        let length = segment.vec().mag();
        let ll = segment.src.xy().min(segment.dst.xy());
        let ur = segment.src.xy().max(segment.dst.xy());
        if bounds.ll.x <= ur.x && bounds.ll.y <= ur.y && bounds.ur.x >= ll.x && bounds.ur.y >= ll.y
        {
            for point in segment_samples(segment) {
                if sweep.segments().any(|leg| {
                    nearby(
                        point,
                        leg.project(point),
                        TRACK_CLEARANCE + SAMPLE_STEP * 0.5,
                    )
                }) {
                    return Some(
                        (travelled + segment.src.distance(point) - half_length - BRAKING_MARGIN)
                            .max(0.0),
                    );
                }
            }
        }
        travelled += length;
    }
    None
}

pub(super) fn speed_limit(distance: f32) -> f32 {
    // Include one simulation step before the next braking decision.
    let decel = VehicleKind::Tram.deceleration();
    let reaction = decel * DELTA;
    (reaction * reaction + 2.0 * decel * distance).sqrt() - reaction
}

#[cfg(test)]
mod tests {
    use super::*;
    use geom::{vec3, Transform, Vec2};

    #[test]
    fn tram_street_approach_follows_the_track_in_its_direction_and_on_its_deck() {
        let sweep = Sweep::between(
            Transform::new_dir(vec3(0.0, -6.0, 0.0), Vec3::Y),
            Transform::new_dir(vec3(0.0, 6.0, 0.0), Vec3::Y),
        );
        let track = |from, to| [Segment3::new(from, to)];
        let towards = track(vec3(-40.0, 0.0, 0.0), vec3(20.0, 0.0, 0.0));
        let away = track(vec3(20.0, 0.0, 0.0), vec3(60.0, 0.0, 0.0));
        let elevated = track(vec3(-40.0, 0.0, 6.0), vec3(20.0, 0.0, 6.0));
        let parallel = track(vec3(5.5, -20.0, 0.0), vec3(5.5, 20.0, 0.0));
        let half_length = 11.0;
        let arrival = distance(&sweep, &towards, half_length).unwrap();
        assert!(arrival < arrival_distance(9.0, 3.2));
        assert!(arrival > stopping_distance(9.0));
        for path in [away, elevated, parallel] {
            assert_eq!(distance(&sweep, &path, half_length), None);
        }
        let body = Footprint::along(Vec2::ZERO, half_length, |offset| Vec2::X * offset);
        assert!(body_on_sweep(&sweep, vec3(10.0, 0.0, 0.0), body));
        assert!(!body_on_sweep(&sweep, vec3(10.0, 0.0, 6.0), body));
        assert!(!body_on_sweep(&sweep, vec3(20.0, 0.0, 0.0), body));
    }

    #[test]
    fn tram_street_a_continuous_approach_offers_a_crossing_gap() {
        use crate::transportation::{
            tram_grant::SweepIndex, TramCrossingRequests, TransportGrid, TransportState,
        };
        use crate::VehicleID;

        let sweep = Sweep::between(
            Transform::new_dir(vec3(0.0, -6.0, 0.0), Vec3::Y),
            Transform::new_dir(vec3(0.0, 6.0, 0.0), Vec3::Y),
        );
        let mut grid = TransportGrid::new(32);
        let at = vec3(-40.0, 0.0, 0.0);
        let state = TransportState {
            speed: 9.0,
            radius: 11.0,
            ..Default::default()
        };
        let handle = grid.insert(at.xy(), state);
        grid.set_tram_body(handle, crate::transportation::footprint(&state));
        grid.tram_approaches
            .insert(handle, vec![Segment3::new(at, Vec3::X * 30.0)]);
        grid.maintain_deterministic();

        let mut requests = TramCrossingRequests::default();
        let car = VehicleID::default();
        let grants = SweepIndex::default();
        for now in 0..120 {
            assert!(!requests.admit(car, &sweep, &grid, &grants, now));
        }
        assert!(requests.admit(car, &sweep, &grid, &grants, 120));
        assert!(!requests.waiting(car));
    }
}
