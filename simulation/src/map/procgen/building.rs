use geom::skeleton::{faces_from_skeleton, try_skeleton};
use geom::{minmax, vec2, Intersect, LinearColor, Polygon, Segment, Shape, Vec2, Vec3, AABB};
use ordered_float::OrderedFloat;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ColoredMesh {
    pub faces: Vec<(Vec<Vec3>, LinearColor)>,
}

impl ColoredMesh {
    pub fn bbox(&self) -> AABB {
        let (ll, ur) = unwrap_or!(
            minmax(self.faces.iter().flat_map(|x| &x.0).map(|x| x.xy())),
            return AABB::zero()
        );
        AABB::new_ll_ur(ll, ur)
    }

    pub fn translate(&mut self, off: Vec2) {
        for (p, _) in &mut self.faces {
            for v in p {
                *v += off.z0();
            }
        }
    }
}

/// Footprints tried per house before settling for the plain hip roof.
const MAX_ROOF_ATTEMPTS: u64 = 64;
const HIP_HALF_WIDTH: f32 = 0.225;
const HIP_HALF_DEPTH: f32 = 0.3;
const HIP_EAVE_HEIGHT: f32 = 4.0;
// The fallback ridge must be at least one f32 spacing above the eave.
const MIN_HOUSE_SIZE: f32 = HIP_EAVE_HEIGHT * f32::EPSILON / HIP_HALF_WIDTH;
// Keep lot dimensions in the same range as the skeleton coordinates.
const MAX_HOUSE_SIZE: f32 = 1e7;

pub(crate) fn valid_house_size(size: f32) -> bool {
    (MIN_HOUSE_SIZE..=MAX_HOUSE_SIZE).contains(&size)
}

/// Returns an empty mesh and a zero door position for an unsupported lot size.
pub fn gen_exterior_house(size: f32, seed: u64) -> (ColoredMesh, Vec2) {
    if !valid_house_size(size) {
        return (ColoredMesh::default(), Vec2::ZERO);
    }

    let mut retry_cnt = 0;
    'retry: loop {
        if retry_cnt >= MAX_ROOF_ATTEMPTS {
            return gen_fallback_house(size);
        }
        let mut ri = 0.0;
        let realseed = (retry_cnt << 32).wrapping_add(seed) as f32;
        let mut gen_range = |a, b| -> f32 {
            ri += 1.0;
            common::rand::rand2(realseed, ri) * (b - a) + a
        };

        retry_cnt += 1;

        let width = gen_range(15.0, 20.0);
        let height = gen_range(20.0, 28.0);

        let mut p = Polygon::rect(width, height);

        for _ in 0..gen_range(1.0, 5.0) as usize {
            let seg = gen_range(0.0, p.len() as f32) as usize;

            let origlen = p.segment(seg).vec().mag();
            if origlen < 8.0 {
                continue;
            }

            let l = gen_range(-0.2, 0.5);
            let r = gen_range(l + 0.4, l + 1.0);
            if r <= 1.0 {
                p.split_segment(seg, r);
            }

            let newlen = p.segment(seg).vec().mag();

            if l >= 0.0 {
                p.split_segment(seg, l * origlen / newlen);
                p.extrude(seg + 1, gen_range(1.0, 8.0));
            } else {
                p.extrude(seg, gen_range(1.0, 8.0));
            }

            p.simplify();
        }

        for x in p.iter_mut() {
            *x *= size / 40.0;
        }

        let c = p.bbox().center();

        for x in p.iter_mut() {
            *x -= c;
        }

        let merge_triangles = gen_range(0.0, 1.0) < 0.5;

        let Ok(skeleton) = try_skeleton(p.as_slice(), &[]) else {
            continue 'retry;
        };
        let Some((faces, contour)) = faces_from_skeleton(p.as_slice(), &skeleton, merge_triangles)
        else {
            continue 'retry;
        };

        if faces.len() < 2 {
            continue 'retry;
        }

        let segments = skeleton
            .iter()
            .flat_map(|x| x.sinks.iter().map(move |&dst| Segment::new(x.source, dst)));

        for mut x in segments.clone() {
            x.scale(0.99);
            for mut y in segments.clone() {
                y.scale(0.99);
                if x == y {
                    continue;
                }

                if x.intersects(&y) {
                    continue 'retry;
                }
            }
        }

        for s in &skeleton {
            if !p.contains(s.source) {
                continue 'retry;
            }
        }

        let lowest_segment = unwrap_or!(
            p.segments().min_by_key(|s| OrderedFloat(s.src.y + s.dst.y)),
            continue 'retry
        );

        let height = 4.0 + gen_range(0.0, 2.0);

        let roofs = unwrap_or!(
            house_mesh(faces, &contour, height, wall_inset(size)),
            continue 'retry
        );

        return (roofs, lowest_segment.middle());
    }
}

fn wall_inset(size: f32) -> f32 {
    0.8_f32.min(size * HIP_HALF_WIDTH * 0.5)
}

/// A plain hip roof over a rectangle, for when no generated footprint could be roofed.
fn gen_fallback_house(size: f32) -> (ColoredMesh, Vec2) {
    if !valid_house_size(size) {
        return (ColoredMesh::default(), Vec2::ZERO);
    }
    let (hw, hh) = (size * HIP_HALF_WIDTH, size * HIP_HALF_DEPTH);
    let rise = hw;
    let c = |x: f32, y: f32| vec2(x, y).z0();
    let ridge = |y: f32| Vec3::new(0.0, y, rise);
    let faces = vec![
        vec![c(hw, -hh), c(-hw, -hh), ridge(-hh + hw)],
        vec![c(hw, hh), c(hw, -hh), ridge(-hh + hw), ridge(hh - hw)],
        vec![c(-hw, hh), c(hw, hh), ridge(hh - hw)],
        vec![c(-hw, -hh), c(-hw, hh), ridge(hh - hw), ridge(-hh + hw)],
    ];
    let contour = [c(-hw, -hh), c(hw, -hh), c(hw, hh), c(-hw, hh)];
    let mesh = house_mesh(faces, &contour, HIP_EAVE_HEIGHT, wall_inset(size)).unwrap_or_default();
    (mesh, vec2(0.0, -hh))
}

/// Roof faces plus the walls under them. `None` if the roof is degenerate.
fn house_mesh(
    faces: Vec<Vec<Vec3>>,
    contour: &[Vec3],
    height: f32,
    inset: f32,
) -> Option<ColoredMesh> {
    let mut roofs = ColoredMesh::default();
    let roof_col = LinearColor::from(crate::colors().roof_col);

    for mut face in faces {
        if face.len() < 3 {
            return None;
        }
        for v in &mut face {
            v.z += height;
        }
        roofs.faces.push((face, roof_col));
    }

    if contour.len() < 4 {
        return None;
    }

    let mut walls = Vec::with_capacity(contour.len());

    for (a, b, c) in geom::skeleton::window(contour) {
        let ba = (a - b).try_normalize()?.xy();
        let bc = (c - b).try_normalize()?.xy();

        let mut d = (ba + bc).try_normalize().unwrap_or_default();

        if ba.perp_dot(bc) > 0.0 {
            d = -d;
        }

        if d.is_close(Vec2::ZERO, 0.1) {
            d = ba.perpendicular();
        }

        walls.push(b + d.z0() * inset + Vec3::z(height));
    }

    for (&a, &b, _) in geom::skeleton::window(&walls) {
        let face = vec![a, b, b.xy().z0(), a.xy().z0()];
        roofs.faces.push((face, crate::colors().house_col.into()));
    }

    Some(roofs)
}

///  XXXXX   
///  XXXXX   
///    XXX   
///     |
pub fn gen_exterior_farm(size: f32, seed: u64) -> (ColoredMesh, Vec2) {
    let h_size = 30.0;
    let (mut mesh, mut door_pos) = gen_exterior_house(h_size, seed);

    let gen_range = |a, b| -> f32 { common::rand::rand(seed as f32 + 7.0) * (b - a) + a };

    let b = mesh.bbox();
    let off = -b.ll - Vec2::splat(size * 0.5) + vec2(gen_range(0.0, size - h_size), 3.0);
    mesh.translate(off);
    door_pos += off;

    (mesh, door_pos)
}

// How to gen a house
// Idea: Make everything out of rectangles
// 1. Make exterior
//    - pick random rectangle
//    - add random rectangle along this rectangle (or not)
//    - add random rectangle along this rectangle (or not)
// 3. Merge the rectangles in one shape
// 3. Recursively split the shape horizontally and vertically
// 4. Score the resulting house based on "rectanglicity" and size of resulting regions
//    - rectanglicity: area of region divided by area of smallest surrounding bbox
// 5. Put holes in between regions for the doors
// 6. Put a outgoing door somewhere
// 7. Assign rooms somehow
//  necessary:
//    - bedroom
//    - kitchen
//    - toilets
//  optional:
//    - dining room
//    - office
//    - playroom
// 8. Score the room assignment based on some rules: kitchen next to bedrooms, small toilet and big bedroom etc

/*
const SIZE: usize = 200; // 20 meters

type Idx = (usize, usize);

struct HGrid([[u8; SIZE]; SIZE]);

struct GeneratedHouse {
    exterior: Polygon,
    //    rooms: Vec<(RoomType, Polygon)>,
    //    walls: Vec<>
}

impl HGrid {
    fn v(&self, pos: Idx) -> u8 {
        self.0[pos.1][pos.0]
    }

    fn add_rectangle(&mut self, near: Idx) {
        let w = randi_in(10, 50);
    }
}
*/
//fn gen_house

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_house(mesh: &ColoredMesh, door: Vec2) {
        assert!(mesh.faces.len() >= 5, "roof and walls expected");
        assert!(door.is_finite());
        for (face, _) in &mesh.faces {
            assert!(face.len() >= 3);
            assert!(face
                .iter()
                .all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite()));
        }
    }

    #[test]
    fn lot_whose_footprint_broke_the_skeleton_gets_a_house() {
        let _test = crate::tests::TestCtx::new_fast();
        // The 30 m lot at (15967, 6525.5) asked the roof skeleton for gigabytes.
        let seed = common::rand::rand2(15967.0, 6525.5).to_bits() as u64;
        let (mesh, door) = gen_exterior_house(30.0, seed);
        assert_house(&mesh, door);
    }

    #[test]
    fn fallback_house_is_a_hip_roof_on_its_footprint() {
        let _test = crate::tests::TestCtx::new_fast();
        for size in [30.0, 0.01] {
            let (mesh, door) = gen_fallback_house(size);
            assert_house(&mesh, door);
            assert_eq!(mesh.faces.len(), 8);
            for (face, _) in &mesh.faces[..4] {
                let area: f32 = geom::skeleton::window(face)
                    .map(|(_, a, b)| a.x * b.y - b.x * a.y)
                    .sum();
                assert!(area < 0.0, "roof face is not clockwise: {face:?}");
            }
            let bounds = AABB::new_ll_ur(vec2(-0.225, -0.3) * size, vec2(0.225, 0.3) * size);
            for (face, _) in &mesh.faces[4..] {
                for v in face {
                    assert!(bounds.contains(v.xy()), "wall is outside the roof: {v:?}");
                    assert!(v.x.abs() > 0.0 && v.y.abs() > 0.0);
                }
                let normal = (face[0] - face[1]).cross(face[2] - face[1]);
                assert!(normal.dot(face[0]) > 0.0, "wall normal points inward");
            }
            assert!(mesh.bbox().contains(door));
        }
    }

    #[test]
    fn invalid_house_dimensions_are_rejected() {
        let _test = crate::tests::TestCtx::new_fast();
        for size in [0.0, -30.0, f32::NAN, f32::INFINITY, 1e-21, f32::MAX] {
            let (mesh, door) = gen_exterior_house(size, 0);
            assert!(
                mesh.faces.is_empty(),
                "generated a house for dimension {size}"
            );
            assert_eq!(door, Vec2::ZERO);
            let (mesh, door) = gen_fallback_house(size);
            assert!(
                mesh.faces.is_empty(),
                "generated a fallback for dimension {size}"
            );
            assert_eq!(door, Vec2::ZERO);
        }
    }

    #[test]
    fn house_generation_finishes_for_many_seeds_and_sizes() {
        let _test = crate::tests::TestCtx::new_fast();
        for size in [12.0, 20.0, 30.0, 40.0, 60.0] {
            for i in 0..400u32 {
                let seed = common::rand::rand2(size, i as f32).to_bits() as u64;
                let (mesh, door) = gen_exterior_house(size, seed);
                assert_house(&mesh, door);
            }
        }
    }
}
