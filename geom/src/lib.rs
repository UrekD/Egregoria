#![allow(clippy::needless_range_loop, clippy::needless_late_init)]

extern crate core;
macro_rules! defer_inter {
    ($a:ty => $b:ty) => {
        impl Intersect<$b> for $a {
            #[inline]
            fn intersects(&self, other: &$b) -> bool {
                other.intersects(self)
            }
        }
    };
}

macro_rules! defer_inter3 {
    ($a:ty => $b:ty) => {
        impl Intersect3<$b> for $a {
            #[inline]
            fn intersects(&self, other: &$b) -> bool {
                other.intersects(self)
            }
        }
    };
}

mod aabb;
mod aabb3;
mod angle;
mod boldline;
mod boldspline;
mod circle;
mod color;
mod frustrum;
mod heightmap;
mod infinite_frustrum;
mod line;
mod line3;
mod matrix4;
mod noise;
mod obb;
mod perp_camera;
mod plane;
mod polygon;
mod polyline;
mod polyline3;
mod polyline3queue;
mod quaternion;
mod ray;
mod ray3;
mod segment;
mod segment3;
pub mod skeleton;
mod sphere;
mod spline;
mod spline1;
mod spline3;
mod transform;
mod v2;
mod v3;
mod v4;

pub use aabb::*;
pub use aabb3::*;
pub use angle::*;
pub use boldline::*;
pub use boldspline::*;
pub use circle::*;
pub use color::*;
pub use frustrum::*;
pub use heightmap::*;
pub use infinite_frustrum::*;
pub use line::*;
pub use line3::*;
pub use matrix4::*;
pub use noise::*;
pub use obb::*;
pub use perp_camera::*;
pub use plane::*;
pub use polygon::*;
pub use polyline::*;
pub use polyline3::*;
pub use polyline3queue::*;
pub use quaternion::*;
pub use ray::*;
pub use ray3::*;
pub use segment::*;
pub use segment3::*;
pub use sphere::*;
pub use spline::*;
pub use spline1::*;
pub use spline3::*;
pub use transform::*;
pub use v2::*;
pub use v3::*;
pub use v4::*;

#[macro_export]
macro_rules! assert_delta {
    ($x:expr, $y:expr, $d:expr) => {
        assert!(
            $x - $y < $d || $y - $x < $d,
            "assert_delta failed: |{} - {}| < {}",
            $x,
            $y,
            $d
        );
    };
}

/// Intersect trait is trait to check if two shapes intersect
/// It does not do bbox checks on purpose to avoid doing it twice since
/// we assume you use a broadphase to filter out objects that don't
/// intersect the bbox
pub trait Intersect<T: Shape>: Shape {
    fn intersects(&self, shape: &T) -> bool;
}

/// Shape trait means that the object has a bounding box
pub trait Shape {
    fn bbox(&self) -> AABB;
}

/// Intersect trait is trait to check if two shapes intersect
/// It does not do bbox checks on purpose to avoid doing it twice since
/// we assume you use a broadphase to filter out objects that don't
/// intersect the bbox
pub trait Intersect3<T: Shape3>: Shape3 {
    fn intersects(&self, shape: &T) -> bool;
}

/// Shape trait means that the object has a bounding box
pub trait Shape3 {
    fn bbox(&self) -> AABB3;
}

pub enum ShapeEnum {
    OBB(OBB),
    Polygon(Polygon),
    Circle(Circle),
    AABB(AABB),
    Vec2(Vec2),
    BoldLine(BoldLine),
    BoldSpline(BoldSpline),
}

impl<T: Shape, U: Shape> Intersect<T> for &U
where
    U: Intersect<T>,
{
    #[inline]
    fn intersects(&self, shape: &T) -> bool {
        U::intersects(self, shape)
    }
}

impl<T> Shape for &T
where
    T: Shape,
{
    #[inline]
    fn bbox(&self) -> AABB {
        T::bbox(self)
    }
}

impl Shape for ShapeEnum {
    #[inline]
    fn bbox(&self) -> AABB {
        match self {
            ShapeEnum::OBB(s) => s.bbox(),
            ShapeEnum::Polygon(s) => s.bbox(),
            ShapeEnum::Circle(s) => s.bbox(),
            ShapeEnum::AABB(s) => s.bbox(),
            ShapeEnum::Vec2(s) => s.bbox(),
            ShapeEnum::BoldLine(s) => s.bbox(),
            ShapeEnum::BoldSpline(s) => s.bbox(),
        }
    }
}

impl Intersect<ShapeEnum> for ShapeEnum {
    #[inline]
    fn intersects(&self, shape: &ShapeEnum) -> bool {
        match self {
            ShapeEnum::OBB(x) => x.intersects(shape),
            ShapeEnum::Polygon(x) => x.intersects(shape),
            ShapeEnum::Circle(x) => x.intersects(shape),
            ShapeEnum::AABB(x) => x.intersects(shape),
            ShapeEnum::Vec2(x) => x.intersects(shape),
            ShapeEnum::BoldLine(x) => x.intersects(shape),
            ShapeEnum::BoldSpline(x) => x.intersects(shape),
        }
    }
}

macro_rules! impl_shape_enum {
    ($($t: ident),+) => {
        $(
            impl Intersect<$t> for ShapeEnum {
                #[inline]
                fn intersects(&self, shape: &$t) -> bool {
                    match self {
                        ShapeEnum::OBB(x) => x.intersects(shape),
                        ShapeEnum::Polygon(x) => x.intersects(shape),
                        ShapeEnum::Circle(x) => x.intersects(shape),
                        ShapeEnum::AABB(x) => x.intersects(shape),
                        ShapeEnum::Vec2(x) => x.intersects(shape),
                        ShapeEnum::BoldLine(x) => x.intersects(shape),
                        ShapeEnum::BoldSpline(x) => x.intersects(shape),
                    }
                }
            }

            impl Intersect<ShapeEnum> for $t {
                #[inline]
                fn intersects(&self, shape: &ShapeEnum) -> bool {
                    match shape {
                        ShapeEnum::OBB(x) => self.intersects(x),
                        ShapeEnum::Polygon(x) => self.intersects(x),
                        ShapeEnum::Circle(x) => self.intersects(x),
                        ShapeEnum::AABB(x) => self.intersects(x),
                        ShapeEnum::Vec2(x) => self.intersects(x),
                        ShapeEnum::BoldLine(x) => self.intersects(x),
                        ShapeEnum::BoldSpline(x) => x.intersects(x),
                    }
                }
            }

            impl From<$t> for ShapeEnum {
                #[inline]
                fn from(v: $t) -> Self {
                    Self::$t(v)
                }
            }
        )+
    }
}

impl_shape_enum!(OBB, Polygon, Vec2, Circle, AABB, BoldLine, BoldSpline);

pub fn minmax(x: impl IntoIterator<Item = Vec2>) -> Option<(Vec2, Vec2)> {
    let mut x = x.into_iter();
    let mut min: Vec2 = x.next()?;
    let mut max: Vec2 = min;

    for v in x {
        min = min.min(v);
        max = max.max(v);
    }

    Some((min, max))
}

pub fn minmax3(x: impl IntoIterator<Item = Vec3>) -> Option<(Vec3, Vec3)> {
    let mut x = x.into_iter();
    let mut min: Vec3 = x.next()?;
    let mut max: Vec3 = min;

    for v in x {
        min = min.min(v);
        max = max.max(v);
    }

    Some((min, max))
}

#[inline]
pub fn pseudo_angle(v: Vec2) -> f32 {
    debug_assert!((v.mag2() - 1.0).abs() <= 1e-5);
    let dx = v.x;
    let dy = v.y;
    let p = dx / (dx.abs() + dy.abs());

    if dy < 0.0 {
        p - 1.0
    } else {
        1.0 - p
    }
}

#[inline]
pub fn angle_lerp(src: Vec2, dst: Vec2, ang_amount: f32) -> Vec2 {
    let src_perp = src.perpendicular();
    let dot = src.dot(dst);
    let perp_dot = src_perp.dot(dst);
    if dot > 0.0 && perp_dot.abs() < ang_amount {
        return dst;
    }
    (src + src_perp * perp_dot.signum() * ang_amount).normalize()
}

#[inline]
pub fn angle_lerpxy(src: Vec3, dst: Vec3, ang_amount: f32) -> Vec3 {
    let (src_xy, dst_xy) = (src.xy(), dst.xy());
    let m = dst_xy.mag();
    // Aimed straight up or down there is no direction to turn to: keep the heading.
    if !(m > f32::EPSILON) {
        return src_xy.z(dst.z);
    }
    let lerped = angle_lerp(src_xy / m, dst_xy / m, ang_amount);
    // A heading with no horizontal part has none to turn from: take the new one.
    if lerped.x.is_nan() {
        return dst;
    }
    (lerped * m).z(dst.z)
}

#[inline]
pub fn abs_lerp(src: f32, dst: f32, amount: f32) -> f32 {
    src + (dst - src).clamp(-amount, amount)
}

#[inline]
pub fn lerp(src: f32, dst: f32, coeff: f32) -> f32 {
    let coeff = coeff.clamp(0.0, 1.0);
    src * (1.0 - coeff) + dst * coeff
}

impl flat_spatial::Vec2 for Vec2 {
    #[inline]
    fn x(&self) -> f32 {
        self.x
    }

    #[inline]
    fn y(&self) -> f32 {
        self.y
    }
}

impl From<[f32; 2]> for Vec3 {
    fn from(value: [f32; 2]) -> Self {
        Self::new(value[0], value[1], 0.0)
    }
}

impl flat_spatial::Vec2 for Vec3 {
    #[inline]
    fn x(&self) -> f32 {
        self.x
    }

    #[inline]
    fn y(&self) -> f32 {
        self.y
    }
}

impl flat_spatial::AABB for AABB {
    type V2 = Vec2;

    #[inline]
    fn ll(&self) -> Self::V2 {
        self.ll
    }

    #[inline]
    fn ur(&self) -> Self::V2 {
        self.ur
    }

    #[inline]
    fn intersects(&self, b: &Self) -> bool {
        <AABB as Intersect<AABB>>::intersects(self, b)
    }
}

impl flat_spatial::AABB for AABB3 {
    type V2 = Vec3;

    #[inline]
    fn ll(&self) -> Self::V2 {
        self.ll
    }

    #[inline]
    fn ur(&self) -> Self::V2 {
        self.ur
    }

    #[inline]
    fn intersects(&self, b: &Self) -> bool {
        <AABB3 as Intersect3<AABB3>>::intersects(self, b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angle_lerpxy_turns_towards_a_horizontal_heading() {
        let turned = angle_lerpxy(Vec3::X, Vec3::Y, 0.1);
        assert!(turned.is_finite() && turned.x > 0.0 && turned.y > 0.0);
        assert_eq!(turned.z, 0.0);
        let near = Vec3::new(0.96, 0.28, 0.5);
        assert!(angle_lerpxy(Vec3::X, near, 0.5).is_close(near, 1e-5));
    }

    #[test]
    fn angle_lerpxy_keeps_its_heading_when_aimed_straight_up_or_down() {
        for aim in [Vec3::Z, -Vec3::Z] {
            let held = angle_lerpxy(Vec3::X, aim, 0.1);
            assert_eq!(held, Vec3::new(1.0, 0.0, aim.z));
        }
    }

    #[test]
    fn angle_lerpxy_takes_the_new_heading_from_one_with_no_horizontal_part() {
        let dst = Vec3::new(0.6, 0.0, 0.8);
        assert_eq!(angle_lerpxy(Vec3::Z, dst, 0.1), dst);
    }
}
