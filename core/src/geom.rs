//! SI units, positive yaw counterclockwise, y up, image x to the right.
use std::f64::consts::{PI, TAU};
use std::ops::{Add, Mul, Sub};

#[derive(Debug, Copy, Clone, Default, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}
impl Point {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    pub fn norm(self) -> f64 {
        self.x.hypot(self.y)
    }
    pub fn arg(self) -> f64 {
        self.y.atan2(self.x)
    }
    pub fn rotated(self, yaw: f64) -> Self {
        let (s, c) = yaw.sin_cos();
        Point::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }
    pub fn polar(m: f64, yaw: f64) -> Self {
        let (s, c) = yaw.sin_cos();
        Self::new(m * c, m * s)
    }
    pub fn inside(self, pad: f64) -> bool {
        (pad..=2.4 - pad).contains(&self.x) && (pad..=2.4 - pad).contains(&self.y)
    }
    pub fn to_segment(self, a: Self, b: Self) -> f64 {
        let d = b - a;
        let r = self - a;
        let len2 = d.x * d.x + d.y * d.y;
        let u = if len2 < 1e-15 {
            0.
        } else {
            ((r.x * d.x + r.y * d.y) / len2).clamp(0., 1.)
        };
        (r - d * u).norm()
    }
}
impl Add for Point {
    type Output = Point;
    fn add(self, b: Point) -> Point {
        Point::new(self.x + b.x, self.y + b.y)
    }
}
impl Sub for Point {
    type Output = Point;
    fn sub(self, b: Point) -> Point {
        Point::new(self.x - b.x, self.y - b.y)
    }
}
impl Mul<f64> for Point {
    type Output = Point;
    fn mul(self, k: f64) -> Point {
        Point::new(self.x * k, self.y * k)
    }
}
pub fn angle(a: f64) -> f64 {
    let a = a % TAU;
    if a > PI {
        a - TAU
    } else if a < -PI {
        a + TAU
    } else {
        a
    }
}
pub(crate) fn sinc(a: f64) -> f64 {
    if a.abs() < 1e-5 {
        1. - a * a / 6.
    } else {
        a.sin() / a
    }
}

#[derive(Debug, Copy, Clone, Default, PartialEq)]
pub struct Pose {
    pub p: Point,
    pub yaw: f64,
}
#[derive(Debug, Copy, Clone, Default, PartialEq)]
pub struct Polar {
    pub range: f64,
    pub bearing: f64,
}
impl Pose {
    pub fn arc(self, distance: f64, turn: f64) -> Self {
        let delta = Point::polar(distance * sinc(turn * 0.5), self.yaw + turn * 0.5);
        Self {
            p: self.p + delta,
            yaw: angle(self.yaw + turn),
        }
    }
    pub fn predict(self, landmark: Point) -> Polar {
        let a = landmark - self.p;
        Polar {
            range: a.norm(),
            bearing: angle(a.arg() - self.yaw),
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn circle() {
        let s = Pose::default();
        let t = s.arc(PI / 2., PI / 2.);
        assert!((t.p - Point::new(1., 1.)).norm() < 1e-12);
        assert!(s.arc(TAU, TAU).p.norm() < 1e-12);
        assert!((angle(3. * PI + 0.01) + PI - 0.01).abs() < 1e-10);
        assert!(
            (Point::new(1., 3.).to_segment(Point::default(), Point::new(2., 0.)) - 3.).abs()
                < 1e-12
        );
    }
}
