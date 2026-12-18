//! Geometry at a single exposure. The tracker sees no object indices.
//! akars ball boxes use a centre and a width. Bucket boxes have a left edge.
use crate::{
    course::Kind,
    geom::{angle, Point, Polar},
    Fault,
};
pub const MAX_POINTS: usize = 10;

#[derive(Copy, Clone, Debug)]
pub struct Camera {
    pub fx: f64,
    pub cx: f64,
    pub ball_diameter: f64,
    pub bin_radius: f64,
}
impl Camera {
    /// Nominal 640 px image with horizontal FOV 46 degrees. Needs calibration.
    pub fn example() -> Self {
        Self {
            fx: 753.8727570636008,
            cx: 320.,
            ball_diameter: 0.067,
            bin_radius: 0.110,
        }
    }
    pub fn validate(self) -> Result<Self, Fault> {
        if !(160.0..=2000.).contains(&self.fx)
            || !(200.0..=440.).contains(&self.cx)
            || !(0.04..=0.1).contains(&self.ball_diameter)
            || !(0.06..=0.20).contains(&self.bin_radius)
        {
            return Err(Fault::Calibration);
        }
        Ok(self)
    }
    fn ray(self, x: f64) -> f64 {
        ((self.cx - x) / self.fx).atan()
    }
    pub fn balls(self, boxes: &[(f64, f64)]) -> Result<Detections, Fault> {
        self.validate()?;
        if boxes.len() > MAX_POINTS {
            return Err(Fault::BadFrame);
        }
        let mut out = Detections::default();
        let mut conflict = false;
        for &(cx, w) in boxes {
            if !(-640.0..=1280.).contains(&cx) || !(0.0..=1280.).contains(&w) {
                return Err(Fault::BadFrame);
            }
            let (left, right) = (cx - w / 2., cx + w / 2.);
            if w < 5. {
                continue;
            }
            if left <= 0. || right >= 640. {
                if right >= 4. && left <= 636. {
                    let hint = if left <= 0. && right >= 640. {
                        0
                    } else if cx < self.cx {
                        1
                    } else {
                        -1
                    };
                    if hint == 0 || out.hint != 0 && out.hint != hint {
                        conflict = true
                    }
                    out.hint = if conflict { 0 } else { hint };
                }
                continue;
            }
            let b = self.ray(cx);
            out.add(Polar {
                range: self.fx * self.ball_diameter / (w * b.cos()),
                bearing: b,
            })?;
        }
        Ok(out)
    }
    pub fn bucket(self, left: f64, width: f64) -> Result<Detections, Fault> {
        self.validate()?;
        if !(-640.0..=640.).contains(&left) || !(1.0..=1280.).contains(&width) {
            return Err(Fault::BadFrame);
        }
        let right = left + width;
        let mut out = Detections::default();
        if right <= 0. || left >= 640. {
            return Ok(out);
        }
        if left <= 0. || right >= 640. {
            out.hint = if left <= 0. && right < 640. {
                1
            } else if left > 0. && right >= 640. {
                -1
            } else {
                0
            };
        } else {
            let (u, v) = (self.ray(left), self.ray(right));
            out.add(Polar {
                range: self.bin_radius / ((u - v) * 0.5).sin(),
                bearing: (u + v) * 0.5,
            })?;
        }
        Ok(out)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Detections {
    points: [Polar; MAX_POINTS],
    // Extra optical uncertainty, indexed after discarding invalid boxes.
    pub(crate) noise_scale: [f32; MAX_POINTS],
    n: usize,
    hint: i8,
}
impl Detections {
    pub fn from_slice(pts: &[Polar], hint: i8) -> Result<Self, Fault> {
        if !(-1..=1).contains(&hint) || pts.len() > MAX_POINTS {
            return Err(Fault::BadFrame);
        }
        let mut result = Self {
            hint,
            ..Self::default()
        };
        for &p in pts {
            result.add(p)?
        }
        Ok(result)
    }
    fn add(&mut self, p: Polar) -> Result<(), Fault> {
        if self.n >= MAX_POINTS
            || !p.range.is_finite()
            || p.range <= 0.
            || !(-std::f64::consts::PI..=std::f64::consts::PI).contains(&p.bearing)
        {
            return Err(Fault::BadFrame);
        }
        self.points[self.n] = p;
        self.n += 1;
        Ok(())
    }
    pub fn points(&self) -> &[Polar] {
        &self.points[..self.n]
    }
    pub fn edge_hint(&self) -> i8 {
        self.hint
    }
    /// A missing image or two similar candidates produce no correction.
    pub fn associate(&self, forecast: Polar, kind: Kind) -> Option<Polar> {
        let mut first = f64::INFINITY;
        let mut second = f64::INFINITY;
        let mut out = None;
        let (limit, range_gate) = if kind == Kind::Bin {
            (1.65, 0.27)
        } else {
            (1.32, 0.225)
        };
        for &p in self.points() {
            let dr = p.range - forecast.range;
            let da = angle(p.bearing - forecast.bearing);
            let cost = (dr / (0.05 + 0.040 * forecast.range)).powi(2) + (da / 0.17).powi(2);
            if p.range < 0.139
                || p.range > limit
                || dr.abs() > range_gate
                || da.abs() > 0.48
                || cost > 19.
            {
                continue;
            }
            if cost < first {
                second = first;
                first = cost;
                out = Some(p)
            } else if cost < second {
                second = cost
            }
        }
        if second < first + 0.8 {
            None
        } else {
            out
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Frame {
    pub serial: u64,
    pub kind: Kind,
    /// Seconds between request and exposure. The backend must provide a new frame.
    pub before: f64,
    /// Seconds from exposure to receipt. Both durations include all waiting.
    pub after: f64,
    pub detections: Detections,
}
impl Frame {
    pub fn validate(
        self,
        last: Option<u64>,
        expected: Kind,
        max_latency: f64,
    ) -> Result<(), Fault> {
        if self.kind != expected
            || last.is_some_and(|id| self.serial <= id)
            || !max_latency.is_finite()
            || !(0.0..=max_latency).contains(&self.before)
            || !(0.0..=max_latency).contains(&self.after)
            || self.before + self.after > max_latency
            || (self.kind == Kind::Bin && self.detections.points().len() > 1)
        {
            return Err(Fault::BadFrame);
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pixels_and_signs() {
        let c = Camera::example();
        let boxes = c.balls(&[(200., 60.), (420., 70.)]).unwrap();
        assert!(boxes.points()[0].bearing > 0. && boxes.points()[1].bearing < 0.);
        for a in [-0.1, 0.0, 0.1] {
            let half = (c.bin_radius / 0.8).asin();
            let l = c.cx - c.fx * (a + half).tan();
            let r = c.cx - c.fx * (a - half).tan();
            let b = c.bucket(l, r - l).unwrap().points()[0];
            assert!((b.range - 0.8).abs() < 1e-12 && (b.bearing - a).abs() < 1e-12);
        }
        assert_eq!(c.bucket(0., 300.).unwrap().edge_hint(), 1);
        assert_eq!(c.bucket(0., 640.).unwrap().edge_hint(), 0);
        assert_eq!(c.balls(&[(12., 80.), (611., 72.)]).unwrap().edge_hint(), 0);
    }
    #[test]
    fn ambiguous_candidates() {
        let p = Polar {
            range: 0.67,
            bearing: 0.1,
        };
        let mut q = p;
        q.bearing += 0.01;
        let v = Detections::from_slice(&[p, q], 0).unwrap();
        assert_eq!(v.associate(p, Kind::Ball), None);
        q.range = 1.15;
        let v = Detections::from_slice(&[q, p], 0).unwrap();
        assert_eq!(v.associate(p, Kind::Ball), Some(p));
        assert!(Detections::from_slice(&[p; 11], 0).is_err());
        q.bearing = f64::NAN;
        assert!(Detections::from_slice(&[q], 0).is_err());
    }
    #[test]
    fn stale_or_delayed() {
        let mut f = Frame {
            serial: 5,
            kind: Kind::Bin,
            before: 0.02,
            after: 0.15,
            detections: Detections::default(),
        };
        assert!(f.validate(None, Kind::Bin, 0.24).is_ok());
        assert!(f.validate(Some(5), Kind::Bin, 0.24).is_err());
        assert!(f.validate(None, Kind::Ball, 0.24).is_err());
        f.after = 0.225;
        assert!(f.validate(None, Kind::Bin, 0.24).is_err());
    }
}

/// Extrinsics of a rectified, level camera in the chassis frame.
/// Positive x is forward, y is left, and yaw is counterclockwise in radians.
#[derive(Clone, Copy, Debug, Default)]
pub struct Mount {
    pub forward: f64,
    pub left: f64,
    pub yaw: f64,
}
impl Mount {
    pub fn validate(self) -> Result<Self, Fault> {
        if !(-0.20..=0.20).contains(&self.forward)
            || !(-0.15..=0.15).contains(&self.left)
            || !(-0.60..=0.60).contains(&self.yaw)
        {
            return Err(Fault::Calibration);
        }
        Ok(self)
    }
    pub fn from_optical(self, z: Polar) -> Result<Polar, Fault> {
        self.validate()?;
        if !z.range.is_finite() || z.range <= 0. || !z.bearing.is_finite() {
            return Err(Fault::BadFrame);
        }
        let p = Point::new(self.forward, self.left) + Point::polar(z.range, self.yaw + z.bearing);
        if p.norm() < 1e-6 || !p.norm().is_finite() {
            return Err(Fault::BadFrame);
        }
        Ok(Polar {
            range: p.norm(),
            bearing: p.arg(),
        })
    }
    pub fn to_optical(self, z: Polar) -> Result<Polar, Fault> {
        self.validate()?;
        if !z.range.is_finite() || z.range <= 0. || !z.bearing.is_finite() {
            return Err(Fault::BadFrame);
        }
        let p = Point::polar(z.range, z.bearing) - Point::new(self.forward, self.left);
        if p.norm() < 1e-6 || !p.norm().is_finite() {
            return Err(Fault::BadFrame);
        }
        Ok(Polar {
            range: p.norm(),
            bearing: angle(p.arg() - self.yaw),
        })
    }
    pub fn map(self, mut boxes: Detections) -> Result<Detections, Fault> {
        self.validate()?;
        if self.forward == 0. && self.left == 0. && self.yaw == 0. {
            return Ok(boxes);
        }
        for z in &mut boxes.points[..boxes.n] {
            *z = self.from_optical(*z)?
        }
        Ok(boxes)
    }
}

#[cfg(test)]
mod mount_tests {
    use super::*;
    #[test]
    fn convert_rectified_camera() {
        for forward in [-0.02, 0.0, 0.06] {
            for bearing in [-0.08, 0.0, 0.08] {
                let cam = Camera::example();
                let m = Mount {
                    forward,
                    left: 0.014,
                    yaw: 0.03,
                };
                let q = Polar {
                    range: 0.425,
                    bearing,
                };
                let s = m.to_optical(q).unwrap();
                let cx = cam.cx - cam.fx * s.bearing.tan();
                let w = cam.fx * cam.ball_diameter / (s.range * s.bearing.cos());
                let raw = cam.balls(&[(cx, w)]).unwrap();
                let got = m.map(raw).unwrap().points()[0];
                assert!((q.range - got.range).abs() < 1e-12);
                assert!((q.bearing - got.bearing).abs() < 1e-12);
            }
        }
    }
    #[test]
    fn invisible_and_invalid() {
        let m = Mount {
            forward: 0.06,
            left: 0.01,
            yaw: 0.01,
        };
        assert!(m
            .map(Camera::example().bucket(0., 640.).unwrap())
            .unwrap()
            .points()
            .is_empty());
        assert!(Mount { yaw: f64::NAN, ..m }
            .map(Detections::default())
            .is_err());
        assert!(m
            .from_optical(Polar {
                range: -0.4,
                bearing: 0.
            })
            .is_err());
    }
}
