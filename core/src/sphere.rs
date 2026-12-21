//! A calibrated sphere resting on a level plane. This path consumes sensor-space
//! detection boxes after letterbox reversal, never unrectified model coordinates.
//! Positive pitch points down. Return optical ground-plane coordinates before
//! applying Mount. All dimensions are in metres or pixels.
use crate::{
    geom::Polar,
    vision::{Camera, Detections, MAX_POINTS},
    Fault,
};

#[derive(Clone, Copy, Debug)]
pub struct SphereCamera {
    pub lens: Camera,
    pub rows: u16,
    pub fy: f64,
    pub cy: f64,
    pub height: f64,
    pub pitch: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Bounds {
    pub left: f64,
    pub right: f64,
    pub top: f64,
    pub bottom: f64,
}
impl Bounds {
    pub fn from_center(x: f64, y: f64, w: f64, h: f64) -> Self {
        Self {
            left: x - w / 2.,
            right: x + w / 2.,
            top: y - h / 2.,
            bottom: y + h / 2.,
        }
    }
    fn features(self) -> [f64; 4] {
        [
            (self.left + self.right) * 0.5,
            self.right - self.left,
            self.top,
            self.bottom,
        ]
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Policy {
    /// Require all four edges to be away from the sensor border.
    Complete,
    /// Invert the two horizontal tangent angles, even when rows are missing.
    Sides,
    /// Reproject cropped detections, leave complete silhouettes alone.
    Cropped,
    /// Use all four edges for all detections.
    Fused,
    /// Recover a sphere cut through its widest section from the visible cap.
    Cap,
    /// Use complete tangents where available and check a cap against the plane.
    Adaptive,
}

#[derive(Clone, Copy)]
struct Projection {
    bounds: Bounds,
    coverage: f64,
}

impl SphereCamera {
    pub fn validate(self) -> Result<Self, Fault> {
        self.lens.validate()?;
        let rows = self.rows as f64;
        if !matches!(self.rows, 360 | 480)
            || !(160.0..=2000.).contains(&self.fy)
            || !(0.25 * rows..=0.75 * rows).contains(&self.cy)
            || !(0.01..=0.5).contains(&self.height)
            || !(-0.4..=1.0).contains(&self.pitch)
        {
            return Err(Fault::Calibration);
        }
        Ok(self)
    }
    /// Fraction of the projected ball height inside the image. This is a
    /// geometric prediction, not a detector confidence or a sighting.
    pub fn vertical_fraction(self, z: Polar) -> Result<f64, Fault> {
        self.validate()?;
        if !z.range.is_finite() || z.range <= 0. || !z.bearing.is_finite() {
            return Err(Fault::BadFrame);
        }
        Ok(self
            .project([z.range * z.bearing.cos(), z.range * z.bearing.sin()])
            .map_or(0., |p| p.coverage.clamp(0., 1.)))
    }
    fn side_seed(self, bb: Bounds) -> [f64; 2] {
        let r = self.lens.ball_diameter * 0.5;
        let ray = |u: f64| ((self.lens.cx - u) / self.lens.fx).atan();
        let (l, t) = (ray(bb.left), ray(bb.right));
        let length = r / ((l - t) * 0.5).sin();
        let (sn, cs) = ((l + t) * 0.5).sin_cos();
        let (s, c) = self.pitch.sin_cos();
        [(length * cs - (self.height - r) * s) / c, length * sn]
    }

    // For a cut at row beta, A is the forward distance along the row plane,
    // and D the displacement normal to that plane, towards the missing part.
    // A*sin(delta) + D*cos(delta) = radius at the other vertical tangent.
    // The horizontal rays give rho/A = k where rho² + D² = radius².
    // Solve the larger positive root for A. The smaller one is behind the
    // apparent surface. If D <= 0, both side extrema are usually still visible.
    fn cap(self, b: Bounds, seed: [f64; 2], adaptive: bool) -> Option<[f64; 2]> {
        let top = b.top <= 2.;
        let bottom = b.bottom >= self.rows as f64 - 2.;
        if top == bottom {
            return Some(seed);
        }
        let (sign, v, far) = if bottom {
            (1., self.rows as f64, b.top)
        } else {
            (-1., 0., b.bottom)
        };
        let slope = sign * (v - self.cy) / self.fy;
        let beta = slope.atan();
        let delta = beta - (sign * (far - self.cy) / self.fy).atan();
        let (sd, cd) = delta.sin_cos();
        let r = self.lens.ball_diameter * 0.5;
        let f = self.lens.fx * (1. + slope * slope).sqrt();
        let (left, right) = (
            ((self.lens.cx - b.left) / f).atan(),
            ((self.lens.cx - b.right) / f).atan(),
        );
        let yaw = (left + right) * 0.5;
        let k = ((left - right) * 0.5).sin() / yaw.cos();
        if cd <= 0. || sd <= 0. || k <= 0. || k >= 1. {
            return None;
        }
        let a = r * sd * (1. + cd * (1. - k * k).sqrt()) / (sd * sd + (k * cd).powi(2));
        let d = (r - a * sd) / cd;
        if d <= 0. {
            return Some(seed);
        }
        let (s, c) = (beta + sign * self.pitch).sin_cos();
        let cap = [a * c - d * s, a * yaw.tan()];
        if cap[0] <= 0.018 || d >= 0.86 * r {
            return None;
        }
        let height = sign * (a * s + d * c) + r;
        let mismatch = (height - self.height).abs();
        if mismatch > 0.014 + 0.045 * cap[0] {
            return None;
        }
        if !adaptive {
            return Some(cap);
        }
        if let Some(fit) = self.fit(b, seed) {
            // Width information dominates a very shallow cut. On deeper cuts
            // prefer the ground constraint only if both estimates agree.
            let gap = (cap[0] - fit[0]).hypot(cap[1] - fit[1]);
            if gap > 0.022 {
                return None;
            }
            let trust = (0.75 * (1. - gap / 0.022)).max(0.);
            return Some([
                cap[0] + (fit[0] - cap[0]) * trust,
                cap[1] + (fit[1] - cap[1]) * trust,
            ]);
        }
        Some(cap)
    }

    #[cfg(test)]
    pub(crate) fn visible_bounds(self, xy: [f64; 2]) -> Option<Bounds> {
        self.project(xy).map(|p| p.bounds)
    }
    // Project individual tangent rays. If a horizontal extremum is beyond the
    // sensor, intersect the sphere with the boundary row's ray plane and take
    // the tangent to that smaller circle. This is independent of the conic
    // matrix used in the simulator.
    fn project(self, [x, y]: [f64; 2]) -> Option<Projection> {
        let r = 0.5 * self.lens.ball_diameter;
        if !(0.018..=6.0).contains(&x) || !y.is_finite() {
            return None;
        }
        let (s, c) = self.pitch.sin_cos();
        let (xx, yy, z) = (
            -y,
            (self.height - r) * c - x * s,
            x * c + (self.height - r) * s,
        );
        if z <= r + 0.002 {
            return None;
        }
        let rows = f64::from(self.rows);
        let (v0, v1) = (-self.cy / self.fy, (rows - self.cy) / self.fy);
        let mid = yy.atan2(z);
        let half = (r / yy.hypot(z)).asin();
        let (lo, hi) = ((mid - half).tan(), (mid + half).tan());
        if lo >= v1 || hi <= v0 {
            return None;
        }
        let yaw = xx.atan2(z);
        let width = (r / xx.hypot(z)).asin();
        let edge = |sign: f64| -> Option<f64> {
            let (sa, ca) = (yaw + sign * width).sin_cos();
            let depth = (xx * sa + z * ca) * ca;
            let row = yy / depth;
            let q = if row >= v0 && row <= v1 {
                sa / ca
            } else {
                let t = row.clamp(v0, v1);
                let n = (1. + t * t).sqrt();
                let d = (yy - t * z) / n;
                let a = (z + t * yy) / n;
                if a <= 0. || d.abs() > r + 1e-9 {
                    return None;
                }
                let radius = (r * r - d * d).max(0.).sqrt();
                let delta = (radius / xx.hypot(a)).asin();
                n * (xx.atan2(a) + sign * delta).tan()
            };
            Some(self.lens.cx + self.lens.fx * q)
        };
        let bounds = Bounds {
            left: edge(-1.)?,
            right: edge(1.)?,
            top: (self.cy + self.fy * lo).max(0.),
            bottom: (self.cy + self.fy * hi).min(rows),
        };
        let coverage = (bounds.bottom - bounds.top) / (self.fy * (hi - lo));
        (bounds.right > bounds.left && coverage.is_finite())
            .then_some(Projection { bounds, coverage })
    }

    // Two unknowns, four observations. Cropping is applied to the prediction,
    // so a field-of-view boundary is not treated as a ball tangent.
    fn fit(self, bb: Bounds, init: [f64; 2]) -> Option<[f64; 2]> {
        let target = bb.features();
        let residual = |xy: [f64; 2]| -> Option<([f64; 4], f64)> {
            let p = self.project(xy)?;
            let mut d = p.bounds.features();
            for i in 0..4 {
                d[i] -= target[i];
            }
            Some((d, d.iter().map(|v| v * v).sum()))
        };
        let r = 0.5 * self.lens.ball_diameter;
        let mut best = init;
        let mut error = f64::INFINITY;
        let mut offer = |xy| {
            if let Some((_, cost)) = residual(xy) {
                if cost < error {
                    best = xy;
                    error = cost
                }
            }
        };
        offer(init);
        // Either uncut vertical tangent supplies an independent initial range,
        // including the case where the full diameter is outside the image.
        for (v, sign) in [(bb.top, -1.), (bb.bottom, 1.)] {
            if v <= 1. || v >= self.rows as f64 - 1. {
                continue;
            }
            let (s, c) = (self.pitch + ((v - self.cy) / self.fy).atan()).sin_cos();
            if s.abs() < 0.015 {
                continue;
            }
            let x = ((self.height - r) * c + sign * r) / s;
            let z = x * self.pitch.cos() + (self.height - r) * self.pitch.sin();
            if z <= r {
                continue;
            }
            let y = (self.lens.cx - target[0]) * (z - r * r / z) / self.lens.fx;
            offer([x, y]);
        }
        if !error.is_finite() {
            return None;
        }
        for _ in 0..4 {
            if error < 1e-10 {
                break;
            }
            let (d, _) = residual(best)?;
            let eps = 1e-6;
            let dx = residual([best[0] + eps, best[1]])?.0;
            let dy = residual([best[0], best[1] + eps])?.0;
            let (mut xx, mut xy, mut yy, mut gx, mut gy) = (1e-4, 0., 1e-4, 0., 0.);
            for i in 0..4 {
                let u = (dx[i] - d[i]) / eps;
                let v = (dy[i] - d[i]) / eps;
                xx += u * u;
                xy += u * v;
                yy += v * v;
                gx += d[i] * u;
                gy += d[i] * v;
            }
            let det = xx * yy - xy * xy;
            if det <= 1e-10 * xx * yy {
                return None;
            }
            let sx = (xy * gy - yy * gx) / det;
            let sy = (xy * gx - xx * gy) / det;
            if sx.abs() + sy.abs() < 1e-7 {
                break;
            }
            let mut better = false;
            for scale in [1., 0.5, 0.25] {
                let q = [best[0] + scale * sx, best[1] + scale * sy];
                if let Some((_, c)) = residual(q) {
                    if c < error {
                        best = q;
                        error = c;
                        better = true;
                        break;
                    }
                }
            }
            if !better {
                break;
            }
        }
        let p = self.project(best)?;
        if p.coverage < 0.18 || error > (12. + target[1] * 0.05).powi(2) {
            return None;
        }
        Some(best)
    }
    /// Horizontal cuts give at most a turn direction. Never invent a range
    /// from a clipped horizontal span. Invalid inputs reject the entire frame.
    pub fn balls(self, boxes: &[Bounds], policy: Policy) -> Result<Detections, Fault> {
        self.decode_balls(boxes, policy, None)
    }
    /// Preserve the score of the *same* box through cropping and rejection.
    /// Scores are ordering information, not calibrated probabilities.
    pub fn scored_balls(
        self,
        boxes: &[Bounds],
        policy: Policy,
        scores: &[f32],
    ) -> Result<Detections, Fault> {
        if boxes.len() != scores.len() {
            return Err(Fault::BadFrame);
        }
        self.decode_balls(boxes, policy, Some(scores))
    }
    fn decode_balls(
        self,
        boxes: &[Bounds],
        policy: Policy,
        scores: Option<&[f32]>,
    ) -> Result<Detections, Fault> {
        self.validate()?;
        let rows = self.rows as f64;
        let mut pts = [Polar {
            range: 0.,
            bearing: 0.,
        }; MAX_POINTS];
        let mut count = 0;
        let mut left = false;
        let mut right = false;
        let mut noise_scale = [0.; MAX_POINTS];
        for (i, &b) in boxes.iter().enumerate() {
            if count >= MAX_POINTS {
                break;
            }
            if !(0.0..=640.).contains(&b.left)
                || !(b.left..=640.).contains(&b.right)
                || !(0.0..=rows).contains(&b.top)
                || !(b.top..=rows).contains(&b.bottom)
            {
                continue;
            }
            if b.right - b.left < 5. || b.bottom - b.top < 5. {
                continue;
            }
            if b.left <= 0. || b.right >= 640. {
                left |= b.left <= 0.;
                right |= b.right >= 640.;
                continue;
            }
            let cut = b.top <= 2. || b.bottom >= rows - 2.;
            if cut && policy == Policy::Complete {
                continue;
            }
            let seed = self.side_seed(b);
            let [x, y] = if cut && matches!(policy, Policy::Cap | Policy::Adaptive) {
                let Some(xy) = self.cap(b, seed, policy == Policy::Adaptive) else {
                    continue;
                };
                xy
            } else if policy == Policy::Fused || cut && policy == Policy::Cropped {
                let Some(xy) = self.fit(b, seed) else {
                    continue;
                };
                xy
            } else {
                seed
            };
            if x <= 0. || !x.is_finite() {
                continue;
            }
            pts[count] = Polar {
                range: x.hypot(y),
                bearing: y.atan2(x),
            };
            if let Some(scores) = scores {
                let s = if scores[i].is_finite() { scores[i].clamp(0., 1.) } else { 0.5 };
                let scale = 1. + 2. * (0.80 - s).max(0.);
                noise_scale[count] = scale * if cut { 1.5 } else { 1. };
            }
            count += 1;
        }
        let mut result = Detections::from_slice(&pts[..count], i8::from(left) - i8::from(right))?;
        result.noise_scale = noise_scale;
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cam(rows: u16, height: f64, pitch: f64) -> SphereCamera {
        let lens = Camera::example();
        SphereCamera {
            lens,
            rows,
            fy: lens.fx,
            cy: 0.5 * rows as f64,
            height,
            pitch: pitch.to_radians(),
        }
    }
    #[test]
    fn truncated_sphere_is_not_its_full_diameter() {
        let c = cam(360, 0.106, 13.);
        let p = c.project([0.135, 0.01]).unwrap();
        assert!((p.coverage - 0.399879).abs() < 2e-6);
        assert!(c
            .balls(&[p.bounds], Policy::Complete)
            .unwrap()
            .points()
            .is_empty());
        let z = c.balls(&[p.bounds], Policy::Sides).unwrap().points()[0];
        assert!((z.range * z.bearing.cos() - 0.135).abs() > 0.001);
        for policy in [
            Policy::Cropped,
            Policy::Fused,
            Policy::Cap,
            Policy::Adaptive,
        ] {
            let z = c.balls(&[p.bounds], policy).unwrap().points()[0];
            assert!((z.range * z.bearing.cos() - 0.135).abs() < 2e-6);
            assert!((z.range * z.bearing.sin() - 0.01).abs() < 2e-6);
        }
    }
    #[test]
    fn vertical_cap_does_not_need_precise_height() {
        let base = cam(360, 0.106, 8.);
        for y in [0.0, 0.012, -0.022] {
            let p = base.project([0.135, y]).unwrap();
            assert!(p.coverage < 0.25);
            for error in [0., 0.003, -0.004] {
                let observed = SphereCamera {
                    height: base.height + error,
                    ..base
                };
                let z = observed.balls(&[p.bounds], Policy::Cap).unwrap().points()[0];
                assert!((z.range * z.bearing.cos() - 0.135).abs() < 1e-9);
                assert!((z.range * z.bearing.sin() - y).abs() < 1e-9);
            }
        }
        let p = base.project([0.135, 0.01]).unwrap();
        let wrong = SphereCamera {
            height: 0.170,
            ..base
        };
        assert!(wrong
            .balls(&[p.bounds], Policy::Adaptive)
            .unwrap()
            .points()
            .is_empty());
    }
    #[test]
    fn top_cap_and_reversed_cuts() {
        let camera = cam(360, 0.065, 34.);
        let p = camera.project([0.104, -0.008]).unwrap();
        assert!(p.bounds.top == 0. && p.coverage < 0.5);
        let z = camera.balls(&[p.bounds], Policy::Cap).unwrap().points()[0];
        assert!((z.range * z.bearing.cos() - 0.104).abs() < 1e-9);
        assert!((z.range * z.bearing.sin() + 0.008).abs() < 1e-9);
    }
    #[test]
    fn synthetic_grid_recovery() {
        let mut n = 0;
        for rows in [360, 480] {
            for (h, a) in [(0.065, 8.), (0.106, 13.), (0.106, 20.), (0.124, 23.)] {
                let c = cam(rows, h, a);
                for x in [0.10, 0.135, 0.18, 0.26, 0.5, 0.8] {
                    for y in [-0.025, -0.01, 0., 0.01, 0.025] {
                        let Some(p) = c.project([x, y]) else { continue };
                        if p.coverage < 0.21 || p.bounds.left <= 0. || p.bounds.right >= 640. {
                            continue;
                        }
                        let z = c.balls(&[p.bounds], Policy::Fused).unwrap().points()[0];
                        let error =
                            (z.range * z.bearing.cos() - x).hypot(z.range * z.bearing.sin() - y);
                        assert!(
                            error < 0.00001,
                            "rows {rows} h {h} pitch {a} x {x} y {y}: {error}"
                        );
                        n += 1;
                    }
                }
            }
        }
        assert!(n > 140);
    }
    #[test]
    fn score_follows_the_box_that_survives_cropping() {
        let c = cam(480, 0.106, 13.);
        let side = Bounds::from_center(32., 130., 64., 96.);
        let centre = Bounds::from_center(300., 200., 64., 64.);
        let d = c
            .scored_balls(&[side, centre], Policy::Cap, &[0.95, 0.40])
            .unwrap();
        assert_eq!(d.points().len(), 1);
        assert_eq!(d.edge_hint(), 1);
        assert!((d.noise_scale[0] - 1.8).abs() < 1e-6);
        assert!(c.scored_balls(&[centre], Policy::Cap, &[]).is_err());
        assert!(c.scored_balls(&[centre], Policy::Cap, &[f32::NAN]).is_ok());
    }
    #[test]
    fn skips_malformed_boxes_and_keeps_valid_ones() {
        let c = cam(480, 0.106, 13.);
        let b = Bounds::from_center(32., 130., 64., 96.);
        let z = c.balls(&[b], Policy::Fused).unwrap();
        assert!(z.points().is_empty());
        assert_eq!(z.edge_hint(), 1);
        assert!(c
            .balls(
                &[Bounds {
                    right: f64::NAN,
                    ..b
                }],
                Policy::Fused
            )
            .unwrap()
            .points()
            .is_empty());
        assert!(c
            .balls(&[Bounds { bottom: 481., ..b }], Policy::Fused)
            .unwrap()
            .points()
            .is_empty());
        assert!(c.balls(&[b; 11], Policy::Fused).is_ok());
        assert!(cam(720, 0.106, 13.).validate().is_err());
        assert!(cam(480, 0.106, f64::NAN).validate().is_err());
    }
}
