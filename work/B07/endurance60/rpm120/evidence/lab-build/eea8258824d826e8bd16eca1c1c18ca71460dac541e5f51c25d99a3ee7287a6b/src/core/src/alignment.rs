//! Geometry for the last approach and for sightings with one missing edge.
//! These are changes to the commanded aim point. The real pickup location,
//! observation, EKF landmark and arm acceptance window never move.
use super::Options;
use crate::{
    geom::{Point, Polar},
    Fault, GRIP,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alignment {
    /// Bias the final aim inside the existing grip window to keep the ball visible.
    pub center_ball: bool,
    /// Reduce the search angle for a nearby red bucket or a direction reversal.
    pub frame_bin: bool,
}

impl Alignment {
    pub const AXIAL: Self = Self {
        center_ball: false,
        frame_bin: false,
    };
    pub const CAMERA: Self = Self {
        center_ball: true,
        frame_bin: true,
    };
}

impl Options {
    /// Desired ball displacement relative to the original tool tip (forward, left).
    /// Conservative horizontal pinhole model. No correction is allowed beyond
    /// the mechanical window even when the image is still likely to be clipped.
    pub fn pickup_offset(self) -> Result<Point, Fault> {
        self.validate()?;
        if !self.alignment.center_ball {
            return Ok(Point::default());
        }
        let cam = self.camera;
        let mount = self.mount;
        let half = 320.;
        let required = (cam.ball_diameter * 0.5 + 0.013) * cam.fx / half;
        let extra =
            (required + mount.forward - GRIP).clamp(0., 0.010_f64.min(0.43 * self.range_tolerance));
        let ray = mount.yaw + ((cam.cx - half) / cam.fx).atan();
        let desired = mount.left + (GRIP + extra - mount.forward) * ray.tan();
        let limit = GRIP * 0.050_f64.min(0.55 * self.bearing_tolerance);
        let lateral = (0.75 * desired).clamp(-limit, limit);
        Ok(Point::new(extra, lateral))
    }
}

#[derive(Default)]
pub(crate) struct BinSearch {
    last: Option<(i8, f64)>,
}
impl BinSearch {
    /// Use a bearing cue only to request a better view. Never update the
    /// filter from a cut-off silhouette or assume that the bucket was reached.
    pub(crate) fn turn(&mut self, opt: Options, target: Polar, hint: i8) -> Result<f64, Fault> {
        if !matches!(hint, -1 | 1) {
            return Err(Fault::BadFrame);
        }
        let sign = f64::from(hint);
        if !opt.alignment.frame_bin {
            return Ok(0.22 * sign);
        }
        let optical = opt.mount.to_optical(target)?;
        let cam = opt.camera.validate()?;
        let left = (cam.cx / cam.fx).atan();
        let right = ((640. - cam.cx) / cam.fx).atan();
        let radius = (cam.bin_radius / optical.range).clamp(0., 1.).asin();
        let gain = (optical.range / target.range).clamp(0.5, 1.);
        let margin = (0.5 * (left + right) - radius).max(0.) * gain;
        let mut step = (1.4 * margin).clamp(0.032, 0.22);
        if let Some((prev, mag)) = self.last {
            let cap = if hint == prev { 1.32 * mag } else { 0.5 * mag };
            step = step.min(cap.max(0.024));
        }
        self.last = Some((hint, step));
        Ok(sign * step)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mirrored_offsets_preserve_the_original_window() {
        for x in [0., 0.058, 0.085, 0.11] {
            let mut a = Options::example();
            a.mount.forward = x;
            a.mount.left = 0.010;
            a.mount.yaw = 0.030;
            a.camera.cx = 327.;
            let p = a.pickup_offset().unwrap();
            assert!(p.y > 0. && p.x >= 0.);
            let t = Point::new(GRIP, 0.) + p;
            assert!(
                (t.norm() - GRIP).abs() < a.range_tolerance && t.arg().abs() < a.bearing_tolerance
            );
            a.mount.left *= -1.;
            a.mount.yaw *= -1.;
            a.camera.cx = 313.;
            let q = a.pickup_offset().unwrap();
            assert!((p.y + q.y).abs() < 1e-12 && p.x == q.x);
            a.alignment = Alignment::AXIAL;
            assert_eq!(a.pickup_offset().unwrap(), Point::default());
        }
        assert_eq!(
            Options::example().pickup_offset().unwrap(),
            Point::default()
        );
    }
    #[test]
    fn short_return_does_not_oscillate_at_full_stride() {
        let mut a = Options::example();
        a.mount.forward = 0.055;
        let q = Polar {
            range: 0.39,
            bearing: 0.09,
        };
        let mut seek = BinSearch::default();
        let z = seek.turn(a, q, -1).unwrap();
        assert!(z < -0.032 && z > -0.12);
        let t = seek.turn(a, q, 1).unwrap();
        assert!((t + z * 0.5).abs() < 1e-10);
        assert!(seek.turn(a, q, 0).is_err());
        let far = Polar {
            range: 1.,
            bearing: 0.2,
        };
        assert_eq!(BinSearch::default().turn(a, far, 1).unwrap(), 0.22);
        a.alignment = Alignment::AXIAL;
        assert_eq!(seek.turn(a, q, -1).unwrap(), -0.22);
    }
}
