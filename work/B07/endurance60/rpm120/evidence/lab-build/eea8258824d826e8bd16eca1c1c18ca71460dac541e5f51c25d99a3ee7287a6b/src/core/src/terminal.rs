//! Relative target servo for a terminal approach. Nominal distances are
//! overwritten by observations upstream. This only consumes wheel deltas.
use crate::{geom::{Point, Pose}, Fault};

#[derive(Debug)]
pub(crate) struct Servo {
    target: Point,
    pose: Pose,
    track: f64,
}
impl Servo {
    pub(crate) fn new(range: f64, bearing: f64, track: f64) -> Result<Self, Fault> {
        if !(0.10..=3.5).contains(&range) || bearing.abs() > 0.55 ||
            !bearing.is_finite() || !(0.12..=0.25).contains(&track) {
            return Err(Fault::InvalidMotion);
        }
        Ok(Self {
            target: Point::polar(range, bearing),
            pose: Pose { p: Point::new(0., 0.), yaw: 0. },
            track,
        })
    }
    pub(crate) fn levels(&mut self, travel: [f64;2], speed: [f64;2],
                         brake: f64, top: f64, remaining: f64) -> [u8;2] {
        let [l, r] = travel;
        self.pose = self.pose.arc((l+r)*0.5, (r-l)/self.track);
        let [l,r] = speed;
        let lead = brake + crate::tuning::policy().aim;
        let end = self.pose.arc((l+r)*0.5*lead, (r-l)*lead/self.track);
        let err = end.predict(self.target);
        // Preserve top speed on the outside wheel. The endpoint regulator
        // still decides when both wheels must brake.
        let horizon = (remaining / top * crate::tuning::policy().horizon).clamp(0.085, 0.23);
        let delta = err.bearing * self.track / horizon;
        let loss = (delta.abs()*65./top).round().min(50.) as u8;
        if delta > 0. { [65-loss,65] } else { [65,65-loss] }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn steering_symmetry_and_braking_lead() {
        let control = |a,s| Servo::new(0.4,a,0.175).unwrap()
            .levels([0.;2],s,0.122,0.48,0.2);
        assert_eq!(control(0.,[0.3;2]),[65,65]);
        let [l,r] = control(0.08,[0.3;2]);
        assert!(l < r);
        assert_eq!(control(-0.08,[0.3;2]), [r,l]);
        let [l,r] = control(0.02,[0.15,0.42]);
        assert!(l>r);
        assert!(Servo::new(0.5, f64::NAN,0.175).is_err());
    }
}
