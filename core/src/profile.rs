//! Import a measured motion fit for offline replay. No actuators are present.
//! A valid file is not a certificate of accuracy: retain the source trials,
//! the JSON diagnostics and its profile_sha256 next to the generated profile.
use crate::{calibration::Calibration, calibration::Curve, motion::Response, Fault};

#[derive(Debug, Clone)]
pub struct MotionProfile {
    pub calibration: Calibration,
    start: f64,
    rise: f64,
    brake: f64,
}
impl MotionProfile {
    pub fn parse(input: &str) -> Result<Self, Fault> {
        if input.len() > 16384 || !input.is_ascii() {
            return Err(Fault::Calibration);
        }
        let mut it = input.lines();
        if it.next() != Some("route-motion-v1") {
            return Err(Fault::Calibration);
        }
        let mut next = |key: &str| -> Result<Vec<f64>, Fault> {
            let mut cols = it
                .next()
                .ok_or(Fault::Calibration)?
                .split_ascii_whitespace();
            if cols.next() != Some(key) {
                return Err(Fault::Calibration);
            }
            let mut v = Vec::with_capacity(17);
            for item in cols {
                if v.len() >= 64 {
                    return Err(Fault::Calibration);
                }
                let x = item.parse::<f64>().map_err(|_| Fault::Calibration)?;
                if !x.is_finite() {
                    return Err(Fault::Calibration);
                }
                v.push(x)
            }
            Ok(v)
        };
        let mut value = |key: &str| -> Result<f64, Fault> {
            match next(key)?.as_slice() {
                [v] => Ok(*v),
                _ => Err(Fault::Calibration),
            }
        };
        let speed = value("speed_m_s")?;
        let track = value("track_m")?;
        let start = value("start_s")?;
        let rise = value("rise_s")?;
        let brake = value("brake_effective_s")?;
        let drive = Curve::new(&next("drive_time_s")?, &next("drive_response_s")?)?;
        let turn = Curve::new(&next("turn_time_s")?, &next("turn_response_s")?)?;
        if it.next().is_some() {
            return Err(Fault::Calibration);
        }
        let p = Self {
            calibration: Calibration::measured(drive, turn, speed, track)?,
            start,
            rise,
            brake,
        };
        p.response(0.)?;
        Ok(p)
    }

    /// Change-to-change latency must be measured separately. The effective
    /// braking estimate already includes the delay from the stop request:
    /// do not add a second brake delay on top.
    pub fn response(&self, change_s: f64) -> Result<Response, Fault> {
        let response = Response {
            rise: self.rise,
            brake: self.brake,
            start: self.start,
            latch: change_s,
            brake_delay: 0.,
        };
        response.validate()?;
        Ok(response)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    const FILE:&str="route-motion-v1\nspeed_m_s 0.20\ntrack_m 0.175\nstart_s 0.02\nrise_s 0.1\nbrake_effective_s 0.05\ndrive_time_s 0 0.1 0.5 1 2\ndrive_response_s 0 0.04 0.45 0.95 1.95\nturn_time_s 0 0.1 0.5 1 2\nturn_response_s 0 0.04 0.45 0.95 1.95\n";
    #[test]
    fn imported_motion() {
        let p = MotionProfile::parse(FILE).unwrap();
        assert_eq!(p.calibration.track(), 0.175);
        let r = p.response(0.014).unwrap();
        assert_eq!(
            (r.start, r.rise, r.brake, r.brake_delay, r.latch),
            (0.02, 0.1, 0.05, 0., 0.014)
        );
        assert!(p.response(-0.010).is_err());
        assert!((p.calibration.ground_motion(100, 1., false).unwrap() - 0.19).abs() < 1.0e-10);
        assert!(
            (p.calibration.ground_motion(-100, 1., true).unwrap() + 0.38 / 0.175).abs() < 1.0e-10
        );
        assert_eq!(p.calibration.ground_motion(0, 0.040, false), Ok(0.));
        assert!(p.calibration.ground_motion(-128, 0.040, false).is_err());
        assert!(p.calibration.ground_motion(0, -0.001, true).is_err());
    }
    #[test]
    fn malformed_motion_is_not_a_fallback() {
        for (before, after) in [
            ("v1", "v2"),
            ("speed_m_s", "track_m"),
            ("0.20", "0.20 0.25"),
            ("0.175", "NaN"),
            ("0.1 0.5", "0.5 0.1"),
            ("0.04 0.45", "0.44 0.40"),
            ("0.95 1.95", "0.95"),
            ("0.02", "-1"),
            ("0.05", "0.90"),
            ("turn_time_s", ""),
            ("rise_s 0.1", "rise_s inf"),
        ] {
            assert!(
                MotionProfile::parse(&FILE.replacen(before, after, 1)).is_err(),
                "{before}"
            );
        }
        assert!(MotionProfile::parse(&(FILE.to_string() + "extra line\n")).is_err());
        assert!(MotionProfile::parse(&" ".repeat(17000)).is_err());
    }
}
