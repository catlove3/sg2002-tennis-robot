//! Calibrated stop selection and bounded recovery for counted-wheel replay.
//! No collision oracle, target ID, or image visibility flag is an input.
use super::Options;
use crate::{counted::Counted, course::Kind, geom::Polar, sphere::SphereCamera, Fault, GRIP};

/// Delays start only after terminal confirmation (and any final feed).
/// A backend still has to return Held or Opened. The last drop ends on
/// the receipt, without charging the return to the next pickup posture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArmTimes {
    pub pickup_s: f64,
    pub release_s: f64,
    pub reset_s: f64,
}

impl ArmTimes {
    /// Public race waits used in R116. The stationary observation interval
    /// already includes the brake hold. This is a budget, not a measurement.
    pub const RACE: Self = Self {
        pickup_s: 3.70,
        release_s: 0.50,
        reset_s: 0.10,
    };

    fn validate(self) -> Result<(), Fault> {
        if !(0.01..=15.).contains(&self.pickup_s)
            || !(0.01..=15.).contains(&self.release_s)
            || !(0.0..=15.).contains(&self.reset_s)
            || self.release_s + self.reset_s > 15.
        {
            return Err(Fault::Calibration);
        }
        Ok(())
    }

    pub fn seconds(self, kind: Kind, ball: usize) -> Result<f64, Fault> {
        self.validate()?;
        if !(1..=10).contains(&ball) {
            return Err(Fault::Course);
        }
        Ok(match kind {
            Kind::Ball => self.pickup_s,
            Kind::Bin if ball == 10 => self.release_s,
            Kind::Bin => self.release_s + self.reset_s,
        })
    }
}

/// Opt-in. The counted policy controls the pre-feed settling check and the
/// extent of a single reverse-and-reacquire attempt after a direct approach.
/// A missing speed limit disables only the *post*-feed wheel speed check.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Adaptive {
    pub motion: Counted,
    pub arm: ArmTimes,
    pub feed_limit_m_s: Option<f64>,
}

impl Adaptive {
    pub fn validate(self) -> Result<(), Fault> {
        self.motion.validate()?;
        self.arm.validate()?;
        if self
            .feed_limit_m_s
            .is_some_and(|s| !(0.001..=0.010).contains(&s))
        {
            return Err(Fault::Calibration);
        }
        Ok(())
    }

    pub(super) fn preview(
        self,
        opt: Options,
        camera: SphereCamera,
        top: f64,
        guarded: bool,
    ) -> Result<bool, Fault> {
        self.validate()?;
        if !top.is_finite()
            || top <= 0.
            || guarded && !self.feed_limit_m_s.is_some_and(|v| v <= 0.005)
        {
            return Err(Fault::Calibration);
        }
        let lens = camera.lens;
        if lens.fx != opt.camera.fx
            || lens.cx != opt.camera.cx
            || lens.ball_diameter != opt.camera.ball_diameter
        {
            return Err(Fault::Calibration);
        }
        let at_grip = opt.mount.to_optical(Polar {
            range: GRIP,
            bearing: 0.,
        })?;
        let visible = camera.vertical_fraction(at_grip)?;
        Ok((!guarded && top > 0.27) || visible < 0.40)
    }
}

/// Only after the four accepted pre-feed exposures and a measured stop.
/// This is an odometry prediction relative to their fixed mark, never an
/// independent detection. A missing or out-of-bounds estimate aborts the leg.
pub(super) fn feed_turn(target: Polar) -> Result<Option<f64>, Fault> {
    check_feed(target, 0.240)?;
    Ok((target.bearing.abs() > 0.075).then_some(0.95 * target.bearing))
}

pub(super) fn check_feed(target: Polar, max_bearing: f64) -> Result<(), Fault> {
    if !(0.0..=max_bearing).contains(&target.bearing.abs())
        || !(0.0..=0.024).contains(&(target.range - GRIP).abs())
    {
        return Err(Fault::NoJawEvidence);
    }
    Ok(())
}

/// This counter only tells us when to look again. It can never pass
/// the pickup gate. Break the sequence on a stale exposure or any nearby
/// detection, including ambiguous ones, and reset it after every motion.
#[derive(Default)]
pub(super) struct Missing {
    consecutive: u8,
    previous: Option<f64>,
}
impl Missing {
    pub(super) fn observe(&mut self, t: f64, points: &[Polar]) {
        if !t.is_finite()
            || self
                .previous
                .is_some_and(|old| t <= old || t - old > 0.240 + 1e-9)
        {
            *self = Self::default();
        }
        if !t.is_finite() {
            return;
        }
        self.previous = Some(t);
        if points
            .iter()
            .any(|z| z.range <= 0.32 && z.bearing.abs() <= 0.35)
        {
            self.consecutive = 0;
        } else {
            self.consecutive = self.consecutive.saturating_add(1);
        }
    }
    pub(super) fn retry(&self, elapsed: f64, estimate: Polar) -> bool {
        self.consecutive >= 3
            && (0.60 - 1e-9..=4.0).contains(&elapsed)
            && (0.135..=0.255).contains(&estimate.range)
            && estimate.bearing.abs() <= 0.24
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn correction_is_signed_and_bounded_and_needs_a_second_check() {
        let at = |bearing| Polar {
            range: GRIP,
            bearing,
        };
        for sign in [-1., 1.] {
            assert_eq!(feed_turn(at(sign * 0.075)), Ok(None));
            assert_eq!(feed_turn(at(sign * 0.240)), Ok(Some(sign * 0.240 * 0.95)));
            assert_eq!(feed_turn(at(sign * 0.241)), Err(Fault::NoJawEvidence));
            assert_eq!(check_feed(at(sign * 0.096), 0.096), Ok(()));
            assert_eq!(
                check_feed(at(sign * 0.097), 0.096),
                Err(Fault::NoJawEvidence)
            );
        }
        for bad in [
            at(f64::NAN),
            at(f64::INFINITY),
            Polar {
                range: GRIP + 0.025,
                bearing: 0.,
            },
            Polar {
                range: GRIP - 0.025,
                bearing: 0.,
            },
            Polar {
                range: f64::NAN,
                bearing: 0.,
            },
        ] {
            assert_eq!(feed_turn(bad), Err(Fault::NoJawEvidence));
            assert_eq!(check_feed(bad, 0.096), Err(Fault::NoJawEvidence));
        }
    }
    #[test]
    fn full_budget_is_independent_of_paid_image_waits() {
        let a = ArmTimes::RACE;
        let mut cost = 0.;
        for seq in 1..=10 {
            cost += a.seconds(Kind::Ball, seq).unwrap() + a.seconds(Kind::Bin, seq).unwrap();
        }
        assert!((cost - 42.9).abs() < 1e-10);
        assert_eq!(a.seconds(Kind::Bin, 10).unwrap(), 0.5);
        assert_eq!(a.seconds(Kind::Bin, 1).unwrap(), 0.6);
        assert_eq!(a.seconds(Kind::Ball, 0), Err(Fault::Course));
        assert_eq!(a.seconds(Kind::Bin, 11), Err(Fault::Course));
        for b in [
            ArmTimes {
                pickup_s: f64::NAN,
                ..a
            },
            ArmTimes { release_s: 0., ..a },
            ArmTimes { reset_s: -0.2, ..a },
            ArmTimes {
                release_s: 14.,
                reset_s: 2.,
                ..a
            },
        ] {
            assert_eq!(b.seconds(Kind::Ball, 1), Err(Fault::Calibration));
        }
    }
    #[test]
    fn retreat_needs_three_consecutive_observations_and_valid_odometry() {
        let mut loss = Missing::default();
        let p = Polar {
            range: 0.19,
            bearing: 0.,
        };
        loss.observe(0., &[]);
        loss.observe(0.15, &[]);
        assert!(!loss.retry(0.6, p));
        loss.observe(0.30, &[p, p]);
        loss.observe(0.45, &[]);
        loss.observe(0.60, &[]);
        assert!(!loss.retry(0.75, p));
        loss.observe(0.75, &[]);
        assert!(!loss.retry(0.59, p));
        assert!(loss.retry(0.75, p));
        assert!(!loss.retry(0.75, Polar { range: 0.28, ..p }));
        assert!(!loss.retry(
            0.75,
            Polar {
                bearing: -0.26,
                ..p
            }
        ));
        loss.observe(1.1, &[]);
        assert!(!loss.retry(1.25, p));
        loss.observe(1.25, &[]);
        loss.observe(1.40, &[Polar { range: 0.8, ..p }]);
        assert!(loss.retry(1.55, p));
        loss.observe(1.40, &[]);
        assert!(!loss.retry(1.55, p));
    }
}
