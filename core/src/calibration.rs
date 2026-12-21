//! Monotone timing curves. The measured displacement includes the coast after
//! the stop command. An initial flat region represents the motor dead time.
use crate::Fault;

#[derive(Debug, Clone)]
pub struct Curve {
    time: Vec<f64>,
    travel: Vec<f64>,
    slope: Vec<f64>,
    tail: f64,
}
impl Curve {
    /// time in seconds, travel in metres divided by nominal wheel speed in m/s.
    /// For turns, travel means half the axle track times the absolute yaw in radians.
    pub fn new(time: &[f64], travel: &[f64]) -> Result<Self, Fault> {
        let n = time.len();
        if !(5..=64).contains(&n) || n != travel.len() || time[0] != 0. || travel[0] != 0. {
            return Err(Fault::Calibration);
        }
        let mut span = Vec::with_capacity(n - 1);
        let mut rate = Vec::with_capacity(n - 1);
        for i in 1..n {
            let dt = time[i] - time[i - 1];
            let ds = travel[i] - travel[i - 1];
            if !dt.is_finite()
                || dt < 1e-5
                || time[i] > 30.
                || !ds.is_finite()
                || ds < 0.
                || ds > time[i] + 0.25
            {
                return Err(Fault::Calibration);
            }
            rate.push(ds / dt);
            span.push(dt);
        }
        let tail = (travel[n - 1] - travel[n - 3]) / (time[n - 1] - time[n - 3]);
        if !(tail > 0.65 && tail < 1.35) {
            return Err(Fault::Calibration);
        }
        let mut slope = vec![0.; n];
        slope[0] = rate[0];
        slope[n - 1] = (3. * rate[n - 2]).min(tail);
        for i in 1..n - 1 {
            if rate[i - 1] > 0. && rate[i] > 0. {
                let a = 2. * span[i] + span[i - 1];
                let b = span[i] + 2. * span[i - 1];
                slope[i] = (a + b) / (a / rate[i - 1] + b / rate[i]);
            }
        }
        Ok(Self {
            time: time.to_vec(),
            travel: travel.to_vec(),
            slope,
            tail,
        })
    }
    fn hermite(&self, t: f64) -> (f64, f64) {
        let end = self.time.len() - 1;
        if t >= self.time[end] {
            return (
                self.travel[end] + (t - self.time[end]) * self.tail,
                self.tail,
            );
        }
        let i = self.time.partition_point(|x| *x <= t) - 1;
        let h = self.time[i + 1] - self.time[i];
        let u = (t - self.time[i]) / h;
        let a = self.travel[i];
        let b = h * self.slope[i];
        let y = self.travel[i + 1] - a;
        let c = 3. * y - h * self.slope[i + 1] - 2. * b;
        let d = -2. * y + h * self.slope[i + 1] + b;
        (
            a + u * (b + u * (c + u * d)),
            (b + u * (2. * c + 3. * d * u)) / h,
        )
    }
    pub fn sample(&self, t: f64) -> Result<f64, Fault> {
        if !(0.0..=30.).contains(&t) {
            return Err(Fault::InvalidMotion);
        }
        Ok(self.hermite(t).0)
    }
    /// Bracketed Newton iteration in one segment. A missed Newton step is
    /// replaced with bisection so it cannot cross the launch plateau.
    pub fn inverse(&self, y: f64) -> Result<f64, Fault> {
        if !y.is_finite() || y < 0. {
            return Err(Fault::InvalidMotion);
        }
        if y == 0. {
            return Ok(0.);
        }
        let end = self.time.len() - 1;
        if y >= self.travel[end] {
            let t = self.time[end] + (y - self.travel[end]) / self.tail;
            return if t <= 30. {
                Ok(t)
            } else {
                Err(Fault::InvalidMotion)
            };
        }
        let j = self.travel.partition_point(|x| *x <= y);
        let mut lo = self.time[j - 1];
        let mut hi = self.time[j];
        let mut t =
            lo + (hi - lo) * (y - self.travel[j - 1]) / (self.travel[j] - self.travel[j - 1]);
        for _ in 0..14 {
            let (v, d) = self.hermite(t);
            if (v - y).abs() < 1e-10 {
                return Ok(t);
            }
            if v < y {
                lo = t
            } else {
                hi = t
            }
            let step = if d > 1e-10 { t - (v - y) / d } else { -1. };
            t = if lo < step && step < hi {
                step
            } else {
                0.5 * (lo + hi)
            };
        }
        if (self.hermite(t).0 - y).abs() > 1e-5 {
            return Err(Fault::Calibration);
        }
        Ok(t)
    }
}

/// The akars example profile requests minimum speed 20 and PWM scale 65.
/// Keep integer truncation at BOTH boundaries. Signs are handled by the caller.
pub fn pwm(request: u8) -> Result<u8, Fault> {
    match request {
        0 => Ok(0),
        1..=100 => Ok(((20 + 80 * u16::from(request - 1) / 99) * 65 / 100) as u8),
        _ => Err(Fault::InvalidMotion),
    }
}
pub fn request_for_pwm(value: u8) -> Result<u8, Fault> {
    if value == 0 {
        return Ok(0);
    }
    if !(13..=65).contains(&value) {
        return Err(Fault::InvalidMotion);
    }
    let mut lo = 1;
    let mut hi = 100;
    while lo < hi {
        let m = (lo + hi) / 2;
        if pwm(m)? < value {
            lo = m + 1
        } else {
            hi = m
        }
    }
    if pwm(lo)? == value {
        Ok(lo)
    } else {
        Err(Fault::InvalidMotion)
    }
}

#[derive(Debug, Copy, Clone, Default)]
pub struct Pulse {
    /// Signed right wheel request. In a pivot the left wheel has opposite sign.
    pub request: i8,
    pub velocity: f64,
    pub seconds: f64,
    pub settled_metres: f64,
}

#[derive(Debug, Clone)]
pub struct Calibration {
    straight: Curve,
    pivot: Curve,
    per_pwm: f64,
    track: f64,
}
impl Calibration {
    /// Reproduce the original simulation with the reference turning track.
    pub fn new(straight: Curve, pivot: Curve, top_metres_s: f64) -> Result<Self, Fault> {
        Self::measured(straight, pivot, top_metres_s, crate::TRACK)
    }

    /// The track is the effective left/right wheel separation in metres
    /// inferred from ground motion, which can differ from mechanical width.
    /// Pivot curve ordinates must use this same track times the settled
    /// absolute heading change divided by twice the reference wheel speed.
    /// Do not scale the turn gain a second time in the response curve.
    pub fn measured(
        straight: Curve,
        pivot: Curve,
        top_metres_s: f64,
        track_metres: f64,
    ) -> Result<Self, Fault> {
        if !(0.12..=0.52).contains(&top_metres_s) || !(0.10..=0.35).contains(&track_metres) {
            return Err(Fault::Calibration);
        }
        Ok(Self {
            straight,
            pivot,
            per_pwm: top_metres_s / 65.,
            track: track_metres,
        })
    }
    pub fn track(&self) -> f64 {
        self.track
    }
    pub fn per_pwm(&self) -> f64 {
        self.per_pwm
    }
    pub fn top(&self) -> f64 {
        65. * self.per_pwm
    }
    /// Predicted settled distance (m) or signed heading (rad) of an isolated
    /// command. Low-speed linear scaling must be checked on held-out data.
    pub fn ground_motion(&self, request: i8, seconds: f64, pivot: bool) -> Result<f64, Fault> {
        let curve = if pivot { &self.pivot } else { &self.straight };
        let speed = f64::from(pwm(request.unsigned_abs())?) * self.per_pwm;
        let dist = curve.sample(seconds)? * speed * f64::from(request.signum());
        Ok(if pivot { 2. * dist / self.track } else { dist })
    }
    pub fn pulse(&self, metres: f64, pivot: bool) -> Result<Pulse, Fault> {
        if !metres.is_finite() {
            return Err(Fault::InvalidMotion);
        }
        let d = metres.abs();
        if d < if pivot { 0.0012 } else { 0.00016 } {
            return Ok(Pulse::default());
        }
        let input = if d < 0.004 {
            1
        } else if d < 0.018 {
            30
        } else {
            100
        };
        let speed = f64::from(pwm(input)?) * self.per_pwm;
        let table = if pivot { &self.pivot } else { &self.straight };
        let t = (0.001 * (1000. * table.inverse(d / speed)?).round()).max(0.018);
        let request = if metres < 0. {
            -(input as i8)
        } else {
            input as i8
        };
        Ok(Pulse {
            request,
            velocity: speed.copysign(metres),
            seconds: t,
            settled_metres: (table.sample(t)? * speed).copysign(metres),
        })
    }
}

#[cfg(test)]
pub(crate) fn fixture() -> Calibration {
    let times = [0., 0.05, 0.10, 0.125, 0.18, 0.28, 0.7, 1.6, 2.8];
    let q = times.map(|s: f64| {
        let d = (s - 0.100).max(0.);
        d + 0.07 * (-d / 0.1).exp_m1()
    });
    let c = Curve::new(&times, &q).unwrap();
    Calibration::new(c.clone(), c, 0.208).unwrap()
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signed_and_invalid_turn_geometry() {
        let c = fixture();
        assert_eq!(c.track(), crate::TRACK);
        for t in [0.0, f64::NAN, f64::INFINITY, -0.175, 0.08, 0.45] {
            assert!(
                Calibration::measured(c.straight.clone(), c.pivot.clone(), c.top(), t).is_err()
            );
        }
        let mc = Calibration::measured(c.straight, c.pivot, 0.208, 0.175).unwrap();
        assert_eq!(mc.track(), 0.175);
        let a = mc.pulse(-mc.track() * 0.7, true).unwrap();
        let b = mc.pulse(mc.track() * 0.7, true).unwrap();
        assert_eq!(a.seconds, b.seconds);
        assert_eq!(a.request, -b.request);
    }
    #[test]
    fn all_reachable_pwms() {
        for i in 13..=65 {
            assert_eq!(pwm(request_for_pwm(i).unwrap()), Ok(i))
        }
        for i in [1, 12, 66, 255] {
            assert!(request_for_pwm(i).is_err())
        }
        assert_eq!(pwm(0), Ok(0));
        assert_eq!(pwm(100), Ok(65));
        assert_eq!(pwm(1), Ok(13));
        assert!(pwm(101).is_err());
    }
    #[test]
    fn invert_and_saturate() {
        let m = fixture();
        let c = &m.straight;
        assert_eq!(c.inverse(0.), Ok(0.));
        assert_eq!(c.sample(0.1), Ok(0.));
        let mut prev = 0.;
        for k in 1..=6000 {
            let t = k as f64 * 0.001;
            let x = c.sample(t).unwrap();
            assert!(x >= prev);
            if t > 0.100 {
                assert!((c.inverse(x).unwrap() - t).abs() < 2e-7)
            }
            prev = x;
        }
        assert_eq!(m.pulse(-0.001, true).unwrap().request, 0);
        assert!(m.pulse(-0.003, false).unwrap().settled_metres < 0.);
        assert_eq!(m.pulse(0.14, false).unwrap().request, 100);
        for x in [f64::NAN, f64::INFINITY, 93.] {
            assert!(m.pulse(x, true).is_err())
        }
    }
    #[test]
    fn invalid() {
        let t = [0., 1., 2., 3., 4.];
        for q in [
            [0.; 5],
            [0., 1., 0., 3., 4.],
            [0., 1., f64::NAN, 3., 4.],
            [0., 1., 1., 1., 1.],
        ] {
            assert!(Curve::new(&t, &q).is_err());
        }
        assert!(Curve::new(&[0., 0., 1., 2., 3.], &t).is_err());
        assert!(Curve::new(&t, &t[..4]).is_err());
        assert!(Curve::new(&t, &t).unwrap().sample(f64::NAN).is_err());
    }
}
