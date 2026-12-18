//! Wheel dynamics for the controller. Only requested speeds, durations and
//! prior calibration enter the prediction. No simulator state is needed.
use crate::{
    calibration::{Calibration, Pulse},
    driver::Estimate,
    geom::{angle, sinc, Point, Pose},
    Fault,
};
const CHANNEL_SKEW: f64 = 0.0014;
pub(crate) const PIVOT_WAIT: f64 = 0.035;
const ITERATIONS: usize = 2;

#[derive(Debug, Clone, Copy)]
pub struct Response {
    pub rise: f64,
    pub brake: f64,
    pub start: f64,
    pub latch: f64,
    pub brake_delay: f64,
}
impl Response {
    pub fn validate(self) -> Result<(), Fault> {
        if !(0.01..=0.5).contains(&self.rise)
            || !(0.005..=0.4).contains(&self.brake)
            || !(0.0..=0.25).contains(&self.start)
            || !(0.0..=0.1).contains(&self.latch)
            || !(0.0..=0.12).contains(&self.brake_delay)
        {
            return Err(Fault::Calibration);
        }
        Ok(())
    }
    /// Synthetic conditions. A measured value must replace each on hardware.
    pub fn example(brake: f64, start: f64) -> Self {
        Self {
            rise: 0.100,
            brake,
            start,
            latch: 0.015,
            brake_delay: 0.,
        }
    }
    fn side(self, brake_split: f64, speed: &mut f64, target: f64, dt: f64) -> f64 {
        let prev = *speed;
        if target == 0. {
            *speed *= (-dt / self.brake).exp();
            return self.brake * (prev - *speed);
        }
        let down = if self.brake > brake_split {
            0.180
        } else {
            0.060
        };
        let tau = if prev.abs() > target.abs() || prev * target < 0. {
            down
        } else {
            self.rise
        };
        if prev * target < 0. {
            let zero = tau * (-prev / target).ln_1p();
            if zero < dt {
                *speed = target * (1. - (-(dt - zero) / self.rise).exp());
                return target * dt + tau * prev - self.rise * *speed;
            }
        }
        *speed = target + (prev - target) * (-dt / tau).exp();
        target * dt - tau * (*speed - prev)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Delta {
    xy: Point,
    dist: f64,
    turn: f64,
}
impl Delta {
    fn advance(&mut self, left: f64, right: f64, track: f64) {
        let d = 0.5 * (left + right);
        let a = (right - left) / track;
        self.xy = self.xy + Point::polar(d * sinc(0.5 * a), self.turn + 0.5 * a);
        self.dist += d;
        self.turn += a;
    }
    fn residual(self) -> Point {
        self.xy - Point::polar(self.dist * sinc(self.turn * 0.5), self.turn * 0.5)
    }
    fn compose(self, pose: Pose, f: &Estimate) -> Pose {
        let [drift, rot, scale] = f.bias();
        let mut next = pose.arc(
            self.dist * (1. + scale),
            self.turn * (1. + rot) + self.dist * drift,
        );
        next.p = next.p + self.residual().rotated(pose.yaw);
        next
    }
    pub(crate) fn apply(self, f: &mut Estimate) -> Result<(), Fault> {
        if self.dist.abs() + self.turn.abs() + self.xy.norm() < 1e-9 {
            return Ok(());
        }
        f.predict(self.dist, self.turn, self.residual())
    }
}

#[derive(Debug, Default, Copy, Clone)]
pub struct Cruise {
    pub left_pwm: u8,
    pub right_pwm: u8,
    pub seconds: f64,
}

#[derive(Default, Clone, Copy)]
pub(crate) struct Schedule {
    parts: [Cruise; 2],
    n: usize,
}
impl Schedule {
    fn push(&mut self, l: u8, r: u8, t: f64) -> Result<(), Fault> {
        if self.n >= 2
            || !(0.001..=24.).contains(&t)
            || !(13..=65).contains(&l)
            || !(13..=65).contains(&r)
        {
            return Err(Fault::InvalidMotion);
        }
        self.parts[self.n] = Cruise {
            left_pwm: l,
            right_pwm: r,
            seconds: t,
        };
        self.n += 1;
        Ok(())
    }
    pub(crate) fn parts(&self) -> &[Cruise] {
        &self.parts[..self.n]
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Rolling {
    counted: bool,
    par: Response,
    track: f64,
    vl: f64,
    vr: f64,
    l: f64,
    r: f64,
}
impl Rolling {
    pub(crate) fn set_brake(&mut self, brake: f64) -> Result<(), Fault> {
        let revised = Response { brake, ..self.par };
        revised.validate()?;
        self.par = revised;
        Ok(())
    }
    /// Only meaningful directly after an encoder update with speed estimation.
    pub(crate) fn measured_max(&self) -> Result<f64, Fault> {
        if !self.vl.is_finite() || !self.vr.is_finite() {
            return Err(Fault::BadFrame);
        }
        Ok(self.vl.abs().max(self.vr.abs()))
    }
    pub(crate) fn forward_pair(&self) -> bool {
        self.l > 0.
            && self.r > 0.
            && (0.005..=0.40).contains(&self.vl)
            && (0.005..=0.40).contains(&self.vr)
            && (self.vl - self.vr).abs() < 0.5 * self.track
    }
    pub(crate) fn new(par: Response, cal: &Calibration) -> Result<Self, Fault> {
        par.validate()?;
        Ok(Self {
            par,
            track: cal.track(),
            counted: false,
            vl: 0.,
            vr: 0.,
            l: 0.,
            r: 0.,
        })
    }
    pub(crate) fn with_counts(mut self, enabled: bool) -> Self {
        self.counted = enabled;
        self
    }
    /// Use shaft motion as the odometry input to the EKF. Preserve the
    /// issued targets: observed velocities are state, not future commands.
    pub(crate) fn observe(&mut self, obs: crate::encoder::Observed, velocity: bool) -> Delta {
        if velocity {
            [self.vl, self.vr] = obs.speed;
        }
        let mut d = Delta::default();
        d.advance(obs.travel[0], obs.travel[1], self.track);
        d
    }
    /// Compose short arcs in timestamp order before the EKF prediction.
    /// Summing two wheels over a whole turn followed by a straight drive
    /// gives the correct yaw but the wrong lateral displacement.
    pub(crate) fn observe_path(
        &mut self,
        tracker: &mut crate::encoder::Tracker,
        reading: crate::encoder::Reading,
        history: &[crate::encoder::Snapshot],
    ) -> Result<(Delta, [f64; 2]), Fault> {
        let mut change = Delta::default();
        let end = tracker.along(reading, history, |[l, r]| change.advance(l, r, self.track))?;
        [self.vl, self.vr] = end.speed;
        Ok((change, end.travel))
    }
    pub(crate) fn delayed_path(
        &mut self,
        tracker: &mut crate::encoder::Tracker,
        reading: crate::encoder::Reading,
        history: &[crate::encoder::Snapshot],
        frame: crate::vision::Frame,
    ) -> Result<(Delta, Delta, [f64; 2]), Fault> {
        let mut head = Delta::default();
        let mut tail = Delta::default();
        let end = tracker.at_exposure(
            reading,
            history,
            frame.before,
            frame.after,
            |early, [l, r]| {
                let d = if early { &mut head } else { &mut tail };
                d.advance(l, r, self.track);
            },
        )?;
        [self.vl, self.vr] = end.speed;
        Ok((head, tail, end.travel))
    }
    /// Predict the remaining motion under repeated braking from the most
    /// recent pair of shaft velocities. Does not advance the EKF clock.
    pub(crate) fn stopped_pose(&self, pose: Pose) -> Pose {
        let mut slow = self.par.brake > 0.15;
        if crate::preview::strategy().inertia {
            slow = crate::coast::long(slow);
        }
        let tail = if slow { 0.118 } else { 0.032 };
        pose.arc(
            0.5 * (self.vl + self.vr) * tail,
            (self.vr - self.vl) * tail / self.track,
        )
    }
    pub(crate) fn active(&self) -> bool {
        self.l != 0. || self.r != 0.
    }
    fn step(&mut self, d: &mut Delta, l: f64, r: f64, t: f64) {
        // Effective braking also includes coast between firmware ticks. In
        // the counted replay the two calibrated clusters are near 84/217 ms.
        let split = if self.counted { 0.150 } else { 0.065 };
        let left = self.par.side(split, &mut self.vl, l, t);
        let right = self.par.side(split, &mut self.vr, r, t);
        d.advance(left, right, self.track);
    }
    pub(crate) fn coast(&mut self, t: f64) -> Delta {
        let mut d = Delta::default();
        self.step(&mut d, 0., 0., t);
        d
    }
    pub(crate) fn pulse(&mut self, cmd: Pulse, pivot: bool, wait: f64) -> Delta {
        debug_assert!(!self.active());
        if cmd.request == 0 {
            return Delta::default();
        }
        let l = if pivot { -cmd.velocity } else { cmd.velocity };
        let r = cmd.velocity;
        let lag = if self.rolling_start() {
            self.par.latch
        } else {
            self.par.start
        };
        let cmd = self.retime(cmd);
        let mut d = self.coast(lag.min(cmd.seconds));
        let mut remain = (cmd.seconds - lag).max(0.);
        let mut i = 0;
        while remain > 1e-9 {
            let transient = (self.vl.abs() - self.vr.abs()).abs() > 1e-5
                || self.vl * l < 0.
                || self.vr * r < 0.;
            let step = if i < 6 && transient {
                remain.min(0.030)
            } else {
                remain
            };
            self.step(&mut d, l, r, step);
            remain -= step;
            i += 1;
        }
        self.step(&mut d, 0., 0., wait);
        d
    }
    fn phase(&mut self, d: &mut Delta, l: f64, r: f64, mut t: f64) {
        let mut i = 0;
        while t > 1e-9 {
            let transient = (self.vl - self.vr).abs() > 1e-6 || (l - r).abs() > 1e-6;
            let step = if i < 5 && transient { t.min(0.048) } else { t };
            self.step(d, l, r, step);
            t -= step;
            i += 1;
        }
    }
    // Distinguish resuming in motion from a cold start. Never subtract
    // startup time solely because one encoder still reports movement.
    fn rolling_start(&self) -> bool {
        self.counted
            && self.vl.abs().min(self.vr.abs()) > 0.006
            && self.par.start > self.par.latch + 0.030
    }
    pub(crate) fn retime(&self, mut cmd: Pulse) -> Pulse {
        if self.rolling_start() && cmd.request != 0 {
            cmd.seconds = (cmd.seconds - (self.par.start - self.par.latch)).max(0.018);
        }
        cmd
    }
    fn lag(&self) -> f64 {
        if self.active() || self.rolling_start() {
            self.par.latch
        } else {
            self.par.start
        }
    }
    pub(crate) fn drive(&mut self, c: Cruise, cal: &Calibration) -> Delta {
        let lag = self.lag();
        let mut d = Delta::default();
        let l = cal.per_pwm() * f64::from(c.left_pwm);
        let r = cal.per_pwm() * f64::from(c.right_pwm);
        self.phase(&mut d, self.l, self.r, lag);
        self.phase(&mut d, l, self.r, CHANNEL_SKEW);
        self.phase(&mut d, l, r, c.seconds - lag - CHANNEL_SKEW);
        self.l = l;
        self.r = r;
        d
    }
    pub(crate) fn hold(&mut self, time: f64) -> Delta {
        let mut d = Delta::default();
        self.phase(&mut d, self.l, self.r, time);
        d
    }
    pub(crate) fn stop(&mut self, wait: f64) -> Delta {
        if !self.active() {
            return Delta::default();
        }
        let mut d = Delta::default();
        self.phase(&mut d, self.l, self.r, self.par.brake_delay);
        self.phase(&mut d, 0., self.r, CHANNEL_SKEW);
        self.phase(&mut d, 0., 0., (wait - CHANNEL_SKEW).max(0.));
        self.l = 0.;
        self.r = 0.;
        d
    }

    /// Two local refinements of the predicted position of the virtual tool tip.
    pub(crate) fn aim(
        &self,
        f: &Estimate,
        lm: Point,
        stand: f64,
        cal: &Calibration,
        stop: bool,
    ) -> Result<(Pulse, Pulse), Fault> {
        if self.active() {
            return Err(Fault::InvalidMotion);
        }
        let target = f.pose().predict(lm);
        let wanted = (target.range - stand).max(if stop { -0.1 } else { 0. });
        let reach = target.range - wanted;
        let mut a = angle(target.bearing - 0.5 * f.bias()[0] * wanted);
        let mut d = wanted;
        for pass in 0..=ITERATIONS {
            let yaw = cal.pulse(f.compensated(a, true) * 0.5 * self.track, true)?;
            let go = cal.pulse(f.compensated(d, false), false)?;
            if pass == ITERATIONS {
                return Ok((yaw, go));
            }
            let mut pred = *self;
            let p = pred.pulse(yaw, true, PIVOT_WAIT).compose(f.pose(), f);
            let p = pred.pulse(go, false, 0.).compose(p, f);
            let p = pred.coast(1.10).compose(p, f);
            let e = (lm - p.p).rotated(-p.yaw) - Point::new(reach, 0.);
            let da = (e.y / target.range.max(0.2)).clamp(-0.25, 0.25);
            let dd = e.x.clamp(-0.08, 0.08);
            if da.abs() < 0.0008 && dd.abs() < 0.0004 {
                return Ok((yaw, go));
            }
            a = (a + da).clamp(-3.42, 3.42);
            d = (d + dd).clamp(if stop { -0.1 } else { 0. }, 3.5);
            if !stop && wanted < 0.001 {
                d = 0.
            }
        }
        Err(Fault::InvalidMotion)
    }

    /// Correct the heading while moving. One slower inside wheel is followed
    /// by an optional straight segment. No camera request happens in the solver.
    pub(crate) fn steer(
        &self,
        f: &Estimate,
        mark: Point,
        stand: f64,
        last: bool,
        cal: &Calibration,
    ) -> Result<Schedule, Fault> {
        let target = f.pose().predict(mark);
        let need = target.range - stand;
        let lag = self.lag();
        let min_first = 0.065_f64.max(lag + 0.037);
        let min_second = 0.065_f64.max(self.par.latch + 0.037);
        let top = cal.top();
        let mut a = f
            .compensated(
                angle(target.bearing - 0.5 * f.bias()[0] * need.max(0.)),
                true,
            )
            .clamp(-0.50, 0.50);
        let mut seconds = (f.compensated(need, false) - 0.5 * (self.vl + self.vr) * self.par.rise)
            / top
            + self.par.rise
            + if self.active() { 0. } else { lag }
            - if last {
                self.par.brake.min(0.125) + self.par.brake_delay
            } else {
                0.
            };
        if need <= 0.004 || seconds < min_first {
            return Ok(Schedule::default());
        }
        for pass in 0..=ITERATIONS {
            let mut cmd = Schedule::default();
            let t = 0.001 * (seconds * 1000.).round();
            if !t.is_finite() {
                return Err(Fault::InvalidMotion);
            }
            if t < min_first {
                return Ok(cmd);
            }
            let duration = crate::preview::strategy().turn_length;
            let ramp = if duration > 0. && !last {
                duration
            } else {
                0.51
            };
            let mut w =
                (ramp.max(a.abs() * self.track / (cal.per_pwm() * 50.))).clamp(min_first, t);
            if t < w + min_second || (!last && t < min_first + min_second) {
                w = t
            }
            if !last && w == t && t >= min_first + min_second {
                w = t - min_second
            }
            w = 0.001 * (1000. * w).round();
            let loss = (self.track * a.abs() / (cal.per_pwm() * w))
                .round()
                .clamp(0., 52.) as u8;
            if loss == 0 {
                cmd.push(65, 65, t)?;
            } else {
                let slow = 65 - loss;
                let (l, r) = if a > 0. { (slow, 65) } else { (65, slow) };
                cmd.push(l, r, w)?;
                if t > w + 0.0005 {
                    cmd.push(65, 65, t - w)?
                }
            }
            if pass == ITERATIONS {
                return Ok(cmd);
            }
            let mut p = f.pose();
            let mut pred = *self;
            for &c in cmd.parts() {
                p = pred.drive(c, cal).compose(p, f)
            }
            if last {
                let mut slow = self.par.brake > 0.15;
                if crate::preview::strategy().inertia {
                    slow = crate::coast::long(slow);
                }
                pred.par.brake = if slow { 0.122 } else { 0.034 };
                p = pred.stop(1.1).compose(p, f)
            }
            let e = (mark - p.p).rotated(-p.yaw) - Point::new(stand, 0.);
            if e.y.abs() < 0.0015 && e.x.abs() < 0.0005 {
                return Ok(cmd);
            }
            a = (a + (e.y / (target.range - 0.5 * top * w).max(0.17)).clamp(-0.24, 0.24))
                .clamp(-0.55, 0.55);
            seconds += (e.x / top).clamp(-0.36, 0.36);
        }
        Err(Fault::InvalidMotion)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::calibration::fixture;
    fn base() -> (Rolling, Estimate, Calibration) {
        (
            Rolling::new(Response::example(0.03, 0.10), &fixture()).unwrap(),
            Estimate::new(Pose {
                p: Point::new(0.8, 1.1),
                yaw: 0.,
            })
            .unwrap(),
            fixture(),
        )
    }
    #[test]
    fn cold_start_correction_requires_two_rolling_wheels() {
        let par = Response::example(0.084, 0.125);
        let cal = fixture();
        let original = cal.pulse(0.12, false).unwrap();
        let mut x = Rolling::new(par, &cal).unwrap();
        x.vl = 0.010;
        x.vr = -0.030;
        assert_eq!(x.retime(original).seconds, original.seconds);
        let mut x = x.with_counts(true);
        assert_eq!(x.lag(), par.latch);
        assert!((original.seconds - x.retime(original).seconds - 0.110).abs() < 1e-10);
        let short = Pulse {
            seconds: 0.025,
            ..original
        };
        assert_eq!(x.retime(short).seconds, 0.018);
        x.vr = 0.002;
        assert_eq!(x.lag(), par.start);
        assert_eq!(x.retime(original).seconds, original.seconds);
    }
    #[test]
    fn effective_track_scales_turns_but_not_straight_motion() {
        let times = [0., 0.05, 0.10, 0.20, 0.50, 1.00, 1.6, 2.0];
        let mut previous = 0.;
        let mut meters = None;
        for track in [0.160, 0.175, 0.192, 0.223] {
            let q = times.map(|t: f64| {
                let d = (t - 0.1).max(0.);
                d + 0.07 * (-d / 0.1).exp_m1()
            });
            let curve = crate::calibration::Curve::new(&times, &q).unwrap();
            let c = Calibration::measured(curve.clone(), curve, 0.208, track).unwrap();
            let mut rolling = Rolling::new(Response::example(0.03, 0.10), &c).unwrap();
            let (_, mut state, _) = base();
            let pose = state.pose();
            let (yaw, go) = rolling
                .aim(&state, pose.p + Point::polar(1., 1.5), 0.2, &c, true)
                .unwrap();
            assert!(yaw.seconds > previous);
            previous = yaw.seconds;
            rolling.pulse(yaw, true, 1.1).apply(&mut state).unwrap();
            assert!((state.pose().yaw - 1.5).abs() < 0.004);
            assert!((state.pose().p - pose.p).norm() < 1.0e-9);
            assert!(go.request > 0);
            let dist = rolling
                .pulse(c.pulse(0.13, false).unwrap(), false, 1.1)
                .dist;
            assert!((dist - 0.13).abs() < 0.002);
            if let Some(other) = meters {
                assert_eq!(dist, other);
            }
            meters = Some(dist);
        }
    }

    #[test]
    fn invert_at_an_angle() {
        let (mut x, mut f, c) = base();
        let mark = Point::new(1.8, 1.9);
        let (turn, go) = x.aim(&f, mark, 0.19, &c, true).unwrap();
        assert!(turn.request > 0 && go.request > 0);
        x.pulse(turn, true, PIVOT_WAIT).apply(&mut f).unwrap();
        x.pulse(go, false, 0.).apply(&mut f).unwrap();
        x.coast(1.1).apply(&mut f).unwrap();
        let u = f.pose().predict(mark);
        assert!(u.bearing.abs() < 0.03 && (u.range - 0.19).abs() < 0.005);
    }
    #[test]
    fn steer_and_stop() {
        let (mut x, mut f, c) = base();
        let mark = Point::new(1.94, 1.17);
        let cmds = x.steer(&f, mark, 0.27, true, &c).unwrap();
        assert_eq!(cmds.parts().len(), 2);
        assert!(cmds.parts()[0].left_pwm < 65);
        for &cmd in cmds.parts() {
            x.drive(cmd, &c).apply(&mut f).unwrap()
        }
        assert!(x.active());
        assert!(x.aim(&f, mark, 0.27, &c, true).is_err());
        x.stop(1.1).apply(&mut f).unwrap();
        assert!(!x.active());
        let u = f.pose().predict(mark);
        assert!((u.range - 0.27).abs() < 0.005 && u.bearing.abs() < 0.03);
    }
    #[test]
    fn response_guard() {
        assert!(Response::example(f64::NAN, 0.).validate().is_err());
        assert!(Response::example(0.001, -1.).validate().is_err());
        let (x, f, c) = base();
        assert!(x
            .steer(&f, f.pose().p, 0.19, true, &c)
            .unwrap()
            .parts()
            .is_empty());
    }
}
