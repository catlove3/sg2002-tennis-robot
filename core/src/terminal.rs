//! Relative target servo for a terminal approach. Nominal distances are
//! overwritten by observations upstream. This only consumes wheel deltas.
use crate::{
    geom::{Point, Pose},
    Fault,
};

// A two-move finite-horizon regulator. With x forward and y left, the
// linearised line error at rest is y - integral((x - v*t) * yaw_rate(t)).
// Account for motor lag and the unpowered arc after the brake command.
// Retain only the first demand and re-solve at the next encoder sample.
fn finite_horizon(
    p: Point,
    omega: f64,
    brake: f64,
    speed: f64,
    time: f64,
    limit: f64,
    cost: f64,
) -> f64 {
    let tau = if brake > 0.105 { 0.135 } else { 0.080 };
    let at_brake = p.x - speed * time;
    let tail = brake * (at_brake - 0.5 * speed * brake);
    let kernel = |t: f64| {
        let x = at_brake + speed * t;
        let decay = (-t / tau).exp();
        let free = tau * ((x - speed * tau) * (1. - decay) + speed * t * decay) + decay * tail;
        let step = (x - 0.5 * speed * t) * t + tail - free;
        (free, step)
    };
    let (free, total) = kernel(time);
    let second = kernel(0.5 * time).1;
    let first = total - second;
    let y = p.y - free * omega;
    // Penalise both effort and an abrupt switch. The scalar bound is the
    // wheel differential that can actually be commanded at this speed.
    let l = (cost * p.norm()).powi(2);
    let aa = first * first + 2. * l;
    let bb = second * second + 2. * l;
    let ab = first * second - l;
    let r = first * y;
    let s = second * y;
    let det = aa * bb - ab * ab;
    if det <= f64::EPSILON {
        return 0.;
    }
    let u = (r * bb - s * ab) / det;
    let v = (s * aa - r * ab) / det;
    if u.abs() <= limit && v.abs() <= limit {
        return u;
    }
    // A convex quadratic on a rectangle attains a constrained minimum
    // on one of the four edges. Corner optima are included by clamping.
    let mut best = (f64::INFINITY, 0.);
    for k in [-limit, limit] {
        for (a, b) in [
            (k, ((s - ab * k) / bb).clamp(-limit, limit)),
            (((r - ab * k) / aa).clamp(-limit, limit), k),
        ] {
            let value =
                (y - first * a - second * b).powi(2) + l * (a * a + b * b + (b - a).powi(2));
            if value < best.0 {
                best = (value, a);
            }
        }
    }
    best.1
}

#[derive(Debug)]
pub(crate) struct Servo {
    target: Point,
    pose: Pose,
    track: f64,
}
impl Servo {
    pub(crate) fn new(range: f64, bearing: f64, track: f64) -> Result<Self, Fault> {
        if !(0.10..=3.5).contains(&range)
            || bearing.abs() > 0.55
            || !bearing.is_finite()
            || !(0.12..=0.25).contains(&track)
        {
            return Err(Fault::InvalidMotion);
        }
        Ok(Self {
            target: Point::polar(range, bearing),
            pose: Pose {
                p: Point::new(0., 0.),
                yaw: 0.,
            },
            track,
        })
    }
    pub(crate) fn levels(
        &mut self,
        travel: [f64; 2],
        speed: [f64; 2],
        brake: f64,
        top: f64,
        remaining: f64,
    ) -> [u8; 2] {
        let [l, r] = travel;
        self.pose = self.pose.arc((l + r) * 0.5, (r - l) / self.track);
        let [l, r] = speed;
        let lead = brake + crate::tuning::policy().aim;
        let end = self
            .pose
            .arc((l + r) * 0.5 * lead, (r - l) * lead / self.track);
        let err = end.predict(self.target);
        // Preserve top speed on the outside wheel. The endpoint regulator
        // still decides when both wheels must brake.
        let horizon = (remaining / top * crate::tuning::policy().horizon).clamp(0.085, 0.23);
        let policy = crate::preview::strategy();
        let delta = if policy.mpc > 0. {
            let p = (self.target - self.pose.p).rotated(-self.pose.yaw);
            let speed = 0.5 * (top + 0.5 * (l + r).max(0.));
            let limit = top / self.track * (50. / 65.);
            self.track
                * finite_horizon(
                    p,
                    (r - l) / self.track,
                    brake,
                    speed,
                    remaining / speed,
                    limit,
                    policy.mpc,
                )
        } else if policy.pursuit > 0. {
            let lead = policy.lookahead;
            let look = if lead > 0. {
                (lead * (0.5 * (l + r)).max(0.) + brake * top).min(err.range)
            } else {
                (policy.pursuit * top).min(err.range)
            };
            2. * top * self.track * err.bearing.sin() / look.max(f64::EPSILON)
        } else {
            err.bearing * self.track / horizon
        };
        let loss = (delta.abs() * 65. / top).round().min(50.) as u8;
        if delta > 0. {
            [65 - loss, 65]
        } else {
            [65, 65 - loss]
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn optimal_demand_accounts_for_coast_and_saturation() {
        for tail in [0.034, 0.122] {
            for t in [0.002, 0.08, 0.25, 0.39] {
                let choose =
                    |y, w| finite_horizon(Point::new(0.4, y), w, tail, 0.38, t, 1.65, 0.012);
                assert_eq!(choose(0., 0.), 0.);
                assert!(choose(0., 0.5) < 0.);
                assert!(choose(0.005, 0.) > 0.);
                assert!((choose(-0.02, -0.8) + choose(0.02, 0.8)).abs() < 1e-9);
                assert!(choose(1., 0.).abs() <= 1.65);
            }
        }
    }
    #[test]
    fn steering_symmetry_and_braking_lead() {
        let control = |a, s| {
            Servo::new(0.4, a, 0.175)
                .unwrap()
                .levels([0.; 2], s, 0.122, 0.48, 0.2)
        };
        assert_eq!(control(0., [0.3; 2]), [65, 65]);
        let [l, r] = control(0.08, [0.3; 2]);
        assert!(l < r);
        assert_eq!(control(-0.08, [0.3; 2]), [r, l]);
        let [l, r] = control(0.02, [0.15, 0.42]);
        assert!(l > r);
        assert!(Servo::new(0.5, f64::NAN, 0.175).is_err());
    }
}
