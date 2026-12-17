//! Local path shaping. Operates on a copy of the public field estimate only.
//! Scores are in metres of outside-wheel travel. Penalties vary continuously;
//! the independent evaluator still checks the complete swept trajectory.
use crate::{
    course::{Kind, Leg},
    driver::Estimate,
    geom::{angle, Point, Pose},
    preview::Look,
    tactics::tactics,
    world::Landmark,
};

#[derive(Clone, Copy, Default)]
struct Obstacle {
    centre: Point,
    clearance: f64,
}

struct Corridor {
    obstacles: [Obstacle; 12],
    count: usize,
    wall: f64,
}

impl Corridor {
    fn from(state: &Estimate, goal: Leg, seconds: f64, confidence: f64) -> Self {
        let mut obstacles = [Obstacle::default(); 12];
        let mut count = 0;
        let t = tactics();
        let w = &state.world;
        let look = -w.roll_s * (-seconds / w.roll_s).exp_m1();
        for id in (0..w.capacity())
            .map(Landmark::Ball)
            .chain((0..2).map(Landmark::Bin))
        {
            if goal.kind == id.kind()
                && id
                    == match goal.kind {
                        Kind::Ball => Landmark::Ball(goal.id),
                        Kind::Bin => Landmark::Bin(goal.id),
                    }
            {
                continue;
            }
            if let Some(q) = w.target(id) {
                let extra = match id {
                    Landmark::Ball(_) => 0.,
                    Landmark::Bin(_) => 0.110 - 0.0335,
                };
                obstacles[count] = Obstacle {
                    centre: w.frame.original(q.p + q.velocity * look),
                    clearance: t.corridor + extra + confidence * q.relative_sigma_m,
                };
                count += 1;
            }
        }
        Self {
            obstacles,
            count,
            wall: t.wall,
        }
    }

    fn risk(&self, points: &[Point]) -> f64 {
        let mut risk = 0.;
        // A straight segment's nearest point to a wall is an endpoint.
        for p in points {
            let distance = p.x.min(2.4 - p.x).min(p.y).min(2.4 - p.y);
            risk += (self.wall - distance).max(0.).powi(2);
        }
        for o in &self.obstacles[..self.count] {
            let distance = points.windows(2).fold(f64::INFINITY, |best, v| {
                best.min(o.centre.to_segment(v[0], v[1]))
            });
            risk += (o.clearance - distance).max(0.).powi(2);
        }
        risk
    }
}

/// Blend the nominal corner into the chord as far as the estimated corridor
/// allows. Time includes the pivot at the corner and the turn into this leg.
pub(crate) fn blend(
    state: &Estimate,
    via: Point,
    next: Leg,
    track: f64,
    top: f64,
    weight: f64,
    confidence: f64,
) -> Point {
    let start = state.pose();
    let end = next.nominal.p;
    let u = end - start.p;
    let r = via - start.p;
    let len = u.x * u.x + u.y * u.y;
    if len <= f64::EPSILON {
        return via;
    }
    let chord = start.p + u * ((r.x * u.x + r.y * u.y) / len).clamp(0., 1.);
    let passage = Corridor::from(state, next, r.norm() / top, confidence);
    let mut best = (f64::INFINITY, via);
    for i in 0..=16 {
        let b = via + (chord - via) * (i as f64 / 16.);
        let z = (b - start.p).arg();
        let w = (end - b).arg();
        // The final face angle is set by the contact point, not by the waypoint.
        let turn =
            angle(z - start.yaw).abs() + angle(w - z).abs() + angle(next.nominal.yaw - w).abs();
        let length = (b - start.p).norm() + (end - b).norm();
        let cost = length + 0.5 * track * turn + weight * passage.risk(&[start.p, b, end]) / track;
        if cost < best.0 {
            best = (cost, b);
        }
    }
    best.1
}

/// Model a constant-curvature steering phase followed by a tangent.
// The command builder keeps the outer wheel at top speed and caps the
// inside wheel reduction at 52/65. Wheel travel bounds angle authority.
fn steer(start: Pose, mark: Point, run: f64, track: f64) -> (Pose, Pose, f64) {
    let allowed = (run / track * (52. / 39.)).min(0.55);
    let mut theta = start.predict(mark).bearing.clamp(-allowed, allowed);
    for _ in 0..3 {
        let q = start.arc(run, theta);
        theta = (theta + q.predict(mark).bearing).clamp(-allowed, allowed);
    }
    (
        start.arc(run * 0.5, theta * 0.5),
        start.arc(run, theta),
        theta,
    )
}

/// Evaluate a small dynamic window on residual angle. The actual exposure
/// always replaces this rollout. No rollout authorises contact or pickup.
pub(crate) fn turn(
    state: &Estimate,
    leg: Leg,
    mark: Point,
    sight: Point,
    first: f64,
    look: Look,
    ramp: f64,
    weight: f64,
    confidence: f64,
) -> Point {
    let p = state.pose();
    let q = p.predict(mark);
    let room = (q.range - first).max(0.);
    let residual = angle(q.bearing - p.predict(sight).bearing);
    if room <= 0. || residual.abs() < 1e-8 {
        return sight;
    }
    let length = room.min(look.top * ramp);
    let corridor = Corridor::from(state, leg, room / look.top + look.frame, confidence);
    let mut best = (f64::INFINITY, sight);
    for i in 0..=6 {
        let delta = residual * i as f64 / 6.;
        let a = Pose {
            p: p.p,
            yaw: p.yaw + q.bearing - delta,
        };
        let (b, c, theta) = steer(a, mark, length, look.track);
        let d = c.arc(room - length, 0.);
        let optical = d.predict(mark);
        // Estimated distance cost of recovering an off-axis or clipped view.
        let error = (optical.range - first).abs() + first * optical.bearing.abs();
        let overflow = (optical.bearing.abs() - look.margin.max(0.)).max(0.);
        let hazard = corridor.risk(&[a.p, b.p, c.p, d.p]);
        let motor = 0.5 * look.track * ((q.bearing - delta).abs() + theta.abs());
        let benefit = look.top * look.brake() * (delta.abs() / residual.abs());
        let cost = motor - benefit + error + first * overflow + weight * hazard / look.track;
        if cost < best.0 {
            best = (cost, p.p + (mark - p.p).rotated(-delta));
        }
    }
    best.1
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mirrored_tangents_and_continuous_cost() {
        let p = Pose {
            p: Point::new(0.5, 0.5),
            yaw: 0.,
        };
        let (_, l, a) = steer(p, Point::new(1.5, 0.7), 0.19, 0.175);
        let (_, r, b) = steer(p, Point::new(1.5, 0.3), 0.19, 0.175);
        assert!(a > 0. && (a + b).abs() < 1e-10 && (l.p.y + r.p.y - 1.).abs() < 1e-10);
        let mut c = Corridor {
            obstacles: [Obstacle::default(); 12],
            count: 1,
            wall: 0.15,
        };
        c.obstacles[0] = Obstacle {
            centre: Point::new(1., 0.5),
            clearance: 0.2,
        };
        assert!(c.risk(&[p.p, Point::new(1.5, 0.5)]) > 0.);
        assert_eq!(c.risk(&[p.p, Point::new(1., 1.), Point::new(1.5, 0.5)]), 0.);
    }
}

/// Iterative learning of the repeatable part of the endpoint error.
/// State is reset on every attempt. Only a new accepted measurement can
/// update it. The next use is after a successful arm acknowledgement.
#[derive(Clone, Copy, Default)]
pub(crate) struct Correction {
    pub distance: f64,
    pub yaw: f64,
}
impl Correction {
    pub(crate) fn update(&mut self, d: f64, a: f64, k: f64, h: f64) {
        // Leaky integration to prevent persistence of a one-off association.
        self.distance = self.distance * (1. - 0.25 * k) + k * d;
        self.yaw = self.yaw * (1. - 0.25 * h) + h * a;
    }
}

#[test]
fn learning_is_local_and_disappears_at_zero_gain() {
    let mut c = Correction::default();
    c.update(0.01, 0.04, 0., 0.);
    assert_eq!(c.distance, 0.);
    assert_eq!(c.yaw, 0.);
    c.update(0.01, -0.04, 0.5, 0.5);
    assert_eq!(c.distance, 0.005);
    assert_eq!(c.yaw, -0.02);
    c.update(0., 0., 0.5, 0.5);
    assert!(c.distance < 0.005 && c.yaw.abs() < 0.02);
}
