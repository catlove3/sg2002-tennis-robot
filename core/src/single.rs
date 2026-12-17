//! A surveyed red bin, one ball 1 m forward of the front edge.
//! Observations can refine the prior. The second bin and nine spare ball slots
//! are inactive. One-bin coordinates use the red bin as the origin.
use crate::{
    course::{Course, Kind, Leg},
    geom::{Point, Pose},
    Fault, DROP, GRIP,
};

impl Course {
    pub fn one_ball(start: Pose, front_m: f64, bin: Point) -> Result<Self, Fault> {
        if !front_m.is_finite()
            || front_m < 0.
            || !start.yaw.is_finite()
            || !start.p.norm().is_finite()
            || !bin.norm().is_finite()
        {
            return Err(Fault::Calibration);
        }
        let ball = start.p + Point::polar(1. + front_m, start.yaw);
        let approach = |from: Pose, kind, target: Point, stand, action| {
            let yaw = (target - from.p).arg();
            Leg {
                seq: 1,
                id: 0,
                via: false,
                kind,
                target,
                action,
                nominal: Pose {
                    p: target - Point::polar(stand, yaw),
                    yaw,
                },
            }
        };
        let pickup = approach(start, Kind::Ball, ball, GRIP, 2.2);
        let drop = approach(pickup.nominal, Kind::Bin, bin, DROP, 1.3);
        Ok(Self {
            start,
            red_known: true,
            balls: [ball; 10],
            bins: [bin; 2],
            legs: vec![pickup, drop],
        })
    }

    /// Only the initial pose and front overhang are supplied. There is
    /// no prior direction or range for the bin. The bin leg must survey it.
    pub fn find_red(start: Pose, front_m: f64) -> Result<Self, Fault> {
        let mut c = Self::one_ball(start, front_m, start.p)?;
        c.red_known = false;
        Ok(c)
    }

    pub fn single(&self) -> bool {
        self.legs.len() == 2
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::{Landmark, World};

    #[test]
    fn unknown_bucket_is_not_a_landmark_until_observed() {
        let start = Pose {
            p: Point::new(1.21, 2.03),
            yaw: -1.41,
        };
        let course = Course::find_red(start, 0.110).unwrap();
        assert!(course.check_launch().is_ok());
        let mut w = World::placed_course(&course).unwrap();
        assert!(w.target(Landmark::Bin(0)).is_none());
        let ray = crate::geom::Polar {
            range: 0.58,
            bearing: 0.19,
        };
        w.remove(0).unwrap();
        let before = w.frame.from_field(w.pose());
        w.locate_red(ray).unwrap();
        let after = w.frame.from_field(w.pose());
        assert!((before.p - after.p).norm() < 1e-12 && (before.yaw - after.yaw).abs() < 1e-12);
        assert!(
            (w.frame.origin - (start.p + Point::polar(ray.range, start.yaw + ray.bearing))).norm()
                < 1e-12
        );
        assert!(w.target(Landmark::Bin(0)).is_some());
        assert!(w.target(Landmark::Bin(1)).is_none());
        assert!(w.locate_red(ray).is_err());
    }

    #[test]
    fn exactly_one_bin_and_one_physical_ball() {
        let start = Pose {
            p: Point::new(1.2, 2.07),
            yaw: -std::f64::consts::FRAC_PI_2,
        };
        let red = Point::new(1.85, 1.17);
        let course = Course::one_ball(start, 0.11, red).unwrap();
        assert_eq!(course.legs().len(), 2);
        assert!(course.check_launch().is_ok());
        let mut w = World::placed_course(&course).unwrap();
        assert_eq!(w.capacity(), 1);
        assert!((w.target(Landmark::Ball(0)).unwrap().relative.range - 1.11).abs() < 1e-12);
        assert_eq!(w.target(Landmark::Bin(0)).unwrap().p, Point::default());
        assert!(w.target(Landmark::Bin(1)).is_none());
        assert!(w.target(Landmark::Ball(1)).is_none());
        w.remove(0).unwrap();
        assert!(w.target(Landmark::Ball(0)).is_none());
        assert!(Course::one_ball(start, f64::NAN, red).is_err());
    }
}

/// Bearings implied by clipped sides, stored as a circular interval.
/// A left clip tells us that the centre lies to the left, within one
/// visible half-width plus the possible angular radius. A right clip
/// gives the opposite half. Signed comparisons wrap continuously at pi.
#[derive(Default, Debug)]
pub(crate) struct RedSearch {
    range: Option<(f64, f64)>,
    missed: bool,
}

impl RedSearch {
    pub(crate) fn target(&mut self, heading: f64, hint: i8, half: f64) -> Option<f64> {
        use crate::geom::angle;
        if hint == 0 {
            // Exposure dropout can happen even on a centred bin. Check the
            // inferred centre once before continuing the global sweep.
            if !self.missed {
                self.missed = true;
                if let Some((a, _)) = self.range {
                    return Some(a);
                }
            }
            self.range = None;
            return None;
        }
        self.missed = false;
        let middle = angle(heading + f64::from(hint) * half);
        let mut next = (middle, half);
        if let Some((a, width)) = self.range {
            let delta = angle(a - middle);
            let lo = (-half).max(delta - width);
            let hi = half.min(delta + width);
            if hi > lo {
                next = (angle(middle + 0.5 * (lo + hi)), 0.5 * (hi - lo));
            }
        }
        self.range = Some(next);
        Some(next.0)
    }
}

#[test]
fn red_side_hints_cross_wrap_and_survive_one_dropout() {
    use crate::geom::angle;
    let mut s = RedSearch::default();
    let l = s.target(2.88, 1, 0.4).unwrap();
    assert!(angle(l - 3.28).abs() < 1e-12);
    let c = s.target(angle(3.32), -1, 0.4).unwrap();
    assert!(angle(c - 3.10).abs() < 1e-12);
    assert_eq!(s.target(c, 0, 0.4), Some(c));
    assert_eq!(s.target(c, 0, 0.4), None);
}

/// Ground intercept of the uppermost pixel. Downward pitch shortens the
/// visible range. Keep the high-clearance arm folded while translating.
pub(crate) fn probe_distance(
    lens: crate::sphere::SphereCamera,
    mount: crate::vision::Mount,
    maximum: f64,
) -> f64 {
    let down = lens.pitch - ((lens.cy - 0.5) / lens.fy).atan();
    if down <= 0. {
        return 0.;
    }
    let visible = mount.forward + lens.height / down.tan() + lens.lens.bin_radius;
    // Leave a forward footprint and bin radius inside the swept cone.
    maximum.min((visible - 0.163 - lens.lens.bin_radius).max(0.))
}

/// A short vertical stripe is a weak range indication. Use its two
/// horizontal tangencies for finding an observation point. They never
/// replace the new independent rim exposure needed for a release.
pub fn coarse_red(
    lens: crate::sphere::SphereCamera,
    mount: crate::vision::Mount,
    left: f64,
    width: f64,
) -> Result<crate::vision::Detections, Fault> {
    lens.validate()?;
    let (s, c) = lens.pitch.sin_cos();
    let mut projected = lens.lens;
    projected.fx *= c + s * (lens.cy - 0.5) / lens.fy;
    mount.map(projected.bucket(left, width)?)
}

/// Red observations made during the pickup. Coordinates remain in the
/// survey frame while the vehicle moves away from the exposure pose.
#[derive(Default, Debug)]
pub(crate) struct EnRoute {
    pub side: i8,
    pub centre: Option<Point>,
    precision: f64,
    pub clipped: Clip,
}

impl EnRoute {
    pub fn observe(&mut self, pose: Pose, red: crate::vision::Detections) {
        if red.edge_hint() != 0 {
            self.side = red.edge_hint();
        }
        if let [ray] = red.points() {
            let p = pose.p + Point::polar(ray.range, pose.yaw + ray.bearing);
            // The uncertainty of a width-based range increases with depth.
            let w = (0.014 + 0.042 * ray.range).powi(-2);
            let fused = if let Some(q) = self.centre {
                q + (p - q) * (w / (w + self.precision))
            } else {
                p
            };
            self.precision += w;
            self.centre = Some(fused);
        }
    }
}

#[test]
fn simultaneous_red_is_fixed_at_exposure() {
    let mut red = EnRoute::default();
    let p = Point::new(1.32, 1.45);
    for (y, yaw) in [(2.0, -1.55), (1.8, -1.47)] {
        let pose = Pose {
            p: Point::new(1.2, y),
            yaw,
        };
        red.observe(
            pose,
            crate::vision::Detections::from_slice(&[pose.predict(p)], 0).unwrap(),
        );
    }
    assert!((red.centre.unwrap() - p).norm() < 1e-12);
}

/// Test the two tangent directions to an inflated bin and intersect their
/// rays, also considering a pair of corners if the lines are nearly parallel.
/// A corner must have room for a pivot, including its rounded outer edge.
pub(crate) fn around(
    start: Pose,
    ball: Point,
    bin: Point,
    clearance: f64,
    track: f64,
) -> Result<Vec<Point>, Fault> {
    use crate::geom::angle;
    let goal = ball - Point::polar(GRIP, (ball - start.p).arg());
    if bin.to_segment(start.p, goal) >= clearance {
        return Ok(Vec::new());
    }
    let d = (start.p - bin).norm();
    let t = (ball - bin).norm();
    if d < clearance || t < clearance {
        return Err(Fault::Unconfirmed);
    }
    let mut winner = None;
    let mut best = f64::INFINITY;
    for sign in [-1., 1.] {
        let a = (start.p - bin).arg() + sign * (clearance / d).acos();
        let b = (ball - bin).arg() - sign * (clearance / t).acos();
        let mut arc = angle(b - a);
        if arc * sign < 0. {
            arc += sign * std::f64::consts::TAU;
        }
        for n in 1..=3 {
            let step = arc / f64::from(n);
            let radius = clearance / (0.5 * step).cos();
            if !radius.is_finite() || radius < clearance {
                continue;
            }
            let mut here = start;
            let mut score = 0.;
            let mut path = Vec::with_capacity(n as usize);
            for j in 0..n {
                let p = bin + Point::polar(radius, a + (f64::from(j) + 0.5) * step);
                let to = here.predict(p);
                if !p.inside(0.163)
                    || bin.to_segment(here.p, p) + 1e-9 < clearance
                    || ball.to_segment(here.p, p) < GRIP
                {
                    break;
                }
                score += to.range + 0.5 * track * to.bearing.abs();
                here = Pose {
                    p,
                    yaw: (p - here.p).arg(),
                };
                path.push(p);
            }
            if path.len() != n as usize || bin.to_segment(here.p, ball) + 1e-9 < clearance {
                continue;
            }
            let last = here.predict(ball);
            score += last.range + 0.5 * track * last.bearing.abs();
            if score < best {
                best = score;
                winner = Some(path);
            }
        }
    }
    winner.ok_or(Fault::Unconfirmed)
}

#[test]
fn tangent_path_skips_the_free_lane_and_goes_around_a_blocking_bin() {
    let start = Pose {
        p: Point::new(1.2, 2.07),
        yaw: -std::f64::consts::FRAC_PI_2,
    };
    let ball = Point::new(1.2, 0.96);
    assert!(around(start, ball, Point::new(0.71, 1.61), 0.30, 0.192)
        .unwrap()
        .is_empty());
    for x in [1.05, 1.2, 1.37] {
        let bin = Point::new(x, 1.61);
        let mut v = around(start, ball, bin, 0.30, 0.192).unwrap();
        assert!(!v.is_empty());
        v.insert(0, start.p);
        v.push(ball);
        assert!(v
            .windows(2)
            .all(|q| bin.to_segment(q[0], q[1]) > 0.30 - 1e-9));
    }
}

#[test]
fn launch_uses_the_commanded_motion_and_regards_only_active_objects() {
    let pose = Pose {
        p: Point::new(1.2, 2.07),
        yaw: -std::f64::consts::FRAC_PI_2,
    };
    let c = Course::one_ball(pose, 0.11, pose.arc(0.270, 0.).p).unwrap();
    assert_eq!(c.active_balls().len(), 1);
    assert_eq!(c.surveyed_bins().len(), 1);
    assert!(c.check_path(0.).is_ok());
    assert_eq!(c.check_launch(), Err(Fault::Course));
    let blind = Course::find_red(pose, 0.11).unwrap();
    assert!(blind.surveyed_bins().is_empty());
}

/// A cylinder can fill more than the field of view. One visible edge
/// determines a tangent line at known distance from its centre. Opposite
/// edges need not come from the same exposure or optical centre.
#[derive(Default, Debug)]
pub(crate) struct Clip {
    pub any: bool,
    edge: [Option<(Point, f64)>; 2],
}

impl Clip {
    pub fn turn(&self, half: f64) -> f64 {
        if self.edge[0].is_some() {
            -half
        } else {
            half
        }
    }
    pub fn measure(
        &mut self,
        pose: Pose,
        lens: crate::lens::Lens,
        px: [f64; 2],
    ) -> Result<Option<Point>, Fault> {
        let [left, right] = px;
        if !(0. <= left && left < right && right <= 640.) {
            return Err(Fault::BadFrame);
        }
        let o = lens.mount;
        let optical = pose.p + Point::new(o.forward, o.left).rotated(pose.yaw);
        let s = lens.sensor;
        let (sin, cos) = s.pitch.sin_cos();
        let fx = s.lens.fx * (cos + sin * (s.cy - 0.5) / s.fy);
        let r = s.lens.bin_radius;
        self.any = true;
        for (i, x) in px.into_iter().enumerate() {
            if x == 0. || x == 640. {
                continue;
            }
            let phi = pose.yaw + o.yaw + ((s.lens.cx - x) / fx).atan();
            let n = Point::new(-phi.sin(), phi.cos());
            let b = n.x * optical.x + n.y * optical.y + if i == 0 { -r } else { r };
            self.edge[i] = Some((n, b));
        }
        let [Some((a, b)), Some((c, d))] = self.edge else {
            return Ok(None);
        };
        let det = a.x * c.y - a.y * c.x;
        if det.abs() < 1e-9 {
            return Ok(None);
        }
        let centre = Point::new(b * c.y - d * a.y, d * a.x - b * c.x) * (1. / det);
        let delta = centre - optical;
        if delta.norm() > r
            && delta.x * a.y - delta.y * a.x > 0.
            && delta.x * c.y - delta.y * c.x > 0.
        {
            Ok(Some(centre))
        } else {
            Ok(None)
        }
    }
}

#[test]
fn opposite_clipped_edges_reconstruct_the_same_cylinder_after_motion() {
    let lens = crate::lens::Lens::default();
    let c = lens.sensor.lens;
    let centre = Point::new(1.49, 0.97);
    let mut track = Clip::default();
    for (i, (x, yaw)) in [(1., 0.32), (1.03, -0.36)].into_iter().enumerate() {
        let pose = Pose {
            p: Point::new(x, 1.),
            yaw,
        };
        let ray = pose.predict(centre);
        let d = (c.bin_radius / ray.range).asin();
        let column = |a: f64| (c.cx - c.fx * a.tan()).clamp(0., 640.);
        let x = [column(ray.bearing + d), column(ray.bearing - d)];
        assert_eq!(x[0] == 0., i == 1);
        assert_eq!(x[1] == 640., i == 0);
        let mark = track.measure(pose, lens, x).unwrap();
        if i == 0 {
            assert!(mark.is_none());
        } else {
            assert!((mark.unwrap() - centre).norm() < 1e-11);
        }
    }
    assert_eq!(
        track.measure(Pose::default(), lens, [f64::NAN, 64.]),
        Err(Fault::BadFrame)
    );
}

/// Maximum reverse travel along the current heading inside the inset field.
pub(crate) fn reverse_room(pose: Pose, inset: f64) -> f64 {
    let v = Point::polar(-1., pose.yaw);
    let axis = |x: f64, d: f64| {
        if d > 0. {
            (2.4 - inset - x) / d
        } else if d < 0. {
            (inset - x) / d
        } else {
            f64::INFINITY
        }
    };
    axis(pose.p.x, v.x).min(axis(pose.p.y, v.y)).max(0.)
}

#[test]
fn reverse_space_uses_both_walls() {
    let pose = Pose {
        p: Point::new(1.2, 2.07),
        yaw: -std::f64::consts::FRAC_PI_2,
    };
    assert!((reverse_room(pose, 0.163) - 0.167).abs() < 1e-10);
    let pose = Pose {
        p: Point::new(0.18, 2.07),
        yaw: -std::f64::consts::FRAC_PI_4,
    };
    assert!((reverse_room(pose, 0.163) - 0.017 * 2f64.sqrt()).abs() < 1e-10);
}

/// Remaining turn fraction permitted by the clearance of the path segment.
/// The arc must spend its lateral error before it reaches the first exposure.
pub(crate) fn arc_fraction(pose: Pose, ball: Point, bin: Point, spare: f64, lead: f64) -> f64 {
    let stop = ball - Point::polar(GRIP, (ball - pose.p).arg());
    let room = bin.to_segment(pose.p, stop) - 0.215 - spare;
    (room / lead.max(f64::EPSILON)).clamp(0., 1.)
}

/// Required stand-off for the low, open gripper. The future tool sweeps
/// a segment from the axle to a 210 mm tip. A bin on the far side of
/// the ball may constrain its final reach even in a free driving lane.
pub(crate) fn tool_stand(pose: Pose, ball: Point, bin: Point, spare: f64, current: f64) -> f64 {
    let q = (bin - ball).rotated(-(ball - pose.p).arg());
    let size = 0.110 + 0.038 + spare;
    if q.x <= 0. || q.y.abs() >= size {
        return current;
    }
    let need = GRIP + (size * size - q.y * q.y).sqrt() - q.x;
    current.max(need.min(GRIP + 0.020))
}

#[test]
fn projected_tool_respects_side_clearance() {
    let p = Pose::default();
    let ball = Point::new(1., 0.);
    let direct = Point::new(1.17, 0.);
    let far = Point::new(1.17, 0.24);
    let behind = Point::new(0.40, 0.03);
    assert!((tool_stand(p, ball, direct, 0.03, 0.205) - 0.218).abs() < 1e-12);
    assert_eq!(tool_stand(p, ball, far, 0.03, 0.205), 0.205);
    assert_eq!(tool_stand(p, ball, behind, 0.03, 0.205), 0.205);
    assert_eq!(arc_fraction(p, ball, behind, 0.03, 0.12), 0.);
    assert_eq!(arc_fraction(p, ball, direct, 0.03, 0.12), 1.);
}

/// Keep survey exposures distinct from the transport's retry packet range.
/// The narrowest valid lens (200 px to the edge at fx=2000) needs up to
/// 22 sites and seven exposures per site. Leave ordinary keys unchanged.
pub(crate) fn ring_key(shot: u32) -> u32 {
    if shot < 120 {
        1900 + shot
    } else {
        1600 + (shot - 120)
    }
}

pub fn survey_key(key: u32) -> bool {
    (1600..1700).contains(&key) || (1800..2020).contains(&key)
}

#[test]
fn narrow_lens_does_not_alias_retry_or_correction_packets() {
    let half = (200f64 / 2000.).atan();
    let max_shots = 7 * (std::f64::consts::TAU / (3. * half)).ceil() as u32;
    let ids: std::collections::BTreeSet<_> = (0..max_shots).map(ring_key).collect();
    assert_eq!(ids.len(), max_shots as usize);
    assert!(ids.iter().all(|&k| survey_key(k) && k < 2020));
    assert!(!survey_key(1701));
    assert!(!survey_key(2020));
}
