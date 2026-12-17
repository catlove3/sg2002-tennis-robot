//! Joint EKF. All positions, velocities and their cross-covariances live in
//! the same midpoint frame. A ball sighting is fused once, even when it also
//! corrects yaw and wheel calibration.
use crate::{
    course::{Course, Kind},
    field::Baseline,
    geom::{angle, Point, Polar, Pose},
    wheels::Motion,
    Fault,
};

const BALLS: usize = 10;
const N: usize = 6 + 4 * BALLS;
type Row = [f64; N];
type Matrix = [Row; N];
const fn slot(i: usize) -> usize {
    6 + 4 * i
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Landmark {
    Bin(usize),
    Ball(usize),
}
impl Landmark {
    pub fn kind(self) -> Kind {
        match self {
            Self::Bin(_) => Kind::Bin,
            Self::Ball(_) => Kind::Ball,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Sight {
    pub kind: Kind,
    /// Ground-plane polar coordinates at the axle centre, positive to the left.
    pub z: Polar,
    pub range_sigma: f64,
    pub bearing_sigma: f64,
    /// Negative double log likelihood from independent image evidence.
    pub cost: f64,
    pub lens: Option<crate::lens::Lens>,
    pub pixel: Option<Point>,
    pub source: Option<usize>,
}
impl Sight {
    /// Initial geometric error budget inherited from V4. Replace with measured
    /// residuals for each lens, exposure and detector when available.
    pub fn new(kind: Kind, z: Polar) -> Self {
        let slope = if kind == Kind::Bin { 0.014 } else { 0.042 };
        Self {
            kind,
            z,
            range_sigma: 0.003 + 0.008 * z.range + slope * z.range.powi(2),
            bearing_sigma: 0.006,
            cost: 0.,
            lens: None,
            pixel: None,
            source: None,
        }
    }
    pub fn valid(self) -> bool {
        [self.z.range, self.range_sigma, self.bearing_sigma]
            .into_iter()
            .all(|v| v > 0. && v.is_finite())
            && self.z.bearing.is_finite()
            && self.cost.is_finite()
            && self.cost >= 0.
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Fix {
    pub ray: usize,
    pub source: usize,
    pub target: Landmark,
    pub nis: f64,
}
#[derive(Debug, Clone, Copy)]
pub struct Target {
    pub p: Point,
    pub velocity: Point,
    pub sigma: Point,
    pub last_seen_us: Option<u64>,
    pub relative: Polar,
    pub relative_sigma_m: f64,
}
#[derive(Debug, Clone, Copy, Default)]
struct Track {
    retired: bool,
    present: bool,
    seen: Option<u64>,
    anchor: Option<(Point, Point)>,
}
#[derive(Debug, Clone)]
pub struct World {
    pub frame: Baseline,
    // x,y,yaw, yaw/m, relative turn gain, relative forward gain; then x,y,vx,vy per ball
    x: Row,
    p: Matrix,
    balls: [Track; BALLS],
    capacity: usize,
    bins: [Option<u64>; 2],
    bin_count: usize,
    time_us: u64,
    /// Ground drag time constant and excitation of an observed ball.
    pub roll_s: f64,
    pub ball_noise: f64,
    /// Squared Mahalanobis gate for associating two-dimensional observations.
    pub association_gate: f64,
}
#[derive(Debug, Clone, Copy)]
struct Innovation {
    indices: [usize; 5],
    h: [[f64; 5]; 2],
    y: [f64; 2],
    inv: [[f64; 2]; 2],
    nis: f64,
    cost: f64,
}

impl World {
    /// Pose and ball priors here are already in the bin-centred frame.
    /// Empty priors allow detections to create tracks.
    pub fn new(frame: Baseline, pose: Pose, priors: &[Point]) -> Result<Self, Fault> {
        Self::initialize(frame, pose, priors, 2)
    }
    fn initialize(
        frame: Baseline,
        pose: Pose,
        priors: &[Point],
        bin_count: usize,
    ) -> Result<Self, Fault> {
        if !((frame.span > 0. || (bin_count <= 1 && frame.span == 0.))
            && frame.span.is_finite()
            && frame.angle.is_finite()
            && frame.origin.norm().is_finite())
            || priors.len() > BALLS
            || !(pose.p.norm().is_finite() && pose.yaw.is_finite())
            || priors.iter().any(|p| !p.norm().is_finite())
        {
            return Err(Fault::Calibration);
        }
        let mut s = Self {
            frame,
            x: [0.; N],
            p: [[0.; N]; N],
            balls: [Track::default(); BALLS],
            capacity: priors.len().max(1),
            bins: [None; 2],
            bin_count,
            time_us: 0,
            roll_s: 0.48,
            ball_noise: 0.035,
            association_gate: 25.,
        };
        s.x[..3].copy_from_slice(&[pose.p.x, pose.p.y, angle(pose.yaw)]);
        for (i, std) in [0.012_f64, 0.012, 0.026, 0.04, 0.02, 0.016]
            .into_iter()
            .enumerate()
        {
            s.p[i][i] = std.powi(2);
        }
        for (i, b) in priors.iter().enumerate() {
            let k = slot(i);
            s.balls[i].present = true;
            s.x[k] = b.x;
            s.x[k + 1] = b.y;
            for j in k..k + 2 {
                s.p[j][j] = 0.014_f64.powi(2);
                s.p[j + 2][j + 2] = 0.11_f64.powi(2);
            }
        }
        Ok(s)
    }
    pub fn from_course(c: &Course) -> Result<Self, Fault> {
        if c.single() {
            let frame = Baseline {
                origin: c.bins()[0],
                angle: c.start().yaw,
                span: 0.,
            };
            return Self::initialize(
                frame,
                frame.to_field(c.start()),
                &[frame.centred(c.balls()[0])],
                usize::from(c.red_known),
            );
        }
        let frame = Baseline::measure(*c.bins())?;
        Self::new(
            frame,
            frame.to_field(c.start()),
            &c.balls().map(|p| frame.centred(p)),
        )
    }
    /// Layout fixed by the organiser, with a small but nonzero velocity prior.
    /// Additional sightings can still establish rolling motion.
    pub fn placed_course(c: &Course) -> Result<Self, Fault> {
        let mut w = Self::from_course(c)?;
        w.ball_noise = 0.018;
        for i in 0..w.capacity {
            for j in slot(i) + 2..slot(i) + 4 {
                w.p[j][j] = 0.025_f64.powi(2);
            }
        }
        Ok(w)
    }
    pub(crate) fn searching(&self) -> bool {
        self.bin_count == 0
    }
    pub(crate) fn locate_red(&mut self, z: Polar) -> Result<(), Fault> {
        if !self.searching()
            || self.capacity != 1
            || self.balls[0].present
            || !(z.range.is_finite() && z.range > 0. && z.bearing.is_finite())
        {
            return Err(Fault::InvalidState);
        }
        // The sole ball is already in the gripper, so only the car has
        // a live position. Translation does not change physical odometry.
        let p = self.pose();
        let origin = p.p + Point::polar(z.range, p.yaw + z.bearing);
        self.frame.origin = self.frame.original(origin);
        self.x[0] -= origin.x;
        self.x[1] -= origin.y;
        self.bin_count = 1;
        // First observation defines the red origin. Do not consume the
        // same measurement twice as an independent pose correction.
        let variance = (0.014 + 0.042 * z.range).powi(2);
        self.p[0][0] += variance;
        self.p[1][1] += variance;
        self.bins[0] = Some(self.time_us);
        Ok(())
    }
    pub fn capacity(&self) -> usize {
        self.capacity
    }
    pub fn pose(&self) -> Pose {
        Pose {
            p: Point::new(self.x[0], self.x[1]),
            yaw: self.x[2],
        }
    }
    pub fn bias(&self) -> [f64; 3] {
        [self.x[3], self.x[4], self.x[5]]
    }
    pub fn sigma(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.p[i][i].sqrt())
    }
    pub(crate) fn anchor(&self, i: usize) -> Option<(Point, Point)> {
        self.balls.get(i)?.anchor
    }
    pub fn has_sighting(&self, id: Landmark) -> bool {
        self.target(id).is_some_and(|v| v.last_seen_us.is_some())
    }
    pub fn target(&self, id: Landmark) -> Option<Target> {
        let (p, v, sigma, seen) = match id {
            Landmark::Bin(i) if i >= self.bin_count => return None,
            Landmark::Bin(i) => (
                *self.frame.bins().get(i)?,
                Point::default(),
                Point::default(),
                self.bins[i],
            ),
            Landmark::Ball(i) => {
                let track = self.balls.get(i)?;
                if !track.present {
                    return None;
                }
                let j = slot(i);
                (
                    Point::new(self.x[j], self.x[j + 1]),
                    Point::new(self.x[j + 2], self.x[j + 3]),
                    Point::new(self.p[j][j].sqrt(), self.p[j + 1][j + 1].sqrt()),
                    track.seen,
                )
            }
        };
        let delta = p - self.pose().p;
        // Covariance trace in the body frame, including yaw and car/ball correlations.
        let mut var = 0.;
        for (a, yaw) in [(0, -delta.y), (1, delta.x)] {
            var += self.p[a][a] + 2. * yaw * self.p[a][2] + yaw * yaw * self.p[2][2];
            if let Landmark::Ball(i) = id {
                let b = slot(i) + a;
                var += self.p[b][b] - 2. * (self.p[a][b] + yaw * self.p[2][b]);
            }
        }
        Some(Target {
            p,
            velocity: v,
            sigma,
            last_seen_us: seen,
            relative: self.pose().predict(p),
            relative_sigma_m: var.max(0.).sqrt(),
        })
    }
    /// Release this identity only after pickup was confirmed by the caller.
    pub fn remove(&mut self, i: usize) -> Result<(), Fault> {
        let track = self
            .balls
            .get_mut(i)
            .filter(|t| t.present)
            .ok_or(Fault::InvalidState)?;
        *track = Track {
            retired: true,
            ..Track::default()
        };
        for j in slot(i)..slot(i) + 4 {
            self.x[j] = 0.;
            self.p[j] = [0.; N];
            for row in &mut self.p {
                row[j] = 0.;
            }
        }
        Ok(())
    }
    /// Apply a small block of a sparse Jacobian on both sides of P.
    fn transform<const M: usize, const K: usize>(
        &mut self,
        start: usize,
        columns: [usize; K],
        f: [[f64; K]; M],
    ) {
        let mut rows = [[0.; N]; M];
        for i in 0..M {
            for (k, &col) in columns.iter().enumerate() {
                for j in 0..N {
                    rows[i][j] += f[i][k] * self.p[col][j];
                }
            }
        }
        for i in 0..M {
            for j in 0..N {
                let val = if (start..start + M).contains(&j) {
                    let mut val = 0.;
                    for (k, &col) in columns.iter().enumerate() {
                        val += f[j - start][k] * rows[i][col];
                    }
                    val
                } else {
                    rows[i][j]
                };
                self.p[start + i][j] = val;
                self.p[j][start + i] = val;
            }
        }
    }
    /// Signed axle travel, yaw change and residual from a segmented wheel path.
    pub fn drive(
        &mut self,
        ds: f64,
        da: f64,
        residual: Point,
        variance: [f64; 2],
    ) -> Result<(), Fault> {
        if ![ds, da, residual.norm()].iter().all(|x| x.is_finite())
            || variance.iter().any(|v| !v.is_finite() || *v < 0.)
        {
            return Err(Fault::InvalidMotion);
        }
        if ds == 0. && da == 0. && residual == Point::default() && variance == [0.; 2] {
            return Ok(());
        }
        let origin = self.pose();
        let [drift, turn, scale] = self.bias();
        let d = ds * (1. + scale);
        let a = da * (1. + turn) + ds * drift;
        let mut next = origin.arc(d, a);
        next.p = next.p + residual.rotated(origin.yaw);
        let v = next.p - origin.p;
        let t = 0.5 * a;
        let (sinc, derivative) = if t.abs() < 1e-5 {
            (1. - t * t / 6., -t / 3.)
        } else {
            (t.sin() / t, (t.cos() - t.sin() / t) / t)
        };
        let u = Point::polar(sinc, origin.yaw + t);
        let w = Point::new(derivative, sinc).rotated(origin.yaw + t) * (0.5 * d);
        self.transform(
            0,
            [0, 1, 2, 3, 4, 5],
            [
                [1., 0., -v.y, w.x * ds, w.x * da, u.x * ds],
                [0., 1., v.x, w.y * ds, w.y * da, u.y * ds],
                [0., 0., 1., ds, da, 0.],
            ],
        );
        // Integrate diffusion by distance and rotation, never by frame count.
        let travel = ds.abs() + 0.0875 * da.abs();
        let qs = variance[0] + 0.005_f64.powi(2) * travel;
        let qa = variance[1] + 0.026_f64.powi(2) * ds.abs() + 0.006_f64.powi(2) * da.abs();
        let noise = [[u.x, w.x], [u.y, w.y], [0., 1.]];
        for i in 0..3 {
            for j in 0..3 {
                self.p[i][j] += qs * noise[i][0] * noise[j][0] + qa * noise[i][1] * noise[j][1];
            }
        }
        for (j, s) in [0.001_f64, 0.001, 0., 0.008, 0.002, 0.002]
            .into_iter()
            .enumerate()
        {
            self.p[j][j] += s * s * travel;
        }
        self.x[..3].copy_from_slice(&[next.p.x, next.p.y, next.yaw]);
        Ok(())
    }
    /// Propagate all previously observed balls, including those outside the view.
    pub fn advance_balls(&mut self, at: u64) -> Result<(), Fault> {
        let dt = at.checked_sub(self.time_us).ok_or(Fault::BadFrame)? as f64 * 1e-6;
        if dt == 0. {
            return Ok(());
        }
        if !self.roll_s.is_finite()
            || self.roll_s <= 0.
            || !self.ball_noise.is_finite()
            || self.ball_noise < 0.
        {
            return Err(Fault::Calibration);
        }
        let tau = self.roll_s;
        let e = (-dt / tau).exp();
        let b = tau * (1. - e);
        let q = self.ball_noise.powi(2);
        for i in 0..BALLS {
            if self.balls[i].seen.is_none() {
                continue;
            }
            let k = slot(i);
            for j in k..k + 2 {
                let velocity = self.x[j + 2];
                self.x[j] += velocity * b;
                self.x[j + 2] *= e;
                // Position/velocity rows are interleaved by axis.
                for m in 0..N {
                    self.p[j][m] += b * self.p[j + 2][m];
                    self.p[j + 2][m] *= e;
                }
                for row in &mut self.p {
                    row[j] += b * row[j + 2];
                    row[j + 2] *= e;
                }
                self.p[j][j] += q * tau * (dt * tau - b * tau - 0.5 * b * b).max(0.);
                self.p[j + 2][j + 2] += q * b * (1. + e) * 0.5;
                self.p[j][j + 2] += 0.5 * q * b * b;
                self.p[j + 2][j] = self.p[j][j + 2];
            }
        }
        self.time_us = at;
        Ok(())
    }

    fn noise(&self, obs: Sight, motion: Motion, timing_s: f64, t: Target) -> [f64; 3] {
        // Timing jitter moves a measured point along its *relative* velocity.
        // Project that into radial/tangential coordinates at the predicted ray.
        let u = t.relative.bearing;
        let dv = t.velocity.rotated(-self.pose().yaw) - Point::new(motion.v, 0.);
        let velocity = dv.rotated(-u);
        let dr = timing_s * velocity.x;
        let dn = timing_s * (velocity.y - motion.omega * t.relative.range);
        let floor = if obs.kind == Kind::Bin {
            0.008_f64.powi(2)
        } else {
            0.
        };
        let radial = obs.range_sigma.powi(2);
        let tangent = (obs.z.range * obs.bearing_sigma).powi(2);
        let (s, c) = (obs.z.bearing - u).sin_cos();
        [
            radial * c * c + tangent * s * s + dr * dr + floor,
            (radial - tangent) * c * s + dr * dn,
            radial * s * s + tangent * c * c + dn * dn + floor,
        ]
    }
    fn innovation(
        &self,
        id: Landmark,
        obs: Sight,
        motion: Motion,
        timing_s: f64,
    ) -> Option<Innovation> {
        let t = self.target(id)?;
        let r = t.relative.range;
        // The transverse error of two opposite vectors is zero. A very
        // uncertain depth must never make the opposite bearing plausible.
        let arc = angle(obs.z.bearing - t.relative.bearing) * r;
        let jitter = timing_s * (motion.v.abs() + r * motion.omega.abs() + t.velocity.norm());
        let var = t.relative_sigma_m.powi(2)
            + (r * obs.bearing_sigma).powi(2)
            + jitter * jitter
            + if obs.kind == Kind::Bin {
                0.008_f64.powi(2)
            } else {
                0.
            };
        if arc * arc > self.association_gate * var {
            return None;
        }
        let (s, c) = (self.x[2] + t.relative.bearing).sin_cos();
        let (j, k) = match id {
            Landmark::Ball(i) => (slot(i), 1.),
            Landmark::Bin(_) => (0, 0.),
        };
        let indices = [0, 1, 2, j, j + 1];
        let h = [[-c, -s, 0., k * c, k * s], [s, -c, -r, -k * s, k * c]];
        let q = Point::polar(obs.z.range, obs.z.bearing - t.relative.bearing);
        let y = [q.x - r, q.y];
        let [mut a, mut b, mut d] = self.noise(obs, motion, timing_s, t);
        for i in 0..5 {
            for j in 0..5 {
                let v = self.p[indices[i]][indices[j]];
                a += h[0][i] * v * h[0][j];
                b += h[0][i] * v * h[1][j];
                d += h[1][i] * v * h[1][j];
            }
        }
        let det = a * d - b * b;
        if det <= 0. || !det.is_finite() {
            return None;
        }
        let inv = [[d / det, -b / det], [-b / det, a / det]];
        let nis = (d * y[0].powi(2) + a * y[1].powi(2) - 2. * b * y[0] * y[1]) / det;
        Some(Innovation {
            indices,
            h,
            y,
            inv,
            nis,
            cost: nis + det.ln(),
        })
    }
    fn correct(&mut self, id: Landmark, obs: Innovation) {
        let mut ph = [[0.; 2]; N];
        let mut gain = ph;
        for i in 0..N {
            for a in 0..2 {
                for j in 0..5 {
                    ph[i][a] += self.p[i][obs.indices[j]] * obs.h[a][j];
                }
            }
            for a in 0..2 {
                gain[i][a] = ph[i][0] * obs.inv[0][a] + ph[i][1] * obs.inv[1][a];
                self.x[i] += gain[i][a] * obs.y[a];
            }
        }
        self.x[2] = angle(self.x[2]);
        for i in 0..N {
            for j in 0..=i {
                let v = self.p[i][j] - (gain[i][0] * ph[j][0] + gain[i][1] * ph[j][1]);
                self.p[i][j] = v;
                self.p[j][i] = v;
            }
        }
        match id {
            Landmark::Ball(i) => self.balls[i].seen = Some(self.time_us),
            Landmark::Bin(i) => self.bins[i] = Some(self.time_us),
        }
    }

    /// Augment from an unmatched observation. Its covariance shares position
    /// and yaw errors with the chassis. The same box must not update us twice.
    fn seed(&mut self, i: usize, z: Sight, motion: Motion, timing_s: f64) {
        let k = slot(i);
        let a = self.x[2] + z.z.bearing;
        let delta = Point::polar(z.z.range, a);
        self.x[k] = self.x[0] + delta.x;
        self.x[k + 1] = self.x[1] + delta.y;
        self.balls[i] = Track {
            retired: false,
            anchor: None,
            present: true,
            seen: Some(self.time_us),
        };
        let t = self.target(Landmark::Ball(i)).unwrap();
        let [rr, rn, nn] = self.noise(z, motion, timing_s, t);
        let (s, c) = a.sin_cos();
        for (j, h) in [(0, -delta.y), (1, delta.x)] {
            for n in 0..N {
                let cov = self.p[j][n] + h * self.p[2][n];
                self.p[k + j][n] = cov;
                self.p[n][k + j] = cov;
            }
            self.p[k + j + 2][k + j + 2] = 0.15_f64.powi(2);
        }
        self.p[k][k] += c * c * rr - 2. * c * s * rn + s * s * nn;
        self.p[k + 1][k + 1] += s * s * rr + 2. * s * c * rn + c * c * nn;
        self.p[k][k + 1] += c * s * (rr - nn) + (c * c - s * s) * rn;
        self.p[k + 1][k] = self.p[k][k + 1];
    }

    /// One-to-one assignment over all candidate rays, using their uncertainty.
    /// The camera need not see both bins at once.
    pub fn observe(
        &mut self,
        at: u64,
        rays: &[Sight],
        motion: Motion,
        timing_s: f64,
    ) -> Result<Vec<Fix>, Fault> {
        if !timing_s.is_finite()
            || timing_s < 0.
            || !motion.v.is_finite()
            || !motion.omega.is_finite()
            || !rays.iter().all(|v| v.valid())
            || !self.association_gate.is_finite()
            || self.association_gate <= 0.
        {
            return Err(Fault::BadFrame);
        }
        self.advance_balls(at)?;
        let mut edges = Vec::new();
        let mut penalty = [0.; BALLS];
        if let Some(lens) = rays.iter().find_map(|z| z.lens) {
            lens.validate()?;
            penalty.fill(self.association_gate);
            for p in lens.predict(self) {
                let b = p.bounds;
                let dx = (-b.right).max(b.left - 640.).max(0.);
                let dy = (-b.bottom).max(b.top - f64::from(lens.sensor.rows)).max(0.);
                penalty[p.id] =
                    (dx.hypot(dy) / p.sigma_px).powi(2) + if p.occluded { 4. } else { 0. };
            }
        }
        for (j, &z) in rays.iter().enumerate() {
            let len = if z.kind == Kind::Bin {
                self.bin_count
            } else {
                self.capacity
            };
            for i in 0..len {
                let id = match z.kind {
                    Kind::Bin => Landmark::Bin(i),
                    Kind::Ball => Landmark::Ball(i),
                };
                if let Some(obs) = self.innovation(id, z, motion, timing_s) {
                    let prior = if z.kind == Kind::Ball { penalty[i] } else { 0. };
                    if obs.nis + prior + z.cost <= self.association_gate {
                        edges.push((obs.cost + z.cost + prior, j, id));
                    }
                }
            }
        }
        edges.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut used = vec![false; rays.len()];
        let mut fixes: Vec<Fix> = Vec::new();
        for (cost, j, id) in edges {
            if used[j] || fixes.iter().any(|f| f.target == id) {
                continue;
            }
            let Some(obs) = self.innovation(id, rays[j], motion, timing_s) else {
                continue;
            };
            if obs.nis > self.association_gate || !cost.is_finite() {
                continue;
            }
            self.correct(id, obs);
            used[j] = true;
            fixes.push(Fix {
                ray: j,
                source: rays[j].source.unwrap_or(j),
                target: id,
                nis: obs.nis,
            });
        }
        let mut order: Vec<usize> = (0..rays.len()).collect();
        order.sort_by(|&a, &b| rays[a].cost.total_cmp(&rays[b].cost));
        for j in order {
            let z = rays[j];
            if used[j] || z.kind != Kind::Ball || z.cost > self.association_gate {
                continue;
            }
            if let Some(i) =
                (0..self.capacity).find(|&i| !self.balls[i].present && !self.balls[i].retired)
            {
                self.seed(i, z, motion, timing_s);
                fixes.push(Fix {
                    ray: j,
                    source: rays[j].source.unwrap_or(j),
                    target: Landmark::Ball(i),
                    nis: 0.,
                });
            }
        }
        if !(0..N).all(|i| self.x[i].is_finite() && self.p[i][i].is_finite() && self.p[i][i] >= 0.)
        {
            return Err(Fault::InvalidState);
        }
        for fix in &fixes {
            let Landmark::Ball(i) = fix.target else {
                continue;
            };
            let ray = rays[fix.ray];
            self.balls[i].anchor = match (ray.lens, ray.pixel) {
                (Some(lens), Some(pixel)) => lens
                    .project(
                        self.pose()
                            .predict(Point::new(self.x[slot(i)], self.x[slot(i) + 1])),
                    )
                    .map(|q| {
                        (
                            pixel,
                            Point::new((q.left + q.right) * 0.5, (q.top + q.bottom) * 0.5),
                        )
                    }),
                _ => None,
            };
        }
        Ok(fixes)
    }
}
