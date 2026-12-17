use crate::{
    geom::{angle, Point, Pose},
    Fault,
};

/// Rigid transform from any surveyed frame to the midpoint of ordered bin centres.
/// A change of origin must not change metres, turn signs or route lengths.
#[derive(Debug, Clone, Copy)]
pub struct Baseline {
    pub origin: Point,
    pub angle: f64,
    pub span: f64,
}

impl Baseline {
    pub fn measure([left, right]: [Point; 2]) -> Result<Self, Fault> {
        let delta = right - left;
        let span = delta.norm();
        if !span.is_finite() || span <= f64::EPSILON {
            return Err(Fault::Calibration);
        }
        Ok(Self {
            origin: left + delta * 0.5,
            angle: delta.arg(),
            span,
        })
    }
    pub fn centred(self, p: Point) -> Point {
        (p - self.origin).rotated(-self.angle)
    }
    pub fn original(self, p: Point) -> Point {
        self.origin + p.rotated(self.angle)
    }
    pub fn to_field(self, pose: Pose) -> Pose {
        Pose {
            p: self.centred(pose.p),
            yaw: angle(pose.yaw - self.angle),
        }
    }
    pub fn from_field(self, pose: Pose) -> Pose {
        Pose {
            p: self.original(pose.p),
            yaw: angle(pose.yaw + self.angle),
        }
    }
    pub fn bins(self) -> [Point; 2] {
        [-0.5, 0.5].map(|side| Point::new(side * self.span, 0.))
    }
    /// Local bin vectors must be from the same chassis pose. For a scan,
    /// bring the rays into one frame with odometry first. Also return the
    /// measured separation error so a bad association is visible to the caller.
    pub fn resect(self, body_bins: [Point; 2]) -> Result<(Pose, f64), Fault> {
        let local = Self::measure(body_bins)?;
        Ok((local.to_field(Pose::default()), local.span - self.span))
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Chassis {
    /// Signed distance per encoder count. This includes motor polarity.
    pub metres: [f64; 2],
    pub counts_per_turn: [f64; 2],
    pub track: f64,
}

impl Chassis {
    pub fn stock() -> Self {
        let step = std::f64::consts::PI * 0.062 / 4680.;
        Self {
            metres: [-step, step],
            counts_per_turn: [4680.; 2],
            track: 0.175,
        }
    }
    pub fn check(self) -> Result<Self, Fault> {
        if !self.track.is_finite()
            || self.track <= 0.
            || self.metres.iter().any(|v| !v.is_finite() || *v == 0.)
            || self
                .counts_per_turn
                .iter()
                .any(|v| !v.is_finite() || *v <= 0.)
        {
            Err(Fault::Calibration)
        } else {
            Ok(self)
        }
    }
    /// Signed, surveyed centreline lengths for straight legs, unwrapped
    /// radians for turns. Fit each wheel separately, then the effective track.
    pub fn fit(self, lines: &[([i64; 2], f64)], turns: &[([i64; 2], f64)]) -> Result<Self, Fault> {
        let metres = std::array::from_fn(|j| {
            let mut xy = 0.;
            let mut xx = 0.;
            for &(ticks, s) in lines {
                let n = ticks[j] as f64;
                xy += n * s;
                xx += n * n;
            }
            xy / xx
        });
        let mut xy = 0.;
        let mut xx = 0.;
        for &(ticks, yaw) in turns {
            xy += yaw * (ticks[1] as f64 * metres[1] - ticks[0] as f64 * metres[0]);
            xx += yaw * yaw;
        }
        Self {
            metres,
            track: xy / xx,
            ..self
        }
        .check()
    }
    pub fn delta(self, a: [i32; 2], b: [i32; 2]) -> [f64; 2] {
        std::array::from_fn(|i| f64::from(b[i].wrapping_sub(a[i])) * self.metres[i])
    }
    pub fn twist(self, [l, r]: [f64; 2]) -> [f64; 2] {
        [0.5 * (l + r), (r - l) / self.track]
    }
}
