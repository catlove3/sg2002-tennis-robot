//! Two independent signed wheel filters. A counter difference measures the
//! average speed around the middle of an interval, not its endpoint.
use crate::{encoder::Snapshot, field::Chassis, Fault};

#[derive(Clone, Copy, Debug)]
pub struct Dynamics {
    /// Acceleration correlation time in seconds.
    pub tau: f64,
    /// White jerk spectral density, (m/s²)^2/s.
    pub jerk: f64,
    /// Residual velocity noise and uncertainty of one encoder timestamp.
    pub speed_sigma: f64,
    pub stamp_sigma_s: f64,
}
impl Default for Dynamics {
    fn default() -> Self {
        Self {
            tau: 0.052,
            jerk: 24.,
            speed_sigma: 0.0025,
            stamp_sigma_s: 0.0001,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Axis {
    v: f64,
    a: f64,
    vv: f64,
    va: f64,
    aa: f64,
}
impl Dynamics {
    // Exact constant-correlation-time mean. The exponential term bounds
    // the effect of an old acceleration on an otherwise unobserved coast.
    fn factors(self, dt: f64) -> (f64, f64, f64) {
        let b = -self.tau * (-dt / self.tau).exp_m1();
        (1. - b / self.tau, b, self.tau * (dt - b))
    }
}
impl Axis {
    fn project(self, d: Dynamics, dt: f64) -> (Self, f64, f64) {
        let (e, b, c) = d.factors(dt);
        // Exact integrated white noise for a first order Gauss-Markov acceleration.
        let qaa = d.jerk * b * (1. + e) * 0.5;
        let qva = d.jerk * b * b * 0.5;
        let qvv = d.jerk * d.tau * (dt * d.tau - b * d.tau - 0.5 * b * b).max(0.);
        let axis = Self {
            v: self.v + b * self.a,
            a: e * self.a,
            vv: self.vv + 2. * b * self.va + b * b * self.aa + qvv,
            va: e * (self.va + b * self.aa) + qva,
            aa: e * e * self.aa + qaa,
        };
        let ds = self.v * dt + self.a * c;
        // Upper bound on displacement process variance from uncorrelated jerk.
        let var =
            dt * dt * self.vv + 2. * dt * c * self.va + c * c * self.aa + d.jerk * dt.powi(5) / 20.;
        (axis, ds, var.max(0.))
    }
    fn update(&mut self, z: f64, r: f64) {
        let innovation = z - self.v;
        let s = self.vv + r;
        let k = self.vv / s;
        let ka = self.va / s;
        self.v += k * innovation;
        self.a += ka * innovation;
        self.aa = (self.aa - ka * self.va).max(0.);
        self.va *= r / s;
        self.vv *= r / s;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Motion {
    pub rpm: [f64; 2],
    pub speed: [f64; 2],
    pub accel: [f64; 2],
    pub v: f64,
    pub a: f64,
    pub omega: f64,
    pub alpha: f64,
    pub speed_sigma: [f64; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Wheels {
    chassis: Chassis,
    model: Dynamics,
    last: Snapshot,
    // State timestamp is last.at_us - half_us. Avoid losing precision by
    // subtracting integer timestamps before converting to seconds.
    half_us: f64,
    axes: Option<[Axis; 2]>,
}
impl Wheels {
    pub fn new(chassis: Chassis, model: Dynamics, first: Snapshot) -> Result<Self, Fault> {
        chassis.check()?;
        if !(model.tau > 0. && model.tau.is_finite())
            || [model.jerk, model.speed_sigma, model.stamp_sigma_s]
                .iter()
                .any(|x| !x.is_finite() || *x < 0.)
        {
            return Err(Fault::Calibration);
        }
        Ok(Self {
            chassis,
            model,
            last: first,
            half_us: 0.,
            axes: None,
        })
    }
    pub fn last(&self) -> Snapshot {
        self.last
    }
    pub fn observe(&mut self, next: Snapshot) -> Result<[f64; 2], Fault> {
        if next == self.last {
            return Ok([0.; 2]);
        }
        let us = next
            .at_us
            .checked_sub(self.last.at_us)
            .filter(|x| *x > 0)
            .ok_or(Fault::BadFrame)?;
        let dt = us as f64 * 1e-6;
        let elapsed = 0.5 * dt + self.half_us * 1e-6;
        let dist = self.chassis.delta(self.last.raw, next.raw);
        let mut axes = [Axis {
            v: 0.,
            a: 0.,
            vv: 0.,
            va: 0.,
            aa: 0.,
        }; 2];
        for j in 0..2 {
            let z = dist[j] / dt;
            // Two integer endpoints, each uniform within ±0.5 count.
            let r = self.model.speed_sigma.powi(2)
                + (self.chassis.metres[j] / dt).powi(2) / 6.
                + 2. * (z * self.model.stamp_sigma_s / dt).powi(2);
            let axis = if let Some(prev) = self.axes {
                let mut pred = prev[j].project(self.model, elapsed).0;
                pred.update(z, r);
                pred
            } else {
                Axis {
                    v: z,
                    a: 0.,
                    vv: r,
                    va: 0.,
                    aa: self.model.jerk * self.model.tau * 0.5,
                }
            };
            if ![axis.v, axis.a, axis.vv, axis.va, axis.aa]
                .iter()
                .all(|v| v.is_finite())
            {
                return Err(Fault::InvalidState);
            }
            axes[j] = axis;
        }
        self.axes = Some(axes);
        self.half_us = us as f64 * 0.5;
        self.last = next;
        Ok(dist)
    }
    pub fn at(&self, us: u64) -> Result<Motion, Fault> {
        let (x, _, _) = self.project(us)?;
        let speed = x.map(|q| q.v);
        let accel = x.map(|q| q.a);
        let [v, omega] = self.chassis.twist(speed);
        let [a, alpha] = self.chassis.twist(accel);
        let rpm = std::array::from_fn(|i| {
            60. * speed[i] / (self.chassis.metres[i].abs() * self.chassis.counts_per_turn[i])
        });
        Ok(Motion {
            rpm,
            speed,
            accel,
            v,
            a,
            omega,
            alpha,
            speed_sigma: x.map(|q| q.vv.sqrt()),
        })
    }
    fn project(&self, us: u64) -> Result<([Axis; 2], [f64; 2], [f64; 2]), Fault> {
        let lead = us.checked_sub(self.last.at_us).ok_or(Fault::BadFrame)? as f64 * 1e-6;
        let Some(x) = self.axes else {
            return Err(Fault::Unconfirmed);
        };
        let projection = x.map(|q| {
            q.project(self.model, self.half_us * 1e-6)
                .0
                .project(self.model, lead)
        });
        Ok((
            projection.map(|p| p.0),
            projection.map(|p| p.1),
            projection.map(|p| p.2),
        ))
    }
    /// Mean wheel displacements since the last measured counts and their variances.
    pub fn travel(&self, us: u64) -> Result<([f64; 2], [f64; 2]), Fault> {
        let (_, ds, var) = self.project(us)?;
        Ok((ds, var))
    }
}

/// Use only with the signed M0/M1 status stream when cumulative counts
/// are unavailable. Never fuse both representations of the same wheel data.
#[derive(Clone, Copy, Debug)]
pub struct RpmIntegrator {
    chassis: Chassis,
    last: Option<(u64, [f64; 2])>,
    counts: [f64; 2],
}
impl RpmIntegrator {
    pub fn new(chassis: Chassis) -> Result<Self, Fault> {
        Ok(Self {
            chassis: chassis.check()?,
            last: None,
            counts: [0.; 2],
        })
    }
    pub fn sample(&mut self, at_us: u64, rpm: [i16; 2]) -> Result<Snapshot, Fault> {
        let speed = rpm.map(f64::from);
        if let Some((t, prev)) = self.last {
            let us = at_us
                .checked_sub(t)
                .filter(|dt| *dt > 0)
                .ok_or(Fault::BadFrame)?;
            for i in 0..2 {
                let rev = (speed[i] + prev[i]) * us as f64 / 120_000_000.;
                self.counts[i] +=
                    rev * self.chassis.counts_per_turn[i] * self.chassis.metres[i].signum();
            }
        }
        self.last = Some((at_us, speed));
        Ok(Snapshot {
            at_us,
            raw: self.counts.map(|x| x.round() as i64 as i32),
        })
    }
}
