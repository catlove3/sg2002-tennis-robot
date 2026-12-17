//! Six-state extended Kalman filter. Map coordinates are fixed, observations
//! are unlabelled. Orientation, steering drift, turn and distance gains are in
//! the same state as the position to retain their correlations across legs.
use crate::{
    course::Kind,
    geom::{angle, sinc, Point, Polar, Pose},
    Fault,
};
const N: usize = 6;
type Row = [f64; N];
type Matrix = [Row; N];
fn eye() -> Matrix {
    let mut m = [[0.; N]; N];
    for (i, r) in m.iter_mut().enumerate() {
        r[i] = 1.
    }
    m
}
fn sandwich(f: &Matrix, cov: &Matrix) -> Matrix {
    let mut g = [[0.; N]; N];
    let mut out = [[0.; N]; N];
    for i in 0..N {
        for k in 0..N {
            for j in 0..N {
                g[i][j] += f[i][k] * cov[k][j]
            }
        }
    }
    for i in 0..N {
        for k in 0..N {
            for j in 0..=i {
                out[i][j] += g[i][k] * f[j][k]
            }
        }
        for j in 0..i {
            out[j][i] = out[i][j]
        }
    }
    out
}
fn sq(x: f64) -> f64 {
    x * x
}

#[derive(Debug, Clone)]
pub struct Estimate {
    // x, y, theta, yaw per metre, fractional turn gain, fractional drive gain
    x: Row,
    p: Matrix,
}
impl Estimate {
    pub fn new(pose: Pose) -> Result<Self, Fault> {
        if !pose.p.inside(0.) || !pose.yaw.is_finite() {
            return Err(Fault::InvalidState);
        }
        let x = [pose.p.x, pose.p.y, angle(pose.yaw), 0., 0., 0.];
        let mut p = [[0.; N]; N];
        for (i, s) in [0.012, 0.012, 0.026, 0.040, 0.020, 0.016]
            .into_iter()
            .enumerate()
        {
            p[i][i] = sq(s)
        }
        Ok(Self { x, p })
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
    pub fn variance(&self) -> [f64; N] {
        std::array::from_fn(|i| self.p[i][i])
    }
    pub fn compensated(&self, command: f64, pivot: bool) -> f64 {
        command / (1. + self.x[if pivot { 4 } else { 5 }]).clamp(0.9, 1.1)
    }
    fn checked(x: Row, p: Matrix) -> Result<Self, Fault> {
        if x.iter().all(|v| v.is_finite())
            && p.iter()
                .enumerate()
                .all(|(i, r)| r[i] > 0. && r.iter().all(|v| v.is_finite()))
        {
            Ok(Self { x, p })
        } else {
            Err(Fault::InvalidState)
        }
    }
    pub fn predict(&mut self, dist: f64, turn: f64, lateral: Point) -> Result<(), Fault> {
        if !(-4.0..=4.).contains(&dist)
            || !(-8.0..=8.).contains(&turn)
            || !lateral.norm().is_finite()
        {
            return Err(Fault::InvalidMotion);
        }
        let before = self.pose();
        let ds = dist * (1. + self.x[5]);
        let da = turn * (1. + self.x[4]) + dist * self.x[3];
        let next = before.arc(ds, da);
        let v = next.p - before.p;
        let z = 0.5 * da;
        let heading = before.yaw + z;
        let sz = sinc(z);
        let dsinc = if z.abs() < 1e-5 {
            -z / 3.
        } else {
            (z.cos() - sz) / z
        };
        let va = Point::new(dsinc, sz).rotated(heading) * (0.5 * ds);
        let vs = Point::polar(sz, heading);
        let mut f = eye();
        f[0][2] = -v.y;
        f[1][2] = v.x;
        f[0][3] = va.x * dist;
        f[1][3] = va.y * dist;
        f[2][3] = dist;
        f[0][4] = va.x * turn;
        f[1][4] = va.y * turn;
        f[2][4] = turn;
        f[0][5] = vs.x * dist;
        f[1][5] = vs.y * dist;
        let mut p = sandwich(&f, &self.p);
        let qs = sq(0.00075 + 0.005 * dist.abs() + 0.0003 * turn.abs());
        let qa = sq(0.004 + 0.026 * dist.abs() + 0.005 * turn.abs());
        let g = [[vs.x, va.x], [vs.y, va.y], [0., 1.]];
        for i in 0..3 {
            for j in 0..3 {
                p[i][j] += qs * g[i][0] * g[j][0] + qa * g[i][1] * g[j][1]
            }
        }
        p[0][0] += 0.00000015;
        p[1][1] += 0.00000015;
        p[3][3] += sq(0.001 * crate::tuning::policy().slip);
        p[4][4] += sq(0.0006 * crate::tactics::tactics().turn_noise);
        p[5][5] += sq(0.0006 * crate::tactics::tactics().drive_noise);
        let xy = next.p + lateral.rotated(before.yaw);
        let mut x = self.x;
        x[0] = xy.x;
        x[1] = xy.y;
        x[2] = next.yaw;
        *self = Self::checked(x, p)?;
        Ok(())
    }
    /// Correct at the exposure instant. The second observation shares map
    /// uncertainty with the first and therefore gets lower weight.
    pub fn update(
        &mut self,
        lm: Point,
        kind: Kind,
        observed: Polar,
        second: bool,
    ) -> Result<bool, Fault> {
        let predicted = self.pose().predict(lm);
        let r = predicted.range;
        if !lm.inside(0.) || !observed.range.is_finite() || !observed.bearing.is_finite() {
            return Err(Fault::BadFrame);
        }
        if r < 0.1 || observed.range < 0.1 {
            return Ok(false);
        }
        let h = (self.pose().p - lm) * (1. / r);
        let mut jac = [[0.; N]; 2];
        jac[0][0] = h.x;
        jac[0][1] = h.y;
        jac[1][0] = -h.y / r;
        jac[1][1] = h.x / r;
        jac[1][2] = -1.;
        let (land, slope) = if kind == Kind::Bin {
            (0.008, 0.014)
        } else {
            (0.011, 0.042)
        };
        let inflation = crate::tuning::policy().map * if second { 1.65 } else { 1. };
        let noise = [
            (sq(land) + sq(0.003 + 0.008 * r + slope * r * r)) * inflation,
            (sq(land / r) + sq(0.006)) * inflation,
        ];
        let y = [
            observed.range - r,
            angle(observed.bearing - predicted.bearing),
        ];
        let mut ph = [[0.; 2]; N];
        let mut s = [[noise[0], 0.], [0., noise[1]]];
        for i in 0..N {
            for k in 0..N {
                for j in 0..2 {
                    ph[i][j] += self.p[i][k] * jac[j][k]
                }
            }
        }
        for i in 0..2 {
            for j in 0..2 {
                for k in 0..N {
                    s[i][j] += jac[i][k] * ph[k][j]
                }
            }
        }
        let det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
        if !det.is_finite() || det <= 1e-18 {
            return Err(Fault::InvalidState);
        }
        let inv = [
            [s[1][1] / det, -s[0][1] / det],
            [-s[1][0] / det, s[0][0] / det],
        ];
        let mut nis = 0.;
        for i in 0..2 {
            for j in 0..2 {
                nis += y[i] * inv[i][j] * y[j]
            }
        }
        if !nis.is_finite() || nis > 25. {
            return Ok(false);
        }
        let mut gain = [[0.; 2]; N];
        let mut a = eye();
        let mut x = self.x;
        for i in 0..N {
            for j in 0..2 {
                for k in 0..2 {
                    gain[i][j] += ph[i][k] * inv[k][j]
                }
                x[i] += gain[i][j] * y[j];
                for k in 0..N {
                    a[i][k] -= gain[i][j] * jac[j][k]
                }
            }
        }
        x[2] = angle(x[2]);
        x[3] = x[3].clamp(-0.18, 0.18);
        x[4] = x[4].clamp(-0.08, 0.08);
        x[5] = x[5].clamp(-0.08, 0.08);
        // Joseph form, including K R K^T to avoid subtractive cancellation.
        let mut p = sandwich(&a, &self.p);
        for i in 0..N {
            for j in 0..N {
                for k in 0..2 {
                    p[i][j] += gain[i][k] * gain[j][k] * noise[k]
                }
            }
        }
        *self = Self::checked(x, p)?;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Estimate {
        Estimate::new(Pose {
            p: Point::new(1., 1.),
            yaw: 0.,
        })
        .unwrap()
    }
    #[test]
    fn rejected_does_not_update() {
        let mut f = sample();
        let before = f.clone();
        let target = Point::new(1.6, 1.);
        let mut z = Polar {
            range: 0.6,
            bearing: 0.8,
        };
        assert!(!f.update(target, Kind::Ball, z, false).unwrap());
        z.bearing = f64::NAN;
        assert_eq!(f.update(target, Kind::Ball, z, false), Err(Fault::BadFrame));
        assert!(f.predict(0., f64::INFINITY, Point::default()).is_err());
        assert_eq!(before.x, f.x);
        assert_eq!(before.p, f.p);
    }
    #[test]
    fn signed_boundary() {
        let mut f = sample();
        let target = Point::new(0.3, 1.);
        let z = Polar {
            range: 0.7,
            bearing: -std::f64::consts::PI + 0.02,
        };
        assert!(f.update(target, Kind::Ball, z, false).unwrap());
        assert!((-0.021..0.).contains(&f.pose().yaw))
    }
    #[test]
    fn covariance_positive_after_repeated_arcs() {
        let mut f = sample();
        let target = Point::new(1.8, 1.8);
        for i in 0..300 {
            f.predict(0.03, 0.21, Point::default()).unwrap();
            let mut z = f.pose().predict(target);
            z.bearing += 0.002;
            assert!(f.update(target, Kind::Bin, z, i % 2 == 1).unwrap());
            let mut chol = [[0.; N]; N];
            for r in 0..N {
                for c in 0..=r {
                    assert!((f.p[r][c] - f.p[c][r]).abs() < 1e-14);
                    let mut u = f.p[r][c];
                    for k in 0..c {
                        u -= chol[r][k] * chol[c][k]
                    }
                    chol[r][c] = if r == c {
                        assert!(u > 0.);
                        u.sqrt()
                    } else {
                        u / chol[c][c]
                    };
                }
            }
        }
        assert!(f.bias()[0].abs() > 1e-7);
    }
}
