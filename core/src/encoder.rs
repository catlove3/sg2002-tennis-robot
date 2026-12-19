//! Optional cumulative wheel observations for offline replay.
//! Counts come from simultaneous left/right shaft snapshots, never from
//! integrated ground truth. Wheel slip remains an error for the camera/EKF.
use crate::Fault;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Snapshot {
    pub at_us: u64,
    pub raw: [i32; 2],
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Reading {
    pub previous: Snapshot,
    pub latest: Snapshot,
    pub now_us: u64,
}

#[derive(Debug, Copy, Clone)]
pub struct EncoderConfig {
    /// Signed metres per raw count, including inversion by the wiring.
    pub scale: [f64; 2],
    /// Extrapolate only across the bounded age of a fresh reading.
    pub extrapolate: bool,
    /// Replace the wheel response model's two velocity estimates.
    pub update_speeds: bool,
}

#[derive(Debug, Copy, Clone)]
pub struct Observed {
    pub travel: [f64; 2],
    pub speed: [f64; 2],
}

#[derive(Debug, Copy, Clone)]
pub struct Tracker {
    config: EncoderConfig,
    prev: Reading,
    lead: [f64; 2],
}

fn travel(a: Snapshot, b: Snapshot, scale: [f64; 2]) -> Result<[f64; 2], Fault> {
    let mut d = [0.; 2];
    for j in 0..2 {
        d[j] = f64::from(b.raw[j].wrapping_sub(a.raw[j])) * scale[j];
    }
    Ok(d)
}
impl EncoderConfig {
    fn estimate(self, r: Reading) -> Result<([f64; 2], [f64; 2]), Fault> {
        let age = r.now_us.saturating_sub(r.latest.at_us).min(50_000);
        let dt = r.latest.at_us.saturating_sub(r.previous.at_us);
        let speed = if dt == 0 {
            [0.; 2]
        } else {
            travel(r.previous, r.latest, self.scale)?
                .map(|z| (z / (dt as f64 * 1e-6)).clamp(-1.5, 1.5))
        };
        let lead = if self.extrapolate {
            speed.map(|z| z * (age as f64 * 1e-6))
        } else {
            [0.; 2]
        };
        Ok((speed, lead))
    }
}
impl Tracker {
    pub(crate) fn boundary(&self) -> u64 {
        self.prev.now_us
    }
    pub fn new(config: EncoderConfig, initial: Reading) -> Result<Self, Fault> {
        if config
            .scale
            .into_iter()
            .any(|m| !(1e-6..=0.001).contains(&m.abs()))
        {
            return Err(Fault::Calibration);
        }
        let (_, lead) = config.estimate(initial)?;
        Ok(Self {
            config,
            prev: initial,
            lead,
        })
    }
    pub(crate) fn along(
        &mut self,
        next: Reading,
        history: &[Snapshot],
        mut segment: impl FnMut([f64; 2]),
    ) -> Result<Observed, Fault> {
        if self.config.extrapolate || !self.config.update_speeds {
            return Err(Fault::Calibration);
        }
        let mut trial = *self;
        let endpoint = trial.advance(next)?;
        let mut a = self.prev.latest;
        for &b in history {
            if b.at_us <= a.at_us || b.at_us >= next.latest.at_us {
                continue;
            }
            segment(travel(a, b, self.config.scale)?);
            a = b;
        }
        segment(travel(a, next.latest, self.config.scale)?);
        *self = trial;
        Ok(endpoint)
    }
    pub(crate) fn at_exposure(
        &mut self,
        next: Reading,
        history: &[Snapshot],
        before: f64,
        after: f64,
        mut apply: impl FnMut(bool, [f64; 2]),
    ) -> Result<Observed, Fault> {
        if !before.is_finite() || !after.is_finite() {
            return Err(Fault::BadFrame);
        }
        let before_s = before.max(0.);
        let start = self.prev.now_us;
        let shutter = start
            .saturating_add((before_s * 1e6).round() as u64)
            .clamp(self.prev.latest.at_us, next.latest.at_us);
        let mut trial = *self;
        let measured = trial.along(next, history, |_| {})?;
        let mut a = self.prev.latest;
        for b in history
            .iter()
            .copied()
            .filter(|s| s.at_us > self.prev.latest.at_us && s.at_us < next.latest.at_us)
            .chain([next.latest])
        {
            if b.at_us < a.at_us {
                continue;
            }
            let d = travel(a, b, self.config.scale)?;
            if b.at_us <= shutter || b.at_us == a.at_us {
                apply(true, d);
            } else if a.at_us >= shutter {
                apply(false, d);
            } else {
                let f = (shutter - a.at_us) as f64 / (b.at_us - a.at_us) as f64;
                apply(true, d.map(|x| x * f));
                apply(false, d.map(|x| x * (1. - f)));
            }
            a = b;
        }
        *self = trial;
        Ok(measured)
    }
    pub fn update_speeds(&self) -> bool {
        self.config.update_speeds
    }
    pub fn advance(&mut self, next: Reading) -> Result<Observed, Fault> {
        let (speed, lead) = self.config.estimate(next)?;
        let mut d = travel(self.prev.latest, next.latest, self.config.scale)?;
        for i in 0..2 {
            d[i] += lead[i] - self.lead[i];
        }
        self.prev = next;
        self.lead = lead;
        Ok(Observed { travel: d, speed })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> (EncoderConfig, Reading) {
        (
            EncoderConfig {
                scale: [-0.00004, 0.00004],
                extrapolate: true,
                update_speeds: true,
            },
            Reading {
                previous: Snapshot {
                    at_us: 0,
                    raw: [0, 0],
                },
                latest: Snapshot {
                    at_us: 10000,
                    raw: [-25, 25],
                },
                now_us: 12000,
            },
        )
    }
    #[test]
    fn exposure_is_interpolated_once_and_clamps_jitter() {
        let (mut c, initial) = fixture();
        c.extrapolate = false;
        let mut t = Tracker::new(c, initial).unwrap();
        let at = |at_us, n: i32| Snapshot {
            at_us,
            raw: [-n, n],
        };
        let end = Reading {
            previous: at(50000, 125),
            latest: at(60000, 150),
            now_us: 62000,
        };
        assert!(t
            .at_exposure(end, &[], f64::NAN, 0.001, |_, _| panic!())
            .is_err());
        let mut d = [0.; 2];
        let obs = t
            .at_exposure(end, &[at(30000, 75)], 0.023, 0.027, |lead, w| {
                d[usize::from(!lead)] += w[0];
            })
            .unwrap();
        assert!((d[0] - 0.0025).abs() < 1e-12);
        assert!((d[0] + d[1] - obs.travel[0]).abs() < 1e-12);
    }
    #[test]
    fn curved_history_preserves_endpoint_and_ignores_stale_samples() {
        let (mut c, initial) = fixture();
        c.extrapolate = false;
        let mid = Snapshot {
            at_us: 40000,
            raw: [-100, 25],
        };
        let next = Reading {
            previous: Snapshot {
                at_us: 50000,
                raw: [-125, 50],
            },
            latest: Snapshot {
                at_us: 60000,
                raw: [-150, 75],
            },
            now_us: 62000,
        };
        let mut tracker = Tracker::new(c, initial).unwrap();
        let mut total = [0., 0.];
        let mut arcs = 0;
        let o = tracker
            .along(next, &[mid, next.previous], |[l, r]| {
                total[0] += l;
                total[1] += r;
                arcs += 1
            })
            .unwrap();
        assert_eq!(arcs, 3);
        assert!((o.travel[0] - 0.005).abs() < 1e-12);
        for i in 0..2 {
            assert!((total[i] - o.travel[i]).abs() < 1e-12)
        }
        assert_eq!(tracker.along(next, &[], |_| {}).unwrap().travel, [0.; 2]);
        c.extrapolate = true;
        assert!(matches!(
            Tracker::new(c, initial).unwrap().along(next, &[], |_| {}),
            Err(Fault::Calibration)
        ));
    }
    #[test]
    fn raw_sign_and_brief_reuse() {
        let (c, first) = fixture();
        let mut x = Tracker::new(c, first).unwrap();
        let mut n = first;
        n.now_us += 5000;
        let a = x.advance(n).unwrap();
        assert!(a.travel.iter().all(|d| (*d - 0.0005).abs() < 1e-12));
        assert_eq!(x.advance(n).unwrap().travel, [0., 0.]);
        n.previous = n.latest;
        n.latest = Snapshot {
            at_us: 20000,
            raw: [-50, 50],
        };
        n.now_us = 22000;
        let b = x.advance(n).unwrap();
        assert!(b.speed.iter().all(|v| (*v - 0.1).abs() < 1e-12));
        assert!(b.travel.iter().all(|d| (*d - 0.0005).abs() < 1e-12));
    }
    #[test]
    fn count_rollover() {
        let (c, _) = fixture();
        let a = Snapshot {
            at_us: 0,
            raw: [i32::MIN + 4, i32::MAX - 4],
        };
        let b = Snapshot {
            at_us: 10000,
            raw: [i32::MAX - 5, i32::MIN + 5],
        };
        let d = travel(a, b, c.scale).unwrap();
        assert!(d.iter().all(|v| (*v - 0.0004).abs() < 1e-12));
    }
    #[test]
    fn tolerates_jittered_snapshots_and_rejects_bad_calibration() {
        let (mut c, q) = fixture();
        let mut x = Tracker::new(c, q).unwrap();
        let mut delayed = q;
        delayed.now_us = 50000;
        assert!(x.advance(delayed).is_ok());
        assert_eq!(x.advance(delayed).unwrap().travel, [0., 0.]);
        c.scale[1] = f64::NAN;
        assert_eq!(Tracker::new(c, q).unwrap_err(), Fault::Calibration);
    }
}
