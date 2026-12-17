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
    let dt = b.at_us.checked_sub(a.at_us).ok_or(Fault::BadFrame)?;
    if dt == 0 && a != b || dt > 30_000_000 {
        return Err(Fault::BadFrame);
    }
    let mut d = [0.; 2];
    for j in 0..2 {
        // At most 30 s per interval, far below half a counter range.
        d[j] = f64::from(b.raw[j].wrapping_sub(a.raw[j])) * scale[j];
        if d[j].abs() > 0.55 * (dt as f64 * 1e-6) + scale[j].abs() * 2. {
            return Err(Fault::InvalidMotion);
        }
    }
    Ok(d)
}
impl EncoderConfig {
    fn estimate(self, r: Reading) -> Result<([f64; 2], [f64; 2]), Fault> {
        let age = r
            .now_us
            .checked_sub(r.latest.at_us)
            .ok_or(Fault::BadFrame)?;
        let dt = r
            .latest
            .at_us
            .checked_sub(r.previous.at_us)
            .ok_or(Fault::BadFrame)?;
        if age > 30_000 || !(4_000..=50_000).contains(&dt) {
            return Err(Fault::BadFrame);
        }
        let speed = travel(r.previous, r.latest, self.scale)?.map(|z| z / (dt as f64 * 1e-6));
        if speed.iter().any(|s| s.abs() > 0.6) {
            return Err(Fault::InvalidMotion);
        }
        let lead = if self.extrapolate {
            speed.map(|z| z * (age as f64 * 1e-6))
        } else {
            [0.; 2]
        };
        Ok((speed, lead))
    }
}
impl Tracker {
    pub(crate) fn boundary(&self)->u64 {self.prev.now_us}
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
    /// Project the ordered history between two endpoint snapshots. The
    /// endpoint reading supplies the velocity estimate. A late, impossible
    /// or inconsistent history must leave the tracker unchanged.
    pub(crate) fn along(
        &mut self,
        next: Reading,
        history: &[Snapshot],
        mut segment: impl FnMut([f64; 2]),
    ) -> Result<Observed, Fault> {
        if self.config.extrapolate || !self.config.update_speeds {
            return Err(Fault::Calibration);
        }
        if history.len() > 10 {
            return Err(Fault::BadFrame);
        }
        let mut trial = *self;
        let endpoint = trial.advance(next)?;
        let mut a = self.prev.latest;
        for &b in history {
            if b.at_us <= a.at_us
                || b.at_us >= next.latest.at_us
                || b.at_us == next.previous.at_us && b != next.previous
            {
                return Err(Fault::BadFrame);
            }
            // A retained sample must also be reachable from the other
            // measured point of the terminal velocity pair.
            if b.at_us < next.previous.at_us {
                travel(b, next.previous, self.config.scale)?;
            } else {
                travel(next.previous, b, self.config.scale)?;
            }
            segment(travel(a, b, self.config.scale)?);
            a = b;
        }
        segment(travel(a, next.latest, self.config.scale)?);
        *self = trial;
        Ok(endpoint)
    }
    /// Camera request is timestamped at the last read boundary. Reconstruct
    /// paired wheel displacements on either side of the exposure. Validate the
    /// whole path before exposing any part of it to the estimator.
    pub(crate) fn at_exposure(
        &mut self,
        next: Reading,
        history: &[Snapshot],
        before: f64,
        after: f64,
        mut apply: impl FnMut(bool, [f64; 2]),
    ) -> Result<Observed, Fault> {
        if !(0.0..=0.4).contains(&before) || !(0.0..=0.4).contains(&after) {
            return Err(Fault::BadFrame);
        }
        let start = self.prev.now_us;
        let shutter = start
            .checked_add((before * 1e6).round() as u64)
            .ok_or(Fault::BadFrame)?;
        let delivered = shutter
            .checked_add((after * 1e6).round() as u64)
            .ok_or(Fault::BadFrame)?;
        if delivered.abs_diff(next.now_us) > 2_000 || shutter > next.latest.at_us {
            return Err(Fault::BadFrame);
        }
        let mut trial = *self;
        let measured = trial.along(next, history, |_| {})?;
        let mut a = self.prev.latest;
        let points = history.iter().copied().chain([next.latest]);
        for b in points.clone() {
            if b.at_us - a.at_us > 50_000 {
                return Err(Fault::BadFrame);
            }
            a = b;
        }
        a = self.prev.latest;
        for b in points {
            let d = travel(a, b, self.config.scale)?;
            if b.at_us <= shutter {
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
    /// A repeated pair may serve two commands closer together than the
    /// acquisition period. It may not change or be used after expiry.
    pub fn advance(&mut self, next: Reading) -> Result<Observed, Fault> {
        if next.now_us < self.prev.now_us
            || next.previous.at_us < self.prev.previous.at_us
            || next.latest.at_us == self.prev.latest.at_us && next.previous != self.prev.previous
            || next.previous.at_us == self.prev.latest.at_us && next.previous != self.prev.latest
        {
            return Err(Fault::BadFrame);
        }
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
    fn exposure_is_interpolated_once_and_invalid_paths_are_atomic() {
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
        for (history, before, after) in [
            (vec![at(40000, 100), at(20000, 50)], 0.010, 0.040),
            (vec![], 0.049, 0.001),
            (vec![], 0.010, 0.060),
            (vec![at(40000, 2000)], 0.010, 0.040),
            (vec![], f64::NAN, 0.001),
        ] {
            assert!(t
                .at_exposure(end, &history, before, after, |_, _| panic!())
                .is_err());
        }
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
    fn curved_history_preserves_endpoint_and_rejects_false_samples() {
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
        for bad in [
            vec![mid, mid],
            vec![initial.latest],
            vec![next.latest],
            vec![Snapshot {
                raw: [-500, 50],
                ..next.previous
            }],
            vec![next.previous, mid],
            vec![mid; 11],
            vec![Snapshot {
                at_us: 61000,
                ..mid
            }],
        ] {
            assert!(tracker.along(next, &bad, |_| {}).is_err());
        }
        assert!(matches!(
            tracker.along(
                next,
                &[Snapshot {
                    raw: [i32::MAX, 0],
                    ..mid
                }],
                |_| {}
            ),
            Err(Fault::InvalidMotion)
        ));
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
        assert!(tracker.along(next, &[mid], |_| {}).is_err());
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
    fn reject_bad_snapshots_without_mutation() {
        let (mut c, q) = fixture();
        let mut x = Tracker::new(c, q).unwrap();
        for i in 0..8 {
            let mut bad = q;
            match i {
                0 => bad.now_us = 8000,
                1 => bad.now_us = 50000,
                2 => bad.latest.raw[0] = 1,
                3 => bad.previous.raw[0] = 2,
                4 => bad.latest.at_us = 9999,
                5 => bad.latest.at_us = 12001,
                6 => {
                    bad.latest.at_us += 1000;
                    bad.latest.raw[1] = 800000;
                }
                7 => bad.now_us = 11000,
                _ => unreachable!(),
            }
            assert!(x.advance(bad).is_err());
        }
        assert_eq!(x.advance(q).unwrap().travel, [0., 0.]);
        c.scale[1] = f64::NAN;
        assert_eq!(Tracker::new(c, q).unwrap_err(), Fault::Calibration);
    }
}
