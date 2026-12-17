//! Pollable acknowledgement state machine. Position and grip sensors are
//! separate. A clock alone can never authorize a departure or count a score.
use crate::{control::Receipt, course::Kind, Fault};
#[derive(Clone, Copy, Debug)]
pub struct Feedback {
    pub elapsed_ms: u32,
    /// Normalized positions from joint feedback, zero at the lower stop.
    pub lift: f64,
    pub jaw_open: f64,
    pub loaded: bool,
    pub clear: bool,
    pub home: bool,
}
pub struct Monitor {
    kind: Kind,
    overlap: bool,
    reset: bool,
    last_ms: u32,
    seen_loaded: bool,
    clear_samples: u8,
    deadline_ms: u32,
}
impl Monitor {
    pub fn start(kind: Kind, overlap: bool, reset: bool, deadline_ms: u32) -> Result<Self, Fault> {
        if !(100..=6000).contains(&deadline_ms) {
            return Err(Fault::Calibration);
        }
        Ok(Self {
            kind,
            overlap,
            reset,
            last_ms: 0,
            seen_loaded: false,
            clear_samples: 0,
            deadline_ms,
        })
    }
    pub fn poll(&mut self, f: Feedback) -> Result<Option<Receipt>, Fault> {
        if f.elapsed_ms > self.deadline_ms {
            return Err(Fault::Deadline);
        }
        if !(self.last_ms + 1..=self.last_ms + 60).contains(&f.elapsed_ms)
            || !(0.0..=1.).contains(&f.lift)
            || !(0.0..=1.).contains(&f.jaw_open)
        {
            return Err(Fault::Actuator);
        }
        self.last_ms = f.elapsed_ms;
        let (ready, receipt) = match self.kind {
            Kind::Ball => {
                if (self.seen_loaded && !f.loaded) || (f.loaded && f.jaw_open > 0.65) {
                    return Err(Fault::Grip);
                }
                self.seen_loaded |= f.loaded;
                (
                    f.loaded
                        && f.clear
                        && f.lift >= if self.overlap { 0.33 } else { 0.999 }
                        && (0.1..=0.60).contains(&f.jaw_open),
                    Receipt::Held,
                )
            }
            Kind::Bin => {
                if self.clear_samples > 0 && f.loaded {
                    return Err(Fault::Release);
                }
                (
                    !f.loaded
                        && f.jaw_open >= if self.overlap { 0.535 } else { 0.995 }
                        && f.clear
                        && (!self.reset || self.overlap || f.home),
                    Receipt::Opened,
                )
            }
        };
        self.clear_samples = if ready { self.clear_samples + 1 } else { 0 };
        let needed = if self.kind == Kind::Ball { 1 } else { 2 };
        Ok((self.clear_samples >= needed).then_some(receipt))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn sample(t: u32) -> Feedback {
        Feedback {
            elapsed_ms: t,
            lift: 0.35,
            jaw_open: 0.4,
            loaded: true,
            clear: true,
            home: false,
        }
    }
    #[test]
    fn pickup_requires_grip_and_clearance() {
        let mut m = Monitor::start(Kind::Ball, true, false, 500).unwrap();
        for i in 1..=3 {
            assert_eq!(
                m.poll(Feedback {
                    clear: false,
                    ..sample(i * 20)
                }),
                Ok(None)
            );
        }
        assert_eq!(m.poll(sample(80)), Ok(Some(Receipt::Held)));
        assert_eq!(
            m.poll(Feedback {
                loaded: false,
                ..sample(120)
            }),
            Err(Fault::Grip)
        );
    }
    #[test]
    fn drop_keeps_two_clear_unloaded_reports() {
        let mut m = Monitor::start(Kind::Bin, true, true, 500).unwrap();
        let open = Feedback {
            loaded: false,
            jaw_open: 1.,
            ..sample(40)
        };
        assert_eq!(
            m.poll(Feedback {
                clear: false,
                ..open
            }),
            Ok(None)
        );
        assert_eq!(
            m.poll(Feedback {
                elapsed_ms: 80,
                ..open
            }),
            Ok(None)
        );
        assert_eq!(
            m.poll(Feedback {
                elapsed_ms: 120,
                ..open
            }),
            Ok(Some(Receipt::Opened))
        );
    }
    #[test]
    fn open_is_not_an_empty_hand() {
        let mut m = Monitor::start(Kind::Bin, true, true, 100).unwrap();
        for i in 1..=5 {
            assert_eq!(
                m.poll(Feedback {
                    jaw_open: 1.,
                    ..sample(i * 20)
                }),
                Ok(None)
            );
        }
        assert_eq!(m.poll(sample(120)), Err(Fault::Deadline));
    }
    #[test]
    fn no_overlap_needs_rest_and_fresh_reply() {
        let mut m = Monitor::start(Kind::Bin, false, true, 500).unwrap();
        for i in 1..=3 {
            assert_eq!(
                m.poll(Feedback {
                    loaded: false,
                    jaw_open: 1.,
                    ..sample(i * 20)
                }),
                Ok(None)
            );
        }
        assert_eq!(m.poll(sample(60)), Err(Fault::Actuator));
    }
}

/// Feed-forward from a measured lift position. The cubic profile and stage
/// durations are the bench fixture. The actual ACK remains mandatory. This
/// estimate only selects when to take the next independent rim measurement.
pub(crate) fn remaining_lift(f: Feedback, prepaid: f64) -> f64 {
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..16 {
        let p = 0.5 * (lo + hi);
        if p * p * (3. - 2. * p) < f.lift {
            lo = p;
        } else {
            hi = p;
        }
    }
    let fraction = 0.5 * (lo + hi);
    let elapsed = f.elapsed_ms as f64 * 0.001;
    let used = 0.401 + 0.197 + 0.080 + 0.496 * fraction;
    // The open descent can have overlapped an arbitrary part of motion.
    // Solve both the complete-preposition and partial-preposition cases.
    let scale = (elapsed + prepaid) / used;
    let scale = scale.min(elapsed / (used - 0.242));
    (1. - fraction) * 0.496 * scale
}

#[test]
fn predicted_lift_accounts_for_preposition_and_clocks() {
    let f = |t| Feedback {
        lift: 0.5,
        elapsed_ms: t,
        jaw_open: 0.4,
        clear: true,
        loaded: true,
        home: false,
    };
    assert!((remaining_lift(f(926), 0.) - 0.248).abs() < 1e-4);
    assert!((remaining_lift(f(684), 0.8) - 0.248).abs() < 1e-4);
    assert!((remaining_lift(f(776), 0.15) - 0.248).abs() < 1e-4);
}
