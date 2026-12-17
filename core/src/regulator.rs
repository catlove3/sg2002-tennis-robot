//! Encoder-based stop decisions for the replay backend. Inputs are shaft
//! snapshots, estimated distances and measured braking. No simulator pose,
//! event ID or motor command transport is used here.
//!
//! Evaluate once per fresh control tick, immediately on entering an approach
//! and after the initial pulse interval for independent movements. On ANY
//! error the caller must brake both wheels and abort the current action.
use crate::{
    counted::Arrival,
    encoder::{EncoderConfig, Reading, Tracker},
    Fault,
};

const PERIOD_US: u64 = 10_000;
const HALF_PERIOD: f64 = 0.005;
const FIRST_PULSE_US: u64 = 18_000;
const MAX_GAP_US: u64 = 25_000;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Directive {
    Continue,
    /// Planned codes before the steady-speed inverse mapping.
    Slow([u8; 2]),
    /// One wheel reached the predicted endpoint during a metered feed.
    BrakeLeft,
    BrakeRight,
    /// Stop both wheels, skip any pending second part of this approach.
    Brake,
    /// A non-final approach segment reached its time budget.
    ChangeSpeed,
}
#[derive(Debug, Copy, Clone)]
pub enum Segment {
    Pulse {
        /// Signed distance of the right shaft, in metres.
        metres: f64,
        pivot: bool,
        /// Only for a short, forward feed on a backend with individual brakes.
        separate: bool,
    },
    Approach {
        arrival: Arrival,
        levels: [u8; 2],
        top_m_s: f64,
    },
}
impl Segment {
    fn validate(self) -> Result<(), Fault> {
        match self {
            Self::Pulse {
                metres,
                pivot,
                separate,
            } => {
                if !(0.0..=3.5).contains(&metres.abs())
                    || metres == 0.
                    || (separate && (pivot || metres <= 0. || metres > 0.120))
                {
                    return Err(Fault::InvalidMotion);
                }
            }
            Self::Approach {
                arrival,
                levels,
                top_m_s,
            } => {
                if !(-3.5..=3.5).contains(&arrival.remaining_m)
                    || !(0.12..=0.52).contains(&top_m_s)
                    || !levels.into_iter().all(|p| (13..=65).contains(&p))
                {
                    return Err(Fault::InvalidMotion);
                }
            }
        }
        Ok(())
    }
}
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum Split {
    Paired,
    Separate,
    LeftDone,
    RightDone,
}

#[derive(Debug)]
pub struct Regulator {
    tracker: Tracker,
    rates: crate::wheels::Wheels,
    segment: Segment,
    travel: [f64; 2],
    brake_s: f64,
    start: u64,
    previous: Option<u64>,
    deadline: u64,
    split: Split,
    slowed: bool,
    finished: bool,
    servo: Option<crate::terminal::Servo>,
}

impl Regulator {
    pub fn new(
        config: EncoderConfig,
        first: Reading,
        segment: Segment,
        reference_s: f64,
        brake_s: f64,
    ) -> Result<Self, Fault> {
        segment.validate()?;
        if !(0.001..=30.).contains(&reference_s) || !(0.005..=0.4).contains(&brake_s) {
            return Err(Fault::Calibration);
        }
        let extra = match segment {
            Segment::Pulse { .. } => 0.420,
            Segment::Approach { arrival, .. } if arrival.last => 0.350,
            _ => 0.,
        };
        let deadline = first
            .now_us
            .checked_add(((reference_s + extra) * 1e6).round() as u64)
            .ok_or(Fault::BadFrame)?;
        // Estimate each endpoint at its actual age. The EKF uses a separate
        // tracker without extrapolation at motion boundaries.
        let tracker = Tracker::new(
            EncoderConfig {
                extrapolate: true,
                ..config
            },
            first,
        )?;
        let chassis = crate::field::Chassis{metres:config.scale,..crate::field::Chassis::stock()};
        let mut rates=crate::wheels::Wheels::new(chassis,Default::default(),first.previous)?;
        rates.observe(first.latest)?;
        Ok(Self {
            rates,
            tracker,
            segment,
            travel: [0.; 2],
            brake_s,
            start: first.now_us,
            previous: None,
            deadline,
            split: Split::Paired,
            slowed: false,
            finished: false,
            servo: None,
        })
    }
    pub fn track_target(&mut self, range:f64, bearing:f64, track:f64) -> Result<(),Fault> {
        self.servo = Some(crate::terminal::Servo::new(range, bearing, track)?);
        Ok(())
    }
    /// Absolute requested next poll time. Never continue a segment past
    /// its deadline while waiting for another encoder response.
    pub fn next_poll_us(&self) -> Option<u64> {
        if self.finished {
            return None;
        }
        let next = match self.previous {
            Some(t) => t.saturating_add(PERIOD_US),
            None if matches!(self.segment, Segment::Pulse { .. }) => {
                self.start.saturating_add(FIRST_PULSE_US)
            }
            None => self.start,
        };
        Some(self.deadline.min(next))
    }
    pub fn poll(&mut self, next: Reading) -> Result<Directive, Fault> {
        if self.finished {
            return Err(Fault::InvalidState);
        }
        // Latch the terminal state even on a failed reading.
        self.finished = true;
        let t = next.now_us;
        let prev = self.previous.unwrap_or(self.start);
        if t < prev || self.previous.is_some() && t == prev || t - prev > MAX_GAP_US {
            return Err(Fault::BadFrame);
        }
        // Conversion of two independently rounded clock readings can differ
        // by one microsecond at the boundary.
        if t > self.deadline.saturating_add(1) {
            return Err(Fault::Deadline);
        }
        let mut obs = self.tracker.advance(next)?;
        if next.previous.at_us>self.rates.last().at_us { self.rates.observe(next.previous)?; }
        self.rates.observe(next.latest)?;
        // The existing brake curve already accounts for coast, so predict only
        // to the control boundary. Leave integrated count travel unchanged.
        let predicted = self.rates.at(next.now_us)?.speed;
        // A short metered feed can finish on its first poll. During that
        // transient, smoothing must not postpone a measured wheel's stop.
        obs.speed = if matches!(self.segment, Segment::Pulse { separate: true, .. }) {
            std::array::from_fn(|i| predicted[i].max(obs.speed[i]))
        } else { predicted };
        self.previous = Some(t);
        for i in 0..2 {
            self.travel[i] += obs.travel[i]
        }
        let end = t.saturating_add(1) >= self.deadline;
        let directive = match self.segment {
            Segment::Pulse {
                metres,
                pivot,
                separate,
            } => {
                if t - self.start + 1 < FIRST_PULSE_US {
                    Directive::Continue
                } else {
                    self.pulse(metres, pivot, separate, obs.speed, end)?
                }
            }
            Segment::Approach {
                arrival,
                levels,
                top_m_s,
            } => {
                let v = ((obs.speed[0] + obs.speed[1]) * 0.5).max(0.);
                let remaining = arrival.remaining_m
                    - 0.5 * (self.travel[0] + self.travel[1])
                    - v * (self.brake_s + HALF_PERIOD);
                if remaining <= 0. {
                    Directive::Brake
                } else if end {
                    if arrival.last {
                        return Err(Fault::Deadline);
                    }
                    Directive::ChangeSpeed
                } else if let Some(servo) = &mut self.servo {
                    Directive::Slow(servo.levels(obs.travel, obs.speed, self.brake_s, top_m_s, remaining))
                } else if !self.slowed
                    && remaining < (if self.brake_s < 0.050 { 0.035 } else if self.brake_s > 0.105 { 0.035 } else { 0.120 }) * top_m_s
                {
                    self.slowed = true;
                    let ratio = if self.brake_s > 0.105 { 0.9 } else { 0.6 };
                    Directive::Slow(levels.map(|n| ((ratio * f64::from(n)).round() as u8).max(13)))
                } else {
                    Directive::Continue
                }
            }
        };
        self.finished = matches!(directive, Directive::Brake | Directive::ChangeSpeed);
        Ok(directive)
    }

    fn pulse(
        &mut self,
        metres: f64,
        pivot: bool,
        separate: bool,
        v: [f64; 2],
        end: bool,
    ) -> Result<Directive, Fault> {
        let goal = metres.abs();
        let lag = self.brake_s + HALF_PERIOD + if pivot && self.brake_s > 0.15 { -0.012 } else { 0. };
        let [l, r] = self.travel;
        if separate && self.split == Split::Paired && (r - l).abs() > 0.003 {
            self.split = Split::Separate;
        }
        if self.split != Split::Paired {
            let left = self.split == Split::LeftDone || l + v[0].max(0.) * lag >= goal;
            let right = self.split == Split::RightDone || r + v[1].max(0.) * lag >= goal;
            if left && right {
                return Ok(Directive::Brake);
            }
            if end {
                return Err(Fault::Deadline);
            }
            if self.split == Split::Separate {
                if left {
                    self.split = Split::LeftDone;
                    return Ok(Directive::BrakeLeft);
                }
                if right {
                    self.split = Split::RightDone;
                    return Ok(Directive::BrakeRight);
                }
            }
        } else {
            let measure = |left: f64, right: f64| {
                0.5 * metres.signum() * if pivot { right - left } else { right + left }
            };
            let predicted = measure(l, r) + measure(v[0], v[1]).max(0.) * lag;
            if predicted >= goal {
                return Ok(Directive::Brake);
            }
        }
        if end {
            return Err(Fault::Deadline);
        }
        Ok(Directive::Continue)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{course::Kind, encoder::Snapshot};
    fn read(t: u64, a: [i32; 2], b: [i32; 2]) -> Reading {
        let row = |at_us, raw| Snapshot { at_us, raw };
        Reading {
            now_us: t,
            previous: row(t - 10000, a),
            latest: row(t, b),
        }
    }
    fn config() -> EncoderConfig {
        EncoderConfig {
            scale: [-0.0001, 0.0001],
            update_speeds: true,
            extrapolate: false,
        }
    }
    fn start(segment: Segment, t: f64) -> Regulator {
        Regulator::new(config(), read(10000, [0; 2], [0; 2]), segment, t, 0.100).unwrap()
    }
    fn approach(remaining_m: f64, last: bool) -> Segment {
        Segment::Approach {
            arrival: Arrival {
                kind: Kind::Bin,
                remaining_m,
                last,
            },
            levels: [13, 65],
            top_m_s: 0.25,
        }
    }
    fn pulse(metres: f64, pivot: bool, separate: bool) -> Segment {
        Segment::Pulse {
            metres,
            pivot,
            separate,
        }
    }
    #[test]
    fn straight_forward_backward_and_both_pivot_signs() {
        for (m, turn, z) in [
            (0.020, false, [-20, 20]),
            (-0.020, false, [20, -20]),
            (0.020, true, [20, 20]),
            (-0.020, true, [-20, -20]),
        ] {
            let mut r = start(pulse(m, turn, false), 0.55);
            assert_eq!(r.next_poll_us(), Some(28000));
            let x = read(30000, [0; 2], z);
            assert_eq!(r.poll(x), Ok(Directive::Brake));
            assert_eq!(r.next_poll_us(), None);
            assert_eq!(r.poll(x), Err(Fault::InvalidState));
        }
    }
    #[test]
    fn stop_leading_wheel_once_then_both() {
        for (z, first) in [
            ([-40, 0], Directive::BrakeLeft),
            ([0, 40], Directive::BrakeRight),
        ] {
            let mut r = start(pulse(0.030, false, true), 0.2);
            assert_eq!(r.poll(read(30000, [0; 2], z)), Ok(first));
            assert_eq!(r.poll(read(40000, z, z)), Ok(Directive::Continue));
            assert_eq!(r.poll(read(50000, z, [-40, 40])), Ok(Directive::Brake));
        }
    }
    #[test]
    fn matched_feeds_brake_together() {
        let mut r = start(pulse(0.03, false, true), 0.45);
        assert_eq!(r.poll(read(30000, [0; 2], [-30, 30])), Ok(Directive::Brake));
    }
    #[test]
    fn approach_slows_just_once_and_stops_on_estimate() {
        let mut r = start(approach(0.020, true), 0.4);
        assert_eq!(r.next_poll_us(), Some(10000));
        assert_eq!(
            r.poll(read(10000, [0; 2], [0; 2])),
            Ok(Directive::Slow([13, 39]))
        );
        assert_eq!(r.poll(read(20000, [0; 2], [0; 2])), Ok(Directive::Continue));
        assert_eq!(r.poll(read(30000, [0; 2], [-20, 20])), Ok(Directive::Brake));
        assert_eq!(
            start(approach(-0.01, true), 0.4).poll(read(10000, [0; 2], [0; 2])),
            Ok(Directive::Brake)
        );
    }
    #[test]
    fn normal_speed_transition_is_distinct_from_bad_deadline() {
        let mut r = start(approach(0.3, false), 0.010);
        assert_eq!(
            r.poll(read(20000, [0; 2], [0; 2])),
            Ok(Directive::ChangeSpeed)
        );
        for (segment, t) in [
            (pulse(0.5, false, false), 450000),
            (approach(0.5, true), 380000),
        ] {
            let mut r = start(segment, 0.020);
            let mut last = 0;
            while let Some(at) = r.next_poll_us() {
                let result = r.poll(read(at, [0; 2], [0; 2]));
                if at == t {
                    assert_eq!(result, Err(Fault::Deadline))
                } else {
                    assert_eq!(result, Ok(Directive::Continue))
                }
                last = at;
                assert!(at <= t);
            }
            assert_eq!(last, t)
        }
    }
    #[test]
    fn stale_or_disordered_feedback_latches_fault() {
        for bad in [read(36000, [0; 2], [0; 2]), read(30000, [0; 2], [-70, 0])] {
            let mut r = start(pulse(0.2, false, false), 1.);
            assert!(r.poll(bad).is_err());
            assert_eq!(
                r.poll(read(31000, [0; 2], [0; 2])),
                Err(Fault::InvalidState)
            );
        }
        let mut r = start(approach(0.32, true), 1.);
        let stale = read(10000, [0; 2], [0; 2]);
        r.poll(stale).unwrap();
        assert_eq!(r.poll(stale), Err(Fault::BadFrame));
    }
    #[test]
    fn reject_inconsistent_feedback_requests() {
        for segment in [
            pulse(-0.060, false, true),
            pulse(0.050, true, true),
            pulse(0.16, false, true),
            pulse(0.0, false, false),
            pulse(f64::NAN, true, false),
            approach(f64::INFINITY, true),
        ] {
            assert!(
                Regulator::new(config(), read(10000, [0; 2], [0; 2]), segment, 1., 0.1).is_err()
            )
        }
    }
    #[test]
    fn extrapolates_fresh_reading_across_rollover_only() {
        let left = i32::MIN + 7;
        let right = i32::MAX - 7;
        let a = [left, right];
        let b = [left.wrapping_sub(20), right.wrapping_add(20)];
        let mut r = Regulator::new(
            config(),
            read(10000, a, a),
            pulse(0.024, false, false),
            1.,
            0.1,
        )
        .unwrap();
        let mut z = read(20000, a, b);
        z.now_us = 30000;
        assert_eq!(r.poll(z), Ok(Directive::Brake));
    }
}
