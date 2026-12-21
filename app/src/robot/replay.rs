//! Host-side, first-approach evaluator. Runs the same steering, speed,
//! association, hysteresis and time-based grasp gate as the live hunter.
//! It has no serial endpoints. Stops at the decision to grasp or back off,
//! before moving an arm, and thus cannot measure successful deposits.

use super::*;
use crate::motor::Motion;
use crate::tracking::{largest, BallTracker, Estimate, TrackingMode};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    Approach,
    RequestGrab,
    RequestBackoff,
    Stale,
}

#[derive(Debug, Clone, Copy)]
pub struct Decision {
    pub selected: Option<usize>,
    pub estimate: Option<Estimate>,
    pub filtered_area: f32,
    pub motion: Motion,
    pub outcome: Outcome,
}

pub struct Approach {
    mode: TrackingMode,
    tracker: BallTracker,
    robot: RobotState,
    motor: Motor,
    arm: Arm,
    origin: Instant,
    brake_lead: Duration,
    previous: Option<Duration>,
    offset: Option<i32>,
}

impl Approach {
    pub fn new(mode: TrackingMode) -> Self {
        Self {
            mode,
            tracker: BallTracker::default(),
            robot: RobotState::default(),
            motor: Motor::mock(),
            arm: Arm::mock(),
            origin: Instant::now(),
            brake_lead: Duration::ZERO,
            previous: None,
            offset: None,
        }
    }

    pub fn with_brake_lead(mut self, lead: Duration) -> Self {
        self.brake_lead = lead.min(Duration::from_millis(180));
        self
    }

    pub fn reset(&mut self) {
        self.tracker.reset();
        self.robot = RobotState::default();
        self.previous = None;
        self.offset = None;
        self.motor.standby();
    }

    /// Pass the frame's capture-completion timestamp and its decision delay.
    /// A terminal decision is reported once. Continuing starts a new approach.
    pub fn step(
        &mut self,
        stamp: Duration,
        delay: Duration,
        width: i32,
        height: i32,
        boxes: &[Detection],
    ) -> Decision {
        if !matches!(self.robot.grab_phase, GrabPhase::Idle)
            || self
                .previous
                .is_some_and(|prev| stamp <= prev || stamp - prev > hunter::MAX_OBSERVATION_DELAY)
        {
            self.reset();
        }
        if delay > hunter::MAX_OBSERVATION_DELAY || width <= 0 || height <= 0 {
            self.reset();
            return Decision {
                selected: None,
                estimate: None,
                filtered_area: 0.0,
                motion: Motion::Brake,
                outcome: Outcome::Stale,
            };
        }
        self.previous = Some(stamp);
        let estimate = if self.mode == TrackingMode::Off {
            None
        } else {
            self.tracker.observe(stamp, width, height, boxes)
        };
        let active = self.mode == TrackingMode::Kalman;
        let selected = if active {
            estimate.map(|e| e.index)
        } else {
            largest(boxes, width, height)
        };
        let obs = Observation {
            detection: selected.map(|i| &boxes[i]),
            estimate: if active { estimate } else { None },
            width,
            height,
            delay,
            decision_at: self.origin + stamp + delay,
            brake_lead: self.brake_lead,
        };
        self.offset = handle_detections(
            obs,
            self.offset,
            &mut self.robot,
            &mut self.motor,
            &mut self.arm,
        );
        let outcome = match self.robot.grab_phase {
            GrabPhase::Turn => Outcome::RequestGrab,
            GrabPhase::Backoff => Outcome::RequestBackoff,
            GrabPhase::Idle => Outcome::Approach,
            _ => unreachable!("the unactuated approach stops before maneuvers"),
        };
        Decision {
            selected,
            estimate,
            filtered_area: self.robot.gate.ema,
            motion: self.motor.motion(),
            outcome,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detector::Box2d;

    #[test]
    fn synthetic_clock_drives_the_production_dwell_and_gap_reset() {
        let b = [Detection {
            bbox: Box2d {
                x: 320.0,
                y: 240.0,
                w: 375.0,
                h: 375.0,
            },
            score: 0.9,
            ..Default::default()
        }];
        let mut a = Approach::new(TrackingMode::Off);
        for ms in [0, 100, 200, 600, 700, 800, 899] {
            let d = a.step(Duration::from_millis(ms), Duration::ZERO, 640, 480, &b);
            assert_eq!(d.outcome, Outcome::Approach);
            assert_eq!(d.motion, Motion::Brake);
        }
        assert_eq!(
            a.step(Duration::from_millis(900), Duration::ZERO, 640, 480, &b)
                .outcome,
            Outcome::RequestGrab
        );
        assert_eq!(
            a.step(Duration::from_millis(950), Duration::ZERO, 640, 480, &b)
                .outcome,
            Outcome::Approach
        );
        assert_eq!(
            a.step(
                Duration::from_millis(980),
                Duration::from_secs(1),
                640,
                480,
                &b
            )
            .outcome,
            Outcome::Stale
        );
    }
}
