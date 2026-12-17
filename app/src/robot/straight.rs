//! One bounded straight drive for system identification. Never steers,
//! searches, reverses or engages a gripper. Stop is irreversible in a run.

use super::{ball_area_ratio, ball_bottom_clipped, scaled_center_margin, MAX_OBSERVATION_DELAY};
use crate::{
    config::Config,
    detector::Detection,
    motor::{wheel_pwm, Motor},
};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug)]
pub struct BrakeTest {
    pub speed: i32,
    pub area: f32,
}

impl BrakeTest {
    pub fn validate(self, cfg: &Config) -> Result<(), &'static str> {
        if !(20..=35).contains(&self.speed)
            || self.speed > cfg.chassis.chase_speed_far
            || !(0.03..=0.225).contains(&self.area)
            || self.area > 0.90 * cfg.grab.grab_area
        {
            return Err("brake test needs speed 20..35 (at most chase_speed_far), area 0.03..0.225 (at most 90% of grab_area)");
        }
        let command = wheel_pwm(self.speed, cfg.motor.min_speed, cfg.motor.speed_scale);
        if !(1..=35).contains(&command) {
            return Err("brake test needs a mapped wheel command in 1..35");
        }
        Ok(())
    }
}

#[derive(Default)]
pub(super) struct Straight {
    idle_samples: u32,
    sightings: u32,
    last: Option<Instant>,
    moving: Option<Instant>,
    brake: Option<Instant>,
    last_motion: Option<Instant>,
    stopped_samples: u32,
    split_samples: u32,
    dimensions: Option<(i32, i32)>,
    area_ema: f32,
    checkpoint: Option<(Instant, f32)>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Status {
    Running,
    Done,
    Abort(&'static str),
}

impl Straight {
    fn decision(
        &mut self,
        plan: BrakeTest,
        now: Instant,
        w: i32,
        h: i32,
        boxes: &[Detection],
    ) -> Status {
        if self
            .last
            .is_some_and(|t| now <= t || now - t > MAX_OBSERVATION_DELAY)
        {
            return Status::Abort("observation gap");
        }
        self.last = Some(now);
        if *self.dimensions.get_or_insert((w, h)) != (w, h) {
            return Status::Abort("camera resolution changed");
        }
        let [ball] = boxes else {
            return Status::Abort("expected exactly one ball");
        };
        if !crate::tracking::valid_box(ball, w, h)
            || ball.cls != 0
            || ball.batch_idx != 0
            || ball.score < 0.6
            || ball_bottom_clipped(ball, h)
            || (ball.bbox.x - w as f32 / 2.).abs() > scaled_center_margin(w).min(w / 16) as f32
        {
            return Status::Abort("lost alignment, clipped or weak ball detection");
        }
        let area = ball_area_ratio(ball, w, h);
        self.area_ema = if self.area_ema == 0. {
            area
        } else {
            self.area_ema + 0.2 * (area - self.area_ema)
        };
        if let Some(brake) = self.brake {
            // Keep observing after the first brake so deceleration, camera
            // lag and the encoder's own sampling delay are visible.
            if now - brake >= Duration::from_millis(1200) {
                return Status::Abort("wheel response or stop not confirmed");
            }
        } else if let Some(since) = self.moving {
            if now - since >= Duration::from_secs(10) {
                return Status::Abort("straight drive time limit");
            }
            let allowed = if self.last_motion.is_some() { 400 } else { 900 };
            if now - self.last_motion.unwrap_or(since) >= Duration::from_millis(allowed) {
                return Status::Abort("no simultaneous positive wheel readings");
            }
            if area >= plan.area {
                self.brake = Some(now);
            } else if let Some((then, initial)) = self.checkpoint {
                // Positive encoder readings can coexist with a lifted wheel,
                // slipping tyres, a frozen camera or the wrong motor polarity.
                if self.area_ema < initial * 0.70 {
                    return Status::Abort("target receding");
                }
                if now - then >= Duration::from_millis(1500) {
                    if self.area_ema < initial * 1.03 {
                        return Status::Abort("no sustained visual approach");
                    }
                    self.checkpoint = Some((now, self.area_ema));
                }
            }
        } else {
            if area >= plan.area * 0.90 {
                return Status::Abort("insufficient starting distance");
            }
            self.sightings += 1;
            if self.sightings >= 3 && self.idle_samples >= 2 {
                self.moving = Some(now);
                self.checkpoint = Some((now, self.area_ema));
            }
        }
        Status::Running
    }

    pub(super) fn step(
        &mut self,
        plan: BrakeTest,
        now: Instant,
        w: i32,
        h: i32,
        boxes: &[Detection],
        motor: &mut Motor,
    ) -> Status {
        let result = self.decision(plan, now, w, h, boxes);
        if result == Status::Running && self.moving.is_some() && self.brake.is_none() {
            motor.forward(plan.speed);
        } else {
            motor.brake();
        }
        result
    }

    pub(super) fn wheels(&mut self, now: Instant, rpm: [i16; 2]) -> Status {
        if self.moving.is_none() {
            if rpm != [0, 0] {
                return Status::Abort("wheel motion before start");
            }
            self.idle_samples += 1;
        } else if rpm.iter().any(|&v| v < 0) {
            return Status::Abort("reverse wheel feedback in forward test");
        } else if let Some(brake) = self.brake {
            if now - brake >= Duration::from_millis(1200) {
                return Status::Abort("late stop feedback");
            }
            if rpm == [0, 0] {
                self.stopped_samples += 1;
                if self.stopped_samples >= 2
                    && self.last_motion.is_some()
                    && now - brake >= Duration::from_millis(650)
                {
                    return Status::Done;
                }
            } else {
                self.stopped_samples = 0
            }
        } else {
            if (rpm[0] == 0) != (rpm[1] == 0) {
                self.split_samples += 1;
                if self.split_samples >= 2 {
                    return Status::Abort("only one wheel responding");
                }
            } else {
                self.split_samples = 0;
            }
            if rpm.iter().all(|&v| v > 0) {
                self.last_motion = Some(now);
            }
        }
        Status::Running
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{detector::Box2d, motor::Motion};

    const PLAN: BrakeTest = BrakeTest {
        speed: 20,
        area: 0.12,
    };
    fn ms(n: u64) -> Duration {
        Duration::from_millis(n)
    }
    fn sample(diameter: f32) -> Detection {
        Detection {
            bbox: Box2d {
                x: 320.,
                y: 220.,
                w: diameter,
                h: diameter,
            },
            score: 0.88,
            ..Default::default()
        }
    }

    fn drive(t: Instant, motor: &mut Motor) -> Straight {
        let mut test = Straight::default();
        for i in 0..4 {
            let now = t + ms(i * 60);
            assert_eq!(
                test.step(PLAN, now, 640, 480, &[sample(100.)], motor),
                Status::Running
            );
            if i % 2 == 0 {
                assert_eq!(test.wheels(now + ms(1), [0, 0]), Status::Running);
            }
            assert_eq!(
                motor.motion(),
                if i == 3 {
                    Motion::Drive(20, 20)
                } else {
                    Motion::Brake
                }
            );
        }
        test
    }

    #[test]
    fn validate_physical_calibration_before_opening_chassis() {
        let mut cfg = Config::default();
        cfg.motor.min_speed = 20;
        cfg.motor.speed_scale = 65;
        cfg.chassis.chase_speed_far = 35;
        cfg.grab.grab_area = 0.25;
        assert!(BrakeTest {
            speed: 35,
            area: 0.225
        }
        .validate(&cfg)
        .is_ok());
        cfg.chassis.chase_speed_far = 19;
        assert!(PLAN.validate(&cfg).is_err());
        cfg.chassis.chase_speed_far = 35;
        cfg.grab.grab_area = 0.13;
        assert!(PLAN.validate(&cfg).is_err());
        cfg.grab.grab_area = 0.25;
        cfg.motor.min_speed = 70;
        assert!(PLAN.validate(&cfg).is_err());
        cfg.motor.speed_scale = 1;
        assert!(PLAN.validate(&cfg).is_err());
    }

    #[test]
    fn stops_once_and_checks_fresh_zero_samples() {
        let t = Instant::now();
        let mut motor = Motor::mock();
        let mut test = drive(t, &mut motor);
        assert_eq!(test.wheels(t + ms(240), [24, 23]), Status::Running);
        assert_eq!(
            test.step(PLAN, t + ms(310), 640, 480, &[sample(200.)], &mut motor),
            Status::Running
        );
        assert_eq!(motor.motion(), Motion::Brake);
        for (ms_after, rpm) in [
            (100, [0, 0]),
            (230, [0, 0]),
            (400, [3, 3]),
            (600, [0, 0]),
            (760, [0, 0]),
        ] {
            let now = t + ms(310 + ms_after);
            assert_eq!(
                test.step(PLAN, now, 640, 480, &[sample(100.)], &mut motor),
                Status::Running
            );
            assert_eq!(motor.motion(), Motion::Brake);
            assert_eq!(
                test.wheels(now + ms(1), rpm),
                if ms_after == 760 {
                    Status::Done
                } else {
                    Status::Running
                }
            );
        }
    }

    #[test]
    fn rejects_missing_or_ambiguous_observations_and_clock_gaps() {
        let t = Instant::now();
        let mut m = Motor::mock();
        let good = sample(100.);
        let mut left = good;
        left.bbox.x = 279.;
        let mut clipped = good;
        clipped.bbox.y = 430.;
        let mut weak = good;
        weak.score = 0.59;
        let mut bad = good;
        bad.cls = 1;
        for observations in [
            vec![],
            vec![good, good],
            vec![left],
            vec![clipped],
            vec![weak],
            vec![bad],
        ] {
            let mut s = drive(t, &mut m);
            assert!(matches!(
                s.step(PLAN, t + ms(240), 640, 480, &observations, &mut m),
                Status::Abort(_)
            ));
            assert_eq!(m.motion(), Motion::Brake);
        }
        for (h, after) in [(480, 421), (480, 180), (360, 240)] {
            let mut s = drive(t, &mut m);
            assert!(matches!(
                s.step(PLAN, t + ms(after), 640, h, &[good], &mut m),
                Status::Abort(_)
            ));
            assert_eq!(m.motion(), Motion::Brake);
        }
        let mut s = Straight::default();
        assert!(matches!(
            s.step(PLAN, t, 640, 480, &[sample(190.)], &mut m),
            Status::Abort(_)
        ));
        assert_eq!(m.motion(), Motion::Brake);
    }

    #[test]
    fn rejects_motion_before_start_reverse_or_one_unresponsive_wheel() {
        let t = Instant::now();
        let mut m = Motor::mock();
        let mut s = Straight::default();
        assert!(matches!(s.wheels(t, [1, 0]), Status::Abort(_)));
        let mut s = drive(t, &mut m);
        assert!(matches!(s.wheels(t + ms(240), [-10, 19]), Status::Abort(_)));
        let mut s = drive(t, &mut m);
        assert_eq!(s.wheels(t + ms(240), [0, 19]), Status::Running);
        assert!(matches!(s.wheels(t + ms(360), [0, 17]), Status::Abort(_)));
    }

    #[test]
    fn rejects_frozen_scene_stalled_drive_and_unconfirmed_stop() {
        let t = Instant::now();
        let mut m = Motor::mock();
        for (rpm, abort_ms, diameter) in [
            ([22, 20], 1500, 100.),
            ([0, 0], 900, 100.),
            ([0, 0], 1300, 200.),
        ] {
            let mut s = drive(t, &mut m);
            for dt in (100..=abort_ms).step_by(100) {
                let now = t + ms(180 + dt);
                let state = s.step(PLAN, now, 640, 480, &[sample(diameter)], &mut m);
                if dt == abort_ms {
                    assert!(matches!(state, Status::Abort(_)));
                    assert_eq!(m.motion(), Motion::Brake);
                } else {
                    assert_eq!(state, Status::Running);
                    assert_eq!(s.wheels(now, rpm), Status::Running);
                }
            }
        }
    }
}
