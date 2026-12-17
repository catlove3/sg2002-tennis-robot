//! Single outward leg, grip, one left return and one release. Positive yaw is left.
//! The start reference, Kalman estimates and odometry affect speed and steering.
//! Neither the pick nor the release can be authorized by a predicted observation.
use super::settings::Tune;
use crate::{
    bucket::BucketResult,
    config::Config,
    detector::Detection,
    robot::ball_bottom_clipped,
    tracking::{BallTracker, Estimate},
};
use court_predict::{
    geom::{angle, Point, Pose},
    wheels::{RpmIntegrator, Wheels},
    Chassis, Dynamics,
};
use std::{io, time::Duration};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Travel {
    pub pose: Pose,
    pub speed: f64,
    pub omega: f64,
    pub rpm: [i16; 2],
}

pub(super) struct Odom {
    pub now: Travel,
    chassis: Chassis,
    rpm: RpmIntegrator,
    filter: Option<Wheels>,
}
impl Odom {
    pub fn new(t: Tune, ppr: u16) -> Self {
        let pitch = std::f64::consts::PI * t.wheel_mm as f64 / 1000. / ppr as f64;
        let chassis = Chassis {
            counts_per_turn: [ppr as f64; 2],
            metres: [-pitch, pitch],
            track: t.track_mm as f64 / (10. * t.yaw_percent as f64),
        };
        Self {
            now: Travel::default(),
            chassis,
            rpm: RpmIntegrator::new(chassis).unwrap(),
            filter: None,
        }
    }
    pub fn sample(&mut self, us: u64, rpm: [i16; 2]) -> io::Result<()> {
        let bad = |_| io::Error::other("wheel timeline");
        let snap = self.rpm.sample(us, rpm).map_err(bad)?;
        self.now.rpm = rpm;
        match &mut self.filter {
            Some(w) => {
                let delta = w.observe(snap).map_err(bad)?;
                let [advance, turn] = self.chassis.twist(delta);
                self.now.pose = self.now.pose.arc(advance, turn);
                let m = w.at(us).map_err(bad)?;
                self.now.speed = m.v;
                self.now.omega = m.omega;
            }
            None => {
                self.filter =
                    Some(Wheels::new(self.chassis, Dynamics::default(), snap).map_err(bad)?);
            }
        }
        Ok(())
    }
    /// The chassis was braked for a blocking arm sequence. Do not integrate
    /// the last measured nonzero wheel velocity over that whole interval.
    pub fn rest(&mut self) {
        self.filter = None;
        self.rpm = RpmIntegrator::new(self.chassis).unwrap();
        self.now.rpm = [0, 0];
        self.now.speed = 0.;
        self.now.omega = 0.;
    }
}
impl Travel {
    pub fn stopped(self) -> bool {
        self.rpm.iter().all(|r| r.unsigned_abs() <= 5)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Action {
    Brake,
    Drive(i32, i32),
    Pick,
    Release,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct View<'a> {
    pub stamp: u64, // microseconds after process start, acquisition return
    pub now: u64,   // inference and wheel feedback already available
    pub w: i32,
    pub h: i32,
    pub balls: &'a [Detection],
    pub red: Option<BucketResult>,
    pub car: Travel,
}

pub(super) struct Plan {
    t: Tune,
    cfg: Config,
    tracker: BallTracker,
    scale: f32,
    // Image coordinates: -1 searches left, +1 searches right.
    search_side: i32,
    pub estimate: Option<Estimate>,
    pub returning: bool,
    pub bin_error: f64,
    pub preview: f32,
}

impl Plan {
    pub fn new(t: Tune, cfg: Config) -> Self {
        Self {
            t,
            cfg,
            tracker: BallTracker::default(),
            scale: 0.,
            search_side: -1,
            estimate: None,
            returning: false,
            bin_error: 0.,
            preview: 0.,
        }
    }

    pub fn camera_braked(&mut self) {
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.;
    }

    pub fn after_pick(&mut self) {
        self.camera_braked();
        self.returning = true;
    }

    fn steer(&self, speed: i32, right: i32) -> Action {
        let bias = if self.cfg.chassis.turn_reverse {
            -right
        } else {
            right
        };
        Action::Drive(speed + bias, speed - bias)
    }

    pub fn step(&mut self, v: View<'_>) -> Action {
        let ahead = v.now.saturating_sub(v.stamp) as f64 * 1e-6 + self.t.lead_ms as f64 * 0.001;
        if self.returning {
            self.home(v, ahead)
        } else {
            self.out(v, ahead as f32)
        }
    }

    fn out(&mut self, v: View<'_>, ahead: f32) -> Action {
        let t = self.t;
        let stamp = Duration::from_micros(v.stamp);
        self.preview = 0.;
        self.estimate = self.tracker.observe(stamp, v.w, v.h, v.balls);
        // A new ball can appear outside the old track. Seed it on this frame.
        if self.estimate.is_none() && !v.balls.is_empty() {
            self.tracker.reset();
            self.estimate = self.tracker.observe(stamp, v.w, v.h, v.balls);
        }
        let Some(e) = self.estimate else {
            // Valid image with no ball. Pivot towards the last sighting.
            // A turn changes the image coordinates of a stationary ball.
            self.tracker.reset();
            return self.steer(0, self.search_side * t.search);
        };
        let target = &v.balls[e.index];
        let b = target.bbox;
        let area = b.w * b.h / (v.w * v.h) as f32;
        let aim = v.w / 2 + t.aim_px;
        let raw = b.x.round() as i32 - aim;
        if raw != 0 {
            self.search_side = raw.signum();
        }
        let centered = raw.abs() <= t.center_px;
        let close = self.cfg.grab.grab_area;
        let c = self.cfg.chassis;
        // Correct overshoot on live images. Re-evaluate on every frame,
        // including while reversing, so the first usable box ends the retreat.
        if area >= self.cfg.grab.grab_area_max || ball_bottom_clipped(target, v.h) {
            return self.steer(-c.backward_speed, 0);
        }
        if centered && area >= close {
            return if v.car.stopped() {
                Action::Pick
            } else {
                Action::Brake
            };
        }
        if !centered && area >= c.turn_inplace_area.min(close) {
            return self.steer(0, raw.signum() * t.search);
        }

        // From the one-metre start, inverse square root of box area tracks range.
        if self.scale == 0. {
            self.scale = e.area.sqrt();
        }
        let coast = (v.car.speed as f32 / self.scale).max(-e.range_rate);
        self.preview = (e.area.sqrt().recip() - coast * ahead).max(1.).powi(-2);
        if centered && v.car.speed > 0. && !v.car.stopped() && self.preview >= close {
            return Action::Brake;
        }
        let size = area.max(self.preview);
        let speed = if size < c.chase_far_area {
            t.far
        } else if size < c.chase_mid_area {
            t.mid
        } else {
            t.near
        };
        let x = (e.cx + e.vx_px_s * ahead - aim as f32) as i32;
        let bias = if x.abs() <= c.lane_break_px {
            0
        } else {
            (x / 6).clamp(-c.turn_pulse_speed_diff, c.turn_pulse_speed_diff)
        };
        self.steer(speed, bias)
    }

    fn home(&mut self, v: View<'_>, ahead: f64) -> Action {
        let t = self.t;
        let cfg = self.cfg.bucket;
        let goal = Point::new(
            t.bin_forward_mm as f64 * 0.001,
            t.bin_left_mm as f64 * 0.001,
        );
        self.bin_error = angle(v.car.pose.predict(goal).bearing - v.car.omega * ahead);
        let Some(r) = v.red else {
            // Turn towards the surveyed bin. No forward travel without red pixels.
            let speed = if self.bin_error.abs() > 0.65 {
                t.return_turn
            } else {
                t.search
            };
            return self.steer(0, -speed * self.bin_error.signum() as i32);
        };
        let x = r.cx - v.w / 2 - t.bin_aim_px;
        let centered = x.abs() <= cfg.center_dead_zone.max(v.w / 20);
        let near = r.area_ratio >= cfg.area_brake;
        let at_bin = r.area_ratio >= cfg.area_deposit;
        if centered && at_bin {
            return if v.car.stopped() {
                Action::Release
            } else {
                Action::Brake
            };
        }
        if x.abs() > 94 || ((near || at_bin) && !centered) {
            return self.steer(0, x.signum() * t.search);
        }
        let next = x as f64 + v.car.omega * ahead * 754.;
        let bias = if x.abs() <= cfg.center_dead_zone {
            0
        } else {
            ((next / 7.) as i32).clamp(-cfg.max_bias, cfg.max_bias)
        };
        self.steer(if near { t.creep } else { t.carry }, bias)
    }
}
