//! Synchronous, bounded route execution for deterministic replay.
//! There is no device implementation here. A backend must stop the wheels on
//! a transport failure and enforce an independent command timeout.
use crate::tactics::tactics;
use crate::tuning::policy;
use crate::{
    calibration::{Calibration, Pulse},
    counted::{Arrival, Counted},
    course::{Course, Kind, Leg},
    driver::Estimate,
    encoder::{EncoderConfig, Reading, Tracker},
    geom::{angle, Point, Pose},
    motion::{Cruise, Response, Rolling, PIVOT_WAIT},
    vision::Frame,
    Fault,
};

#[cfg(test)]
#[path = "tracking_tests.rs"]
mod tracking_tests;
#[path = "verified.rs"]
pub mod verified;

#[derive(Clone, Copy, Debug)]
pub enum Command {
    Pulse {
        key: u32,
        cmd: Pulse,
        pivot: bool,
        wait: f64,
    },
    Cruise {
        key: u32,
        cmd: Cruise,
    },
    Brake {
        key: u32,
        wait: f64,
    },
    Still {
        seconds: f64,
    },
}
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Receipt {
    Held,
    Opened,
}
/// Includes the original capture and inference. The platform must monitor
/// both wheels and stop on timeout even if a camera call never returns.
pub const GAP_US: u64 = 130_000;
pub const GAP_METRES: f64 = 0.040;
// At 260 mm/s a full 130 ms retry costs 33.8 mm. At higher speeds
// keep the first frame and let the normal brake/reacquisition path run.
const GAP_MAX_SPEED: f64 = 0.260;
pub trait Backend {
    /// Use the joint pose/landmark posterior throughout the physical run.
    /// Requires tracked wheels and serial, timestamped observations.
    fn predictive_vision(&self) -> bool {
        false
    }
    /// Off by default. Only enable on a platform with measured exposure,
    /// synchronized paired wheels, arm feedback and verified clearances.
    fn sprint(&self) -> bool {
        false
    }
    /// Optional staging at a collision-cleared height, with fingers open.
    /// Never commands floor contact before the terminal evidence check.
    fn stage_open(&mut self) -> Result<(), Fault> {
        Ok(())
    }
    fn tight_turn(&mut self, _tight: bool) -> Result<(), Fault> {
        Ok(())
    }
    fn deploy(&mut self) -> Result<(), Fault> {
        Err(Fault::Actuator)
    }
    fn arm_feedback(&self) -> bool {
        false
    }
    fn arm_start(&mut self, _kind: Kind) -> Result<(), Fault> {
        Err(Fault::Actuator)
    }
    fn arm_poll(&mut self) -> Result<crate::arm::Feedback, Fault> {
        Err(Fault::Actuator)
    }
    /// An optional sensor, fixed for the entire run. A missing/invalid read
    /// after opt-in is a fault, never a silent switch to open loop.
    fn encoder_config(&self) -> Option<EncoderConfig> {
        None
    }
    fn encoders(&mut self) -> Result<Reading, Fault> {
        Err(Fault::BadFrame)
    }
    /// Optional history for Approach::Tracked. Supply at most ten raw
    /// samples strictly between successive latest snapshots. The array is
    /// empty on the initial reading, and never includes the endpoint itself.
    /// A backend that loses the requested history must report an error.
    fn wheel_history(&self) -> Result<&[crate::encoder::Snapshot], Fault> {
        Err(Fault::BadFrame)
    }
    /// Reproducible bookkeeping only. No true poses or object IDs cross this interface.
    fn begin(&mut self, stage: u8, via: bool) -> Result<(), Fault>;
    fn command(&mut self, cmd: Command) -> Result<(), Fault>;
    /// Opt into the counted policy only if the backend actually supports
    /// synchronized wheel commands and applies the stop at each arrival.
    fn counted_motion(&self) -> bool {
        false
    }
    fn steer_target(&mut self, _range: f64, _angle: f64, _track: f64) {}
    fn approach(&mut self, _key: u32, _cmd: Cruise, _arrival: Arrival) -> Result<(), Fault> {
        Err(Fault::Actuator)
    }
    fn capture(&mut self, kind: Kind, key: u32) -> Result<Frame, Fault>;
    /// Permit at most one replacement exposure on an uninterrupted cruise.
    /// Do not synthesize an image or send a new drive command.
    fn capture_in_stride(&mut self, kind: Kind, key: u32) -> Result<Frame, Fault> {
        self.capture(kind, key)
    }
    /// A separate detector can share a ball exposure if its pixels and
    /// serial are available before the wheel state is propagated.
    fn simultaneous_red(&self) -> bool {
        false
    }
    /// Optional second detection on exactly the same frame as a ball.
    /// A backend must return None if it lacks the requested exposure.
    fn red_edges(&self, _serial: u64) -> Option<[f64; 2]> {
        None
    }
    fn red_on_ball(&self, _serial: u64) -> Option<crate::vision::Detections> {
        None
    }
    fn accepted(&mut self, _pose: Pose, _goal: Point) -> Result<(), Fault> {
        Ok(())
    }
    /// Terminal evidence comes from a new exposure, after the cruise has stopped.
    fn inspect(&mut self, _kind: Kind, _key: u32) -> Result<verified::Evidence, Fault> {
        Err(Fault::BadFrame)
    }
    /// Called only while stopped. A streaming implementation must discard
    /// buffered images at every new stop, including after a correction.
    fn readout(&mut self, kind: Kind, key: u32) -> Result<verified::Readout, Fault> {
        self.inspect(kind, key).map(verified::Readout::serial)
    }
    /// The arm is a separate controller. An opening does not prove a score.
    /// For Adaptive, seconds is the complete post-confirmation wait, including
    /// any reset before the next leg. Legacy policies use the route budget
    /// net of terminal images. Never issue a receipt solely on elapsed time.
    fn action(&mut self, kind: Kind, seconds: f64) -> Result<Receipt, Fault>;
    /// Must also be valid after incomplete motion, stale camera or transport failure.
    fn stop(&mut self) -> Result<(), Fault>;
}

#[derive(Clone, Copy, Debug)]
pub enum Retry {
    Progressive,
    Fixed(f64),
}
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    pub response: Response,
    pub retries: u8,
    pub delay: Retry,
    pub max_latency: f64,
}
impl Settings {
    pub fn example(response: Response) -> Self {
        Self {
            response,
            retries: 4,
            delay: Retry::Progressive,
            max_latency: 0.240,
        }
    }
    fn validate(self) -> Result<(), Fault> {
        self.response.validate()?;
        if self.retries > 4
            || !(0.01..=0.4).contains(&self.max_latency)
            || matches!(self.delay,Retry::Fixed(v) if !(0.0..=1.5).contains(&v))
        {
            return Err(Fault::Calibration);
        }
        Ok(())
    }
    fn wait(self, index: u32) -> f64 {
        if index == 0 {
            return 0.;
        }
        match self.delay {
            Retry::Fixed(s) => s,
            Retry::Progressive => match index {
                1 => 0.16,
                2 => 0.38,
                _ => 0.74,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Report {
    pub completed_actions: u8,
    pub accepted: u16,
    pub images: u16,
    pub retried: u16,
    pub pivots: u16,
    pub terminal_images: u16,
    pub corrections: u16,
    pub last_pose: Pose,
}
struct Driver<'a, B> {
    plant: &'a mut B,
    cal: &'a Calibration,
    settings: Settings,
    model: Rolling,
    state: Estimate,
    last_frame: Option<u64>,
    report: Report,
    proof: Option<verified::Options>,
    preview_m: f64,
    counted: Option<Counted>,
    tracked: bool,
    adaptive: Option<verified::Adaptive>,
    guarded: bool,
    last_travel: [f64; 2],
    bin_stands: (f64, f64),
    ball_view: f64,
    odometry: Option<Tracker>,
    departure: verified::Departure,
    reliable_views: u8,
    exposed_yaw: f64,
    en_route: crate::single::EnRoute,
    held_at: Option<u64>,
    lift_left: f64,
    learned: [crate::planning::Correction; 2],
}
impl<B: Backend> Driver<'_, B> {
    fn integrate(&mut self, predicted: crate::motion::Delta) -> Result<(), Fault> {
        if let Some(tracker) = &mut self.odometry {
            let reading = self.plant.encoders()?;
            if self.tracked {
                let (d, travel) =
                    self.model
                        .observe_path(tracker, reading, self.plant.wheel_history()?)?;
                self.last_travel = travel;
                return d.apply(&mut self.state);
            }
            let observed = tracker.advance(reading)?;
            self.last_travel = observed.travel;
            self.model
                .observe(observed, tracker.update_speeds())
                .apply(&mut self.state)
        } else {
            predicted.apply(&mut self.state)
        }
    }
    fn pulse(&mut self, cmd: Pulse, pivot: bool, key: u32, wait: f64) -> Result<(), Fault> {
        if self.model.active() {
            return Err(Fault::InvalidMotion);
        }
        if cmd.request != 0 {
            self.plant.command(Command::Pulse {
                key,
                cmd: self.model.retime(cmd),
                pivot,
                wait,
            })?;
            self.report.pivots += u16::from(pivot);
            let delta = self.model.pulse(cmd, pivot, wait);
            self.integrate(delta)?;
        }
        Ok(())
    }
    fn brake(&mut self, key: u32, wait: f64) -> Result<(), Fault> {
        if self.model.active() {
            self.plant.command(Command::Brake { key, wait })?;
            let delta = self.model.stop(wait);
            self.integrate(delta)?;
        }
        Ok(())
    }
    fn to_exposure(&mut self, frame: Frame) -> Result<Option<crate::motion::Delta>, Fault> {
        if let Some(tracker) = self.odometry.as_mut().filter(|_| frame.before > 0.) {
            if !self.tracked {
                return Err(Fault::BadFrame);
            }
            let reading = self.plant.encoders()?;
            let (head, tail, travel) =
                self.model
                    .delayed_path(tracker, reading, self.plant.wheel_history()?, frame)?;
            self.last_travel = travel;
            head.apply(&mut self.state)?;
            Ok(Some(tail))
        } else if self.plant.predictive_vision() {
            Err(Fault::BadFrame)
        } else {
            self.model.hold(frame.before).apply(&mut self.state)?;
            Ok(None)
        }
    }
    fn measured_motion(&self, frame: Frame) -> crate::wheels::Motion {
        let [left, right] = self.last_travel;
        let dt = frame.before + frame.after;
        crate::wheels::Motion {
            v: (left + right) / (2. * dt),
            omega: (right - left) / (dt * self.cal.track()),
            ..Default::default()
        }
    }
    fn can_bridge(&mut self, leg: Leg, now: u64) -> Result<bool, Fault> {
        if self.reliable_views == 0 || leg.via || !self.model.forward_pair() {
            return Ok(false);
        }
        // This may be seconds after the last planned camera checkpoint.
        // Account for both wheel travel and possible ball motion before
        // evaluating uncertainty. A map prior has no last_seen timestamp.
        self.state.world.advance_balls(now)?;
        use crate::world::Landmark;
        let id = match leg.kind {
            Kind::Ball => Landmark::Ball(leg.id),
            Kind::Bin => Landmark::Bin(leg.id),
        };
        let Some(target) = self.state.world.target(id) else {
            return Ok(false);
        };
        let sigma = target.relative_sigma_m;
        let fresh = target
            .last_seen_us
            .and_then(|t| now.checked_sub(t))
            .is_some_and(|dt| dt <= 3_000_000);
        let z = self
            .model
            .stopped_pose(self.state.pose())
            .predict(self.state.aim(leg));
        let clearance = leg.stand()
            + if leg.kind == Kind::Ball {
                self.preview_m
            } else {
                0.
            };
        let response = self.settings.response;
        let speed = self.model.measured_max()?;
        let brake = speed * (response.brake + response.brake_delay + response.latch);
        Ok(fresh
            && speed <= GAP_MAX_SPEED
            && sigma <= 0.045
            && target.velocity.norm() < 0.04
            && z.bearing.abs() < 0.12
            && z.bearing.abs() + (2. * sigma).atan2(z.range) < 0.32
            && z.range - clearance > 2. * sigma + brake + GAP_METRES + 0.020)
    }
    fn observe(&mut self, leg: Leg, second: bool, key: u32) -> Result<(Option<Point>, i8), Fault> {
        let request = self.odometry.as_ref().map(Tracker::boundary);
        let bridge = self.plant.predictive_vision()
            && self.can_bridge(leg, request.ok_or(Fault::BadFrame)?)?;
        let frame = if bridge {
            self.plant.capture_in_stride(leg.kind, key)?
        } else {
            self.plant.capture(leg.kind, key)?
        };
        frame.validate(self.last_frame, leg.kind, self.settings.max_latency)?;
        self.last_frame = Some(frame.serial);
        self.report.images += 1;
        if key >= 2020 {
            self.report.retried += 1
        }
        // Propagate to exposure, correct at that pose, then integrate the remaining latency.
        let tail = self.to_exposure(frame)?;
        self.exposed_yaw = self.state.pose().yaw;
        let mut goal = None;
        let motion = self
            .plant
            .predictive_vision()
            .then(|| self.measured_motion(frame));
        if let Some((z, target)) = self.state.fuse(leg, frame, request, motion)? {
            self.report.accepted += 1;
            let now = self.state.pose();
            let mark = if motion.is_some() {
                // Already corrected by K at exposure and led to delivery.
                // Reusing the same ray here would count its evidence twice.
                target
            } else {
                let post = now.predict(target);
                let weight = if leg.kind == Kind::Bin {
                    tactics().rim_fusion
                } else if second {
                    policy().fusion
                } else {
                    0.
                };
                let distance = post.range + weight * (z.range - post.range);
                let bearing = post.bearing + 1.0 * angle(z.bearing - post.bearing);
                now.p + Point::polar(distance, now.yaw + bearing)
            };
            self.plant.accepted(now, mark)?;
            goal = Some(mark);
        }
        if leg.kind == Kind::Ball && self.state.world.capacity() == 1 {
            if let Some(red) = self.plant.red_on_ball(frame.serial) {
                self.en_route.observe(self.state.pose(), red);
                let s = crate::preview::strategy();
                if s.tangent
                    && (s.all_edges || (1789..1800).contains(&key))
                    && self.en_route.centre.is_none()
                {
                    if let (Some(px), Some(lens)) =
                        (self.plant.red_edges(frame.serial), self.state.lens)
                    {
                        self.en_route.centre =
                            self.en_route.clipped.measure(self.state.pose(), lens, px)?;
                        if self.en_route.centre.is_some() {
                            self.en_route.side = 0;
                        }
                    }
                }
            }
        }
        if let Some(tail) = tail {
            tail.apply(&mut self.state)?;
        } else {
            let delta = self.model.hold(frame.after);
            self.integrate(delta)?;
        }
        self.reliable_views = if goal.is_some()
            && frame.detections.edge_hint() == 0
            && frame.after <= 0.120001
            && !frame.detections.points().is_empty()
            && key < 2300
        {
            self.reliable_views.saturating_add(1)
        } else {
            0
        };
        Ok((goal, frame.detections.edge_hint()))
    }
    fn view(&mut self, leg: Leg, second: bool, base: u32) -> Result<Option<Point>, Fault> {
        let stage = leg.stage() as u32;
        let i = u32::from(second);
        let (mut goal, mut hint) = self.observe(leg, second, stage * 4 + i)?;
        if goal.is_none() && self.plant.sprint() && self.model.active() {
            if !second {
                return Ok(None);
            }
            let z = self.state.pose().predict(leg.target);
            if z.range > self.departure.stand(leg) + 0.155 && z.bearing.abs() < 0.21 {
                (goal, hint) = self.observe(leg, second, 1500 + stage)?;
            }
        }
        if goal.is_none() && self.plant.sprint() && crate::preview::strategy().recover {
            let near = self.departure.stand(leg);
            let top = self.cal.top();
            if let Some(p) = crate::preview::Look::new(
                &self.state,
                leg,
                near,
                Point::default(),
                top,
                self.cal.track(),
                crate::coast::long(self.settings.response.brake > 0.15),
            ) {
                let free = p.range
                    - near
                    - top * (self.state.frame_time() + p.brake() + self.settings.response.latch);
                if !second && free > p.uncertainty && hint == 0 {
                    return Ok(None);
                }
                if second
                    && self.model.active()
                    && free > 2. * p.uncertainty
                    && p.bearing.abs() < policy().heading
                    && hint == 0
                {
                    (goal, hint) = self.observe(leg, second, 1700 + stage)?;
                }
            }
        }
        if goal.is_none() && self.settings.retries > 0 {
            let tactics = crate::preview::strategy();
            self.brake(base + 10, 0.050)?;
            let mut bin_search = verified::BinSearch::default();
            let origin = self.state.pose().yaw;
            for j in 0..u32::from(self.settings.retries) {
                if j == 1
                    && self.plant.sprint()
                    && second
                    && leg.kind == Kind::Bin
                    && self.state.pose().predict(leg.target).range < 0.47
                {
                    let step = self.cal.pulse(-policy().retry, false)?;
                    self.pulse(step, false, 5150 + stage, 0.12)?;
                    hint = 0;
                }
                let scan = self.tracked && leg.kind == Kind::Ball && hint == 0 && j > 0;
                if (hint != 0 || scan) && !(self.plant.sprint() && j == 0) {
                    let yaw = if scan {
                        // Repeat once in place, then look on either side and
                        // return to the starting yaw. Edge hints take priority.
                        let offset: f64 = match j {
                            1 => 0.34,
                            2 => -0.34,
                            _ => 0.,
                        };
                        if let Some(gain) = tactics.search {
                            let id = crate::world::Landmark::Ball(leg.id);
                            let p = self.state.pose();
                            let stop = self.model.stopped_pose(p);
                            let z = stop.predict(self.state.aim(leg));
                            let sigma = self
                                .state
                                .world
                                .target(id)
                                .map_or(0., |b| b.relative_sigma_m.atan2(z.range));
                            // No edge was detected. Place successive exposure
                            // centres around the projected ball rather than
                            // centring the search on the last motor command.
                            let spread = gain * sigma;
                            angle(
                                z.bearing
                                    + if offset == 0. {
                                        0.
                                    } else {
                                        offset.signum() * spread
                                    },
                            )
                            .clamp(-1., 1.)
                        } else {
                            angle(origin + offset - self.state.pose().yaw).clamp(-1.0, 1.0)
                        }
                    } else {
                        match (leg.kind, self.proof) {
                            (Kind::Bin, Some(opt)) => {
                                bin_search.turn(opt, self.state.pose().predict(leg.target), hint)?
                            }
                            (Kind::Bin, None) => f64::from(hint) * 0.22,
                            (Kind::Ball, _) => f64::from(hint) * 0.275,
                        }
                    };
                    let turn = self.cal.pulse(
                        self.state.compensated(yaw, true) * 0.5 * self.cal.track(),
                        true,
                    )?;
                    self.pulse(turn, true, 4096 + stage * 10 + i * 5 + j, 0.09)?;
                }
                let wait = if self.plant.sprint() {
                    [0., 0.065, 0.125, 0.225][j as usize]
                } else {
                    self.settings.wait(j)
                };
                let wait = if let Some(hold) = tactics.retry_hold {
                    let p = self.state.pose();
                    let q = self.model.stopped_pose(p);
                    let mark = self.state.aim(leg);
                    let a = q.predict(mark);
                    let b = p.predict(mark);
                    let shift = angle(a.bearing - b.bearing).abs();
                    let alpha = policy().heading;
                    let drift = shift / (shift + alpha + f64::EPSILON);
                    let frame = self.state.frame_time();
                    wait * drift + hold * frame * (j as f64) * (1. - drift)
                } else {
                    wait
                };
                let wait = wait + policy().delay;
                if wait > 0. {
                    self.plant.command(Command::Still { seconds: wait })?;
                    let delta = self.model.hold(wait);
                    self.integrate(delta)?;
                }
                (goal, hint) = self.observe(leg, second, 2020 + stage * 10 + i * 4 + j)?;
                if goal.is_some() {
                    break;
                }
            }
        }
        Ok(goal)
    }

    /// Add at most one observation on a long uninterrupted leg. The
    /// association and state correction use the unshifted target, while
    /// the steering aim retains the same clearance as the next segment.
    fn early_view(
        &mut self,
        leg: Leg,
        offset: Point,
        first: f64,
        base: u32,
    ) -> Result<Option<Point>, Fault> {
        let early = if leg.kind == Kind::Bin {
            policy().far + 0.25 + tactics().bin_far
        } else {
            policy().far
        };
        if early <= first + 0.07 || self.state.pose().predict(leg.target).range <= early + 0.19 {
            return Ok(None);
        }
        if crate::preview::strategy().skip_far && self.state.clear_view(leg, offset, first) {
            return Ok(None);
        }
        let steps = self
            .model
            .steer(&self.state, leg.target + offset, early, false, self.cal)?;
        for (j, &cmd) in steps.parts().iter().enumerate() {
            self.plant.command(Command::Cruise {
                key: base + 26 + j as u32,
                cmd,
            })?;
            let delta = self.model.drive(cmd, self.cal);
            self.integrate(delta)?;
        }
        Ok(self.observe(leg, false, 1100 + 2 * leg.stage() as u32)?.0)
    }

    fn find_bin(&mut self, leg: Leg) -> Result<Point, Fault> {
        let opt = self.proof.ok_or(Fault::Calibration)?;
        let strat = crate::preview::strategy();
        let fraction = if strat.survey > 0. {
            strat.survey
        } else {
            0.75
        };
        let half = (opt.camera.cx.min(640. - opt.camera.cx) / opt.camera.fx).atan();
        let stride = 2. * half * fraction;
        if !stride.is_finite() || stride <= 0. {
            return Err(Fault::Calibration);
        }
        let mut direction = if strat.reverse_scan { -1. } else { 1. };
        if let Some(p) = self.en_route.centre {
            let pose = self.state.pose();
            let ray = pose.predict(p);
            if strat.verify_red {
                self.face(angle(pose.yaw + ray.bearing - opt.mount.yaw), 3599)?;
            } else {
                self.state.world.locate_red(ray)?;
                return Ok(p);
            }
        } else if self.en_route.side != 0 {
            direction = f64::from(self.en_route.side);
        }
        let mut previous = 0;
        let mut edge = half;
        let mut search = crate::single::RedSearch::default();
        let mut side_hits = 0u32;
        // One turn of coverage plus the ordinary retry budget for clipped
        // and dropped images. The origin is never guessed from a field ID.
        let budget =
            (std::f64::consts::TAU / stride).ceil() as u32 + u32::from(self.settings.retries);
        let budget = if strat.second_pass {
            budget * 2
        } else {
            budget
        };
        for j in 0..=budget {
            let (mark, hint) = self.observe(leg, false, 1800 + j)?;
            if let Some(red) = mark {
                return Ok(red);
            }
            side_hits += u32::from(hint != 0);
            if j == budget {
                break;
            }
            let desired = if strat.bracket {
                let heading = self.exposed_yaw + opt.mount.yaw;
                if let Some(a) = search.target(heading, hint, half) {
                    angle(a - self.state.pose().yaw - opt.mount.yaw)
                } else {
                    direction * stride
                }
            } else if hint != 0 {
                if previous != 0 && hint != previous {
                    edge *= 0.5;
                }
                f64::from(hint) * edge
            } else {
                edge = half;
                direction * stride
            };
            previous = hint;
            let pose = self.state.pose();
            let tail = angle(self.model.stopped_pose(pose).yaw - pose.yaw);
            let d = self.state.compensated(desired - tail, true) * 0.5 * self.cal.track();
            let turn = self.cal.pulse(d, true)?;
            self.pulse(
                turn,
                true,
                3600 + j,
                crate::coast::wait(strat.scan_rest.unwrap_or(PIVOT_WAIT)),
            )?;
        }
        if strat.probe > 0. && side_hits == 0 {
            // After a blank rotation, a steep downward pitch can put a
            // distant rim completely above the image. Move the optical
            // centre, covering a fan of directions at each observation site.
            let lens = self.state.lens.ok_or(Fault::Calibration)?;
            let max_step = if strat.visibility {
                crate::single::probe_distance(lens.sensor, lens.mount, strat.probe)
            } else {
                strat.probe
            };
            if max_step > 0. {
                return self.inspect_ring(leg, half, direction, max_step);
            }
        }
        Err(Fault::Unconfirmed)
    }

    fn face(&mut self, yaw: f64, key: u32) -> Result<(), Fault> {
        let end = self.model.stopped_pose(self.state.pose());
        let turn = self.state.compensated(angle(yaw - end.yaw), true) * 0.5 * self.cal.track();
        let cmd = self.cal.pulse(turn, true)?;
        let wait = if (4100..4300).contains(&key) {
            crate::preview::strategy().turn_wait.unwrap_or(PIVOT_WAIT)
        } else {
            PIVOT_WAIT
        };
        self.pulse(cmd, true, key, wait)
    }

    fn inspect_ring(
        &mut self,
        leg: Leg,
        half: f64,
        direction: f64,
        radius: f64,
    ) -> Result<Point, Fault> {
        let centre = self.state.pose();
        let optical_yaw = self.proof.ok_or(Fault::Calibration)?.mount.yaw;
        let n = (std::f64::consts::TAU / (half * 3.)).ceil() as u32;
        let alpha = direction * std::f64::consts::TAU / f64::from(n);
        let mut shots = 0;
        for sector in 0..n {
            let radial = centre.yaw + alpha * f64::from(sector);
            let site = centre.p + Point::polar(radius, radial);
            let free = self.state.world.sigma();
            if !site.inside(0.163 + free[0].hypot(free[1])) {
                continue;
            }
            let delta = site - self.state.pose().p;
            self.face(delta.arg(), 3800 + sector)?;
            let cmd = self
                .cal
                .pulse(self.state.compensated(delta.norm(), false), false)?;
            self.pulse(cmd, false, 3900 + sector, 0.070)?;
            let mut track = crate::single::RedSearch::default();
            let mut next = 0.0;
            let mut fan = [alpha * 0.5, -alpha * 0.5].into_iter();
            for _ in 0..3 + u32::from(self.settings.retries) {
                self.face(radial + next - optical_yaw, 3700 + shots)?;
                let (target, hint) = self.observe(leg, false, crate::single::ring_key(shots))?;
                shots += 1;
                if let Some(q) = target {
                    return Ok(q);
                }
                if let Some(yaw) = track.target(self.exposed_yaw + optical_yaw, hint, half) {
                    next = angle(yaw - radial);
                } else if let Some(yaw) = fan.next() {
                    next = yaw;
                } else {
                    break;
                }
            }
        }
        Err(Fault::Unconfirmed)
    }

    fn red_estimate(&self) -> Option<Point> {
        if self.state.world.capacity() != 1 {
            return None;
        }
        if self.state.world.searching() {
            self.en_route.centre
        } else {
            Some(self.state.world.frame.origin)
        }
    }

    fn detour(&mut self, leg: Leg, mut radius: f64) -> Result<(), Fault> {
        let s = crate::preview::strategy();
        if s.second_look
            && self.state.world.searching()
            && self.en_route.centre.is_none()
            && !self.en_route.clipped.any
            && self.en_route.side == 0
        {
            self.observe(leg, false, 1789)?;
        }
        if self.state.world.searching()
            && self.en_route.centre.is_none()
            && s.fan > 0.
            && !self.en_route.clipped.any
            && self.en_route.side == 0
        {
            let opt = self.proof.ok_or(Fault::Calibration)?;
            let half = (opt.camera.cx.min(640. - opt.camera.cx) / opt.camera.fx).atan();
            let yaw = self.exposed_yaw;
            for (j, q) in [1., -1.].into_iter().enumerate() {
                self.face(yaw + q * half * s.fan, 4150 + j as u32)?;
                self.observe(leg, false, 1796 + j as u32)?;
                if self.en_route.centre.is_some()
                    || self.en_route.clipped.any
                    || self.en_route.side != 0
                {
                    break;
                }
            }
        }
        if self.state.world.searching()
            && self.en_route.centre.is_none()
            && (self.en_route.side != 0 || self.en_route.clipped.any)
        {
            let opt = self.proof.ok_or(Fault::Calibration)?;
            let half = (opt.camera.cx.min(640. - opt.camera.cx) / opt.camera.fx).atan();
            let mut edge = crate::single::RedSearch::default();
            for i in 0..=u32::from(self.settings.retries) {
                let h = self.exposed_yaw + opt.mount.yaw;
                let yaw = if s.tangent && self.en_route.clipped.any {
                    h + self.en_route.clipped.turn(half)
                } else if let Some(yaw) = edge.target(h, self.en_route.side, half) {
                    yaw
                } else {
                    break;
                };
                self.face(yaw - opt.mount.yaw, 4100 + i)?;
                self.en_route.side = 0;
                self.observe(leg, false, 1791 + i)?;
                if self.en_route.centre.is_some() {
                    break;
                }
            }
        }
        let bin = if self.state.world.searching() {
            let Some(red) = self.en_route.centre else {
                return Ok(());
            };
            red
        } else {
            self.state.world.frame.origin
        };
        let mut pose = self.state.pose();
        let d = (pose.p - bin).norm();
        let aim = self.state.aim(leg);
        let finish = aim - Point::polar(crate::GRIP, (aim - pose.p).arg());
        if s.trigger > 0. && bin.to_segment(pose.p, finish) >= s.trigger {
            return Ok(());
        }
        if d < radius {
            let to = pose.predict(bin);
            let back = (radius * radius - (d * to.bearing.sin()).powi(2)).sqrt()
                - d * to.bearing.cos()
                + 0.03;
            let back = if s.space {
                back.min(crate::single::reverse_room(pose, 0.163))
            } else {
                back
            };
            let target = pose.arc(-back, 0.);
            if !target.p.inside(0.163) {
                return Err(Fault::Unconfirmed);
            }
            let cmd = self
                .cal
                .pulse(self.state.compensated(-back, false), false)?;
            self.pulse(cmd, false, 4200, 0.10)?;
            pose = self.state.pose();
            if s.space {
                radius = radius.min((pose.p - bin).norm() - 1e-6);
                if radius < 0.256 {
                    return Err(Fault::Unconfirmed);
                }
            }
        }
        let path = crate::single::around(pose, self.state.aim(leg), bin, radius, self.cal.track())?;
        for (j, p) in path.into_iter().enumerate() {
            let from = self.model.stopped_pose(self.state.pose());
            self.face((p - from.p).arg(), 4210 + j as u32)?;
            let travel = (p - self.model.stopped_pose(self.state.pose()).p).norm();
            let cmd = self
                .cal
                .pulse(self.state.compensated(travel, false), false)?;
            self.pulse(cmd, false, 4220 + j as u32, 0.10)?;
        }
        Ok(())
    }

    // Keep the outside of the bend clear of the next pickup. A long
    // unobserved straight magnifies small heading errors after the pivot.
    fn via_target(leg: Leg, next: Leg) -> Result<Point, Fault> {
        let bend = angle((next.nominal.p - leg.target).arg() - leg.nominal.yaw);
        let normal = leg.nominal.yaw - bend.signum() * std::f64::consts::FRAC_PI_2;
        let target = leg.target + Point::polar(0.140, normal);
        let margin = tactics().wall;
        if ![target.x, target.y]
            .iter()
            .all(|v| (margin..=2.4 - margin).contains(v))
        {
            return Err(Fault::Course);
        }
        Ok(target)
    }

    fn measured_via(&mut self, target: Point, base: u32, settle: f64) -> Result<(), Fault> {
        // The wheel regulator already includes predicted coast when braking.
        // Give it the geometric turn and the remaining range, not durations
        // corrected for a second open-loop coast.
        for attempt in 0..=1 {
            let z = self.model.stopped_pose(self.state.pose()).predict(target);
            let yaw = angle(z.bearing - 0.5 * self.state.bias()[0] * z.range);
            if yaw.abs() <= 0.045 {
                break;
            }
            if attempt == 1 && yaw.abs() > 0.30 {
                return Err(Fault::Unconfirmed);
            }
            let arc = self.state.compensated(0.5 * self.cal.track() * yaw, true);
            self.pulse(self.cal.pulse(arc, true)?, true, base + 2 * attempt, 0.180)?;
        }
        let z = self.model.stopped_pose(self.state.pose()).predict(target);
        if z.bearing.abs() > 0.10 {
            return Err(Fault::Unconfirmed);
        }
        let go = self
            .cal
            .pulse(self.state.compensated(z.range, false), false)?;
        self.pulse(go, false, base + 1, settle)
    }

    fn leg(&mut self, mut leg: Leg, prev: Point, rest: &[Leg]) -> Result<(), Fault> {
        let stage = leg.stage() as u8;
        let base = 32 * u32::from(stage) + if leg.via { 16 } else { 0 };
        self.plant.begin(stage, leg.via)?;
        self.reliable_views = 0;
        if leg.kind == Kind::Ball
            && self.state.world.capacity() == 1
            && crate::preview::strategy().scout
        {
            self.observe(leg, false, 1790)?;
        }
        if leg.kind == Kind::Ball
            && self.state.world.capacity() == 1
            && crate::preview::strategy().detour > 0.
        {
            self.detour(leg, crate::preview::strategy().detour)?;
        }
        if leg.kind == Kind::Bin && self.state.world.searching() {
            leg.target = self.find_bin(leg)?;
            let p = self.state.pose().p;
            leg.nominal.yaw = (leg.target - p).arg();
            leg.nominal.p = leg.target - Point::polar(leg.stand(), leg.nominal.yaw);
        }
        // The ten-ball board can use the turn planner without any of the
        // sprint arm overlap, rolling reacquisition or early pickup paths.
        let planned = self.plant.sprint()
            || (self.guarded && self.plant.predictive_vision() && self.state.world.capacity() > 1);
        if self.guarded && stage == 0 && !leg.via && !planned {
            let cmd = self
                .cal
                .pulse(self.state.compensated(0.030, false), false)?;
            if cmd.request <= 0 {
                return Err(Fault::InvalidMotion);
            }
            self.pulse(cmd, false, 6100, 0.045)?;
        }
        let (first, second) = if leg.kind == Kind::Bin {
            self.bin_stands
        } else {
            (self.ball_view, 0.42)
        };
        let second = match (self.guarded, leg.kind) {
            (true, Kind::Ball) => policy().near,
            (true, Kind::Bin) => (second - 0.045).max(0.555) + tactics().rim_offset,
            _ => second,
        };
        let mut offset = self
            .counted
            .map(|p| p.clearance.offset(prev, leg, rest))
            .unwrap_or_default();
        if self.guarded
            && stage == 1
            && self.state.world.capacity() > 1
            && !leg.via
            && (prev.x - leg.target.x).abs() > 1.
        {
            // Both maps start on the high-y side of the field.
            offset.y -= tactics().cross;
        }
        let mut s = crate::preview::strategy().for_leg(
            leg.kind,
            crate::coast::long(self.settings.response.brake > 0.15),
        );
        if leg.kind == Kind::Ball && self.state.world.capacity() == 1 {
            let fraction = if s.no_cut {
                0.
            } else if let (Some(spare), Some(bin)) = (s.side_margin, self.red_estimate()) {
                let look = self.state.frame_time() + self.settings.response.brake;
                crate::single::arc_fraction(
                    self.state.pose(),
                    self.state.aim(leg),
                    bin,
                    spare,
                    self.cal.top() * look,
                )
            } else {
                1.
            };
            s.arc *= fraction;
            s.roll *= fraction;
        }
        let second = second
            + s.shutter_shift
            + s.car_delay * (self.state.frame_time() - 0.060) * self.cal.top();
        let look = if planned {
            crate::preview::Look::new(
                &self.state,
                leg,
                first,
                offset,
                self.cal.top(),
                self.cal.track(),
                crate::coast::long(self.settings.response.brake > 0.15),
            )
        } else {
            None
        };
        let first = match look {
            Some(pred) if s.schedule > 0. => pred.first(first, second, s.schedule),
            _ => first,
        };
        if planned {
            self.plant.tight_turn(true)?;
        }
        if leg.via && self.guarded && self.plant.predictive_vision() {
            let next = *rest.first().ok_or(Fault::Course)?;
            let target = Self::via_target(leg, next)?;
            return self.measured_via(target, base, s.via.unwrap_or(0.10));
        }
        let mapped = if s.tracked || self.plant.predictive_vision() {
            self.state.aim(leg)
        } else {
            leg.target
        };
        let mut original = mapped + offset;
        if leg.via && s.blend > 0. {
            if let Some(next) = rest.first() {
                original = crate::planning::blend(
                    &self.state,
                    original,
                    *next,
                    self.cal.track(),
                    self.cal.top(),
                    s.blend,
                    s.confidence,
                );
            }
        } else if leg.via && s.corner > 0. {
            if let Some(next) = rest.first() {
                // The intermediate waypoint has no arm action. Move its aim
                // toward the direct chord by a chosen fraction of the deviation.
                let a = self.state.pose().p;
                let u = next.nominal.p - a;
                let r = original - a;
                let l = u.x * u.x + u.y * u.y;
                if l > f64::EPSILON {
                    let closest = a + u * ((r.x * u.x + r.y * u.y) / l).clamp(0., 1.);
                    original = original + (closest - original) * s.corner;
                }
            }
        }
        let sight = if let Some(pred) = look.filter(|_| s.arc != 0.) {
            let room = (first - leg.stand() - pred.top * (pred.brake() + pred.frame)).max(0.);
            let hint = pred.turn(self.state.pose(), original, first - room * s.entry, s.arc);
            if s.risk > 0. {
                let ramp = if s.turn_length > 0. {
                    s.turn_length
                } else {
                    0.51
                };
                crate::planning::turn(
                    &self.state,
                    leg,
                    original,
                    hint,
                    first,
                    pred,
                    ramp,
                    s.risk,
                    s.confidence,
                )
            } else {
                hint
            }
        } else if planned && !leg.via && stage > 0 && self.counted.is_some() {
            crate::arcs::turn_mark(self.state.pose(), original, first, leg.kind == Kind::Bin)
        } else {
            original
        };
        let (turn, straight) = self.model.aim(
            &self.state,
            sight,
            if leg.via { 0. } else { first },
            self.cal,
            leg.via,
        )?;
        let turn = if look.is_some_and(|p| {
            s.roll > 0. && p.rolling(self.state.pose().predict(original).bearing, second, s.roll)
        }) {
            Pulse::default()
        } else {
            turn
        };
        let wait =
            if planned && !leg.via && self.state.pose().predict(leg.target).range > first + 0.25 {
                0.018
            } else if self.tracked && !leg.via {
                0.045
            } else {
                PIVOT_WAIT
            };
        let wait = if planned && !leg.via {
            let short = self.state.pose().predict(leg.target).range < 0.68;
            if crate::coast::long(self.settings.response.brake > 0.15) {
                if short {
                    0.17 + policy().short
                } else {
                    (0.036000000000000004 + policy().wait).max(0.)
                }
            } else if short {
                (0.06 + policy().short).max(0.)
            } else {
                policy().wait.max(0.)
            }
        } else {
            wait
        };
        // Extra settling is based on the public route and calibrated inertia class.
        let mut wait = wait;
        if planned && !leg.via {
            if self.report.completed_actions > 0
                && leg.kind == Kind::Ball
                && self.state.pose().predict(leg.target).range < 0.82
            {
                wait += tactics().next_wait;
            }
            if self.guarded && crate::coast::long(self.settings.response.brake > 0.15) {
                wait += if leg.kind == Kind::Bin {
                    tactics().rim_wait
                } else {
                    tactics().ball_wait
                };
            }
        }
        let wait = if planned {
            self.state.wait(
                leg,
                offset,
                first,
                self.cal.top(),
                self.settings.response.brake,
                turn,
                self.cal.track(),
                wait,
            )
        } else {
            wait
        };
        let wait = look.map_or(wait, |pred| {
            pred.settle(wait, turn, self.state.bias()[1], first, s)
        });
        let wait = crate::coast::wait(wait);
        let extend_early = self.plant.sprint()
            && look.is_some_and(|p| {
                s.extend > 0.
                    && leg.kind == Kind::Bin
                    && self.plant.arm_feedback()
                    && p.range - leg.stand() < s.extend * p.top
            });
        let mut deploy_at = None;
        if extend_early {
            self.plant.deploy()?;
            deploy_at = self.odometry.as_ref().map(Tracker::boundary);
        }
        self.pulse(turn, true, base, wait)?;
        if let Some(brake) = crate::coast::response() {
            self.model.set_brake(brake)?;
        }
        if leg.via {
            return self.pulse(straight, false, base + 1, s.via.unwrap_or(0.10));
        }
        if self.plant.arm_feedback() && leg.kind == Kind::Bin && !extend_early {
            // Keep the tool tucked through all pivots, extend high on approach.
            self.plant.deploy()?;
            deploy_at = self.odometry.as_ref().map(Tracker::boundary);
        }
        let stop_target = self.departure.stand(leg)
            - if leg.kind == Kind::Bin && crate::coast::long(self.settings.response.brake > 0.15) {
                policy().bin
            } else if leg.kind == Kind::Ball {
                policy().pickup
            } else {
                tactics().light_bin
            };
        let stop_target = stop_target
            + if leg.kind == Kind::Bin {
                s.drop_bias
            } else {
                s.pickup_bias
            };
        let correction = self.learned[usize::from(leg.kind == Kind::Bin)];
        let stop_target = stop_target - correction.distance;
        let mut goal = mapped;
        let mut anchor = leg.target;
        if self.guarded {
            goal = self.early_view(leg, offset, first, base)?.unwrap_or(mapped);
        }
        let mut staged_at = None;
        for (i, stand) in [first, second, stop_target].into_iter().enumerate() {
            if i == 0
                && look.is_some_and(|p| {
                    s.skip > 0.
                        && p.range <= second + s.skip * p.top
                        && self.state.pose().predict(goal).bearing.abs() < p.margin.max(0.)
                })
            {
                // Near view and independent post-brake inspection still follow.
                continue;
            }
            let last = i == 2;
            // The shifted aim never enters the map, association or EKF.
            let aim = if i == 0 { goal + offset } else { goal };
            let stand = if last && leg.kind == Kind::Ball && s.tool > 0. {
                self.red_estimate().map_or(stand, |bin| {
                    crate::single::tool_stand(self.state.pose(), aim, bin, s.tool, stand)
                })
            } else {
                stand
            };
            let steps = self.model.steer(&self.state, aim, stand, last, self.cal)?;
            for (j, &cmd) in steps.parts().iter().enumerate() {
                let key = base + 1 + i as u32 * 3 + j as u32;
                if last && self.counted.is_some() {
                    let target = self.state.pose().predict(goal);
                    let remaining_m = self.state.compensated(target.range - stand, false);
                    if !remaining_m.is_finite() {
                        return Err(Fault::InvalidMotion);
                    }
                    self.plant.steer_target(
                        target.range,
                        target.bearing + correction.yaw,
                        self.cal.track(),
                    );
                    self.plant.approach(
                        key,
                        cmd,
                        Arrival {
                            remaining_m,
                            last: j + 1 == steps.parts().len(),
                            kind: leg.kind,
                        },
                    )?;
                } else {
                    self.plant.command(Command::Cruise { key, cmd })?;
                }
                let delta = self.model.drive(cmd, self.cal);
                self.integrate(delta)?;
            }
            if last {
                self.brake(base + 10, 0.)?;
                break;
            }
            match self.view(leg, i == 1, base)? {
                Some(observed) => {
                    goal = observed;
                    // Preserve the optical target before the pickup stand-off.
                    anchor = observed;
                }
                None if i == 1 => {
                    self.brake(base + 10, 0.)?;
                    return Err(Fault::Unconfirmed);
                }
                None => {
                    goal = if s.tracked || self.plant.predictive_vision() {
                        self.state.aim(leg)
                    } else {
                        leg.target
                    };
                    continue;
                }
            }
            if i == 0 && s.preopen > 0. && self.plant.sprint() && leg.kind == Kind::Ball {
                let z = self.state.pose().predict(anchor);
                if z.bearing.abs() < policy().stage
                    && (z.range - stop_target) / self.cal.top() < s.preopen
                {
                    self.plant.stage_open()?;
                    staged_at = self.odometry.as_ref().map(Tracker::boundary).or(Some(0));
                }
            }
            if i == 1
                && staged_at.is_none()
                && !s.no_preopen
                && self.plant.sprint()
                && leg.kind == Kind::Ball
            {
                let target = self.state.pose().predict(anchor);
                if target.bearing.abs() <= policy().stage && (0.25..=0.62).contains(&target.range) {
                    self.plant.stage_open()?;
                    staged_at = self.odometry.as_ref().map(Tracker::boundary).or(Some(0));
                }
            }
            if i == 1 {
                if let (Kind::Ball, Some(opt)) = (leg.kind, self.proof) {
                    let dir = (goal - self.state.pose().p).arg();
                    let offset = if self.preview_m > 0. {
                        Point::new(self.preview_m, 0.)
                    } else {
                        opt.pickup_offset()?
                    };
                    goal = goal - offset.rotated(dir);
                }
                let off = self.state.pose().predict(goal);
                let turn_limit = if self.tracked {
                    policy().heading
                } else {
                    0.115
                };
                let (angle_limit, extra) = match look {
                    Some(pred) if s.align => {
                        let run = (off.range - stop_target).max(0.);
                        let lead = pred.top * (pred.brake() + self.settings.response.latch);
                        let authority = ((run - lead).max(0.) / pred.track * 0.35).atan();
                        (turn_limit.max(authority), lead.min(0.074))
                    }
                    _ => (turn_limit, 0.074),
                };
                let realign = if s.aim_realign > 0. && planned && self.tracked {
                    let z = self.model.stopped_pose(self.state.pose()).predict(goal);
                    let room = (z.range - stop_target).max(0.);
                    let authority = (room / self.cal.track() * (52. / 39.)).min(0.55);
                    // The inner wheel can remove only a bounded yaw before
                    // contact. Account for travel already committed by inertia.
                    z.bearing.abs() > authority * s.aim_realign
                        || off.bearing.abs() > 0.55
                        || z.range <= stop_target
                } else {
                    off.bearing.abs() > angle_limit || off.range < stop_target + extra
                };
                if realign {
                    self.brake(base + 10, 0.065)?;
                    let (yaw, go) =
                        self.model
                            .aim(&self.state, goal, stop_target, self.cal, true)?;
                    self.pulse(yaw, true, base + 22, PIVOT_WAIT)?;
                    self.pulse(go, false, base + 23, 0.)?;
                    break;
                }
            }
        }
        if self.model.active() {
            return Err(Fault::InvalidMotion);
        }
        if leg.kind == Kind::Bin && (s.delay_drop > 0. || s.arm_sync.is_some()) {
            // Use encoder timestamps from the preceding grip confirmation.
            // If the arm is still extending, cover the last part with the
            // post-brake camera read instead of requesting an early release.
            if let (Some(since), Some(od)) = (self.held_at, self.odometry.as_ref()) {
                let elapsed = od.boundary().saturating_sub(since) as f64 * 1e-6;
                let delay = if let (Some(reserve), Some(at)) = (s.arm_sync, deploy_at) {
                    let requested = at.saturating_sub(since) as f64 * 1e-6;
                    self.lift_left.max(requested) + 0.320 + reserve
                } else {
                    s.delay_drop
                };
                let gap = delay - elapsed - self.state.frame_time();
                if gap > 0. {
                    self.plant.command(Command::Still { seconds: gap })?;
                    let delta = self.model.hold(gap);
                    self.integrate(delta)?;
                }
            }
        }
        let time = if let Some(options) = self.proof {
            let credit = self.confirm(leg, options, anchor)?;
            if let Some(profile) = self.adaptive {
                profile.arm.seconds(leg.kind, leg.seq)?
            } else {
                leg.action - credit
            }
        } else {
            leg.action
        };
        if !time.is_finite() || time <= 0.0 {
            return Err(Fault::Course);
        }
        let (receipt, time) = if self.plant.arm_feedback() {
            if !self.guarded || !self.tracked {
                return Err(Fault::Calibration);
            }
            let mut monitor = crate::arm::Monitor::start(
                leg.kind,
                self.plant.sprint() && !s.serial,
                leg.seq < 10 && !s.serial && !rest.is_empty(),
                if leg.kind == Kind::Ball { 3000 } else { 1600 },
            )?;
            self.plant.arm_start(leg.kind)?;
            loop {
                let f = self.plant.arm_poll()?;
                if let Some(ack) = monitor.poll(f)? {
                    if s.arm_sync.is_some() && leg.kind == Kind::Ball {
                        let paid = staged_at
                            .zip(self.odometry.as_ref())
                            .map_or(0., |(a, t)| t.boundary().saturating_sub(a) as f64 * 1e-6);
                        self.lift_left = crate::arm::remaining_lift(f, paid);
                    }
                    break (ack, f.elapsed_ms as f64 * 0.001);
                }
            }
        } else {
            (self.plant.action(leg.kind, time)?, time)
        };
        match (leg.kind, receipt) {
            (Kind::Ball, Receipt::Held) | (Kind::Bin, Receipt::Opened) => (),
            (Kind::Ball, _) => return Err(Fault::Grip),
            (Kind::Bin, _) => return Err(Fault::Release),
        }
        let delta = self.model.coast(time);
        self.integrate(delta)?;
        self.held_at = if leg.kind == Kind::Ball {
            self.odometry.as_ref().map(Tracker::boundary)
        } else {
            None
        };
        self.report.completed_actions += 1;
        // Only a successful Opened receipt reaches this point. Use the same
        // pulse path (including pose/covariance propagation) as for driving.
        if let Some(distance) = self
            .departure
            .reverse_m(leg)
            .filter(|_| !(self.plant.sprint() && crate::DROP >= 0.30))
        {
            let metres = self.state.compensated(distance, false);
            let retreat = self.cal.pulse(metres, false)?;
            if retreat.request >= 0 {
                return Err(Fault::InvalidMotion);
            }
            self.pulse(retreat, false, 7000 + u32::from(stage), 0.035)?;
        }
        Ok(())
    }
}

/// Reference replay with an external arm model. Use verified::run for a
/// separate stationary visual check before every arm operation.
/// This function counts arm receipts. An independent judge measures time and deposits.
pub fn run<B: Backend>(
    plant: &mut B,
    course: &Course,
    cal: &Calibration,
    settings: Settings,
) -> Result<Report, Fault> {
    execute(
        plant,
        course,
        cal,
        settings,
        None,
        verified::Approach::Stationary,
        None,
    )
}
fn execute<B: Backend>(
    plant: &mut B,
    course: &Course,
    cal: &Calibration,
    settings: Settings,
    proof: Option<verified::Options>,
    approach: verified::Approach,
    optics: Option<(crate::sphere::SphereCamera, Option<verified::Departure>)>,
) -> Result<Report, Fault> {
    let _scope =
        crate::preview::select(course.single(), !course.red_known, plant.simultaneous_red());
    let result = (|| {
        settings.validate()?;
        let preview = if let Some(policy) = proof {
            policy.validate()?;
            approach.use_preview(policy, optics.map(|s| (s.0, cal.top())))?
        } else {
            false
        };
        let (bin_stands, ball_view, departure) = if let Some((sensor, choice)) = optics {
            let policy = proof.ok_or(Fault::Calibration)?;
            if sensor.lens.fx != policy.camera.fx
                || sensor.lens.cx != policy.camera.cx
                || sensor.lens.bin_radius != policy.camera.bin_radius
                || sensor.lens.ball_diameter != policy.camera.ball_diameter
            {
                return Err(Fault::Calibration);
            }
            if let verified::Approach::IfCropped { camera, .. } = approach {
                if sensor.fy != camera.fy
                    || sensor.cy != camera.cy
                    || sensor.rows != camera.rows
                    || sensor.pitch != camera.pitch
                    || sensor.height != camera.height
                {
                    return Err(Fault::Calibration);
                }
            }
            let bins = sensor.bin_stands(policy.mount)?;
            let departure = choice.unwrap_or(verified::Departure::Pivot);
            let first = if choice.is_some() {
                verified::Tuning { sensor, departure }.first_ball_view(policy.mount)?
            } else {
                0.87
            };
            (bins, first, departure)
        } else {
            ((0.98, 0.65), 0.87, verified::Departure::Pivot)
        };
        let encoders = plant.encoder_config();
        use verified::Approach;
        let guarded = matches!(approach, Approach::Guarded(_));
        if guarded {
            if departure != verified::Departure::Retreat80 {
                return Err(Fault::Calibration);
            }
            // The fixed 30 mm launch pulse only exists on the legacy backend.
            if course.single() && plant.sprint() {
                course.check_path(0.)?;
            } else {
                course.check_launch()?;
            }
        }
        let adaptive = match approach {
            Approach::Adaptive(cfg) | Approach::Guarded(cfg) => Some(cfg),
            _ => None,
        };
        let tracked = matches!(approach, Approach::Tracked(_)) || adaptive.is_some();
        if plant.predictive_vision() && (!tracked || plant.sprint()) {
            return Err(Fault::Calibration);
        }
        let counted = match approach {
            Approach::Counted(mode) | Approach::Tracked(mode) => Some(mode),
            _ => adaptive.map(|profile| profile.motion),
        };
        if counted.is_some() {
            if proof.is_none()
                || optics.is_none()
                || !plant.counted_motion()
                || !encoders.is_some_and(|e| e.update_speeds && !e.extrapolate)
            {
                return Err(Fault::Calibration);
            }
        }
        let odometry = match encoders {
            Some(config) => Some(Tracker::new(config, plant.encoders()?)?),
            None => None,
        };
        if tracked && !plant.wheel_history()?.is_empty() {
            return Err(Fault::BadFrame);
        }
        let mut driver = Driver {
            tracked,
            adaptive,
            guarded,
            odometry,
            plant,
            cal,
            settings,
            model: Rolling::new(settings.response, cal)?.with_counts(counted.is_some()),
            state: Estimate::start(
                course,
                optics
                    .zip(proof)
                    .map(|((sensor, _), opt)| crate::lens::Lens {
                        sensor,
                        mount: opt.mount,
                        pixel_sigma: 2.,
                    }),
            )?,
            last_frame: None,
            report: Report::default(),
            proof,
            preview_m: if preview {
                counted.map(|p| p.advance_m).unwrap_or(verified::PREVIEW)
            } else {
                0.
            },
            counted,
            last_travel: [f64::NAN; 2],
            bin_stands,
            ball_view,
            departure,
            reliable_views: 0,
            exposed_yaw: course.start().yaw,
            en_route: Default::default(),
            held_at: None,
            lift_left: 0.,
            learned: Default::default(),
        };
        let mut prev = course.start().p;
        for (i, &leg) in course.legs().iter().enumerate() {
            driver.leg(leg, prev, &course.legs()[i + 1..])?;
            if !leg.via && leg.kind == Kind::Ball {
                driver.state.world.remove(leg.id)?;
            }
            prev = leg.nominal.p;
        }
        if driver.report.completed_actions != if course.single() { 2 } else { 20 } {
            return Err(Fault::Course);
        }
        driver.report.last_pose = driver.state.pose();
        Ok(driver.report)
    })();
    plant.stop().map_err(|_| Fault::Stop)?;
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{calibration::fixture, course::Rule, vision::Detections};
    #[derive(Default)]
    struct Blackout {
        stop_count: i32,
        shots: u64,
        actions: u8,
        active: bool,
        bad: bool,
        fail_stop: bool,
        old: bool,
        observe_counts: bool,
        polls: u32,
    }
    impl Backend for Blackout {
        fn encoder_config(&self) -> Option<EncoderConfig> {
            self.observe_counts.then_some(EncoderConfig {
                scale: [-0.00004, 0.00004],
                extrapolate: false,
                update_speeds: false,
            })
        }
        fn encoders(&mut self) -> Result<Reading, Fault> {
            use crate::encoder::Snapshot;
            self.polls += 1;
            if self.polls != 1 {
                return Err(Fault::BadFrame);
            }
            Ok(Reading {
                previous: Snapshot {
                    at_us: 0,
                    raw: [0, 0],
                },
                latest: Snapshot {
                    at_us: 10000,
                    raw: [0, 0],
                },
                now_us: 10000,
            })
        }
        fn begin(&mut self, _stage: u8, _via: bool) -> Result<(), Fault> {
            Ok(())
        }
        fn command(&mut self, cmd: Command) -> Result<(), Fault> {
            if self.bad {
                return Err(Fault::Actuator);
            }
            match cmd {
                Command::Cruise { .. } => self.active = true,
                Command::Brake { .. } => self.active = false,
                _ => assert!(!self.active),
            }
            Ok(())
        }
        fn capture(&mut self, kind: Kind, key: u32) -> Result<Frame, Fault> {
            if key >= 2020 {
                assert!(!self.active)
            }
            self.shots += 1;
            Ok(Frame {
                serial: if self.old { 7 } else { self.shots },
                kind,
                before: 0.,
                after: 0.15,
                detections: Detections::default(),
            })
        }
        fn action(&mut self, _kind: Kind, _seconds: f64) -> Result<Receipt, Fault> {
            self.actions += 1;
            Err(Fault::Actuator)
        }
        fn stop(&mut self) -> Result<(), Fault> {
            self.active = false;
            self.stop_count += 1;
            if self.fail_stop {
                Err(Fault::Stop)
            } else {
                Ok(())
            }
        }
    }
    fn policy(pitch: f64) -> verified::Tuning {
        let lens = crate::vision::Camera::example();
        verified::Tuning {
            sensor: crate::sphere::SphereCamera {
                lens,
                rows: 360,
                fy: lens.fx,
                cy: 180.,
                height: 0.106,
                pitch: pitch.to_radians(),
            },
            departure: verified::Departure::Retreat30,
        }
    }
    #[test]
    fn first_view_selects_the_furthest_visible_grid_point() {
        use crate::geom::Polar;
        let m = crate::vision::Mount {
            forward: 0.055,
            left: 0.008,
            yaw: 0.025,
        };
        assert_eq!(policy(8.).first_ball_view(m).unwrap(), 0.87);
        assert_eq!(policy(45.).first_ball_view(m).unwrap(), 0.56);
        for angle in 10..=25 {
            let a = policy(f64::from(angle));
            let d = a.first_ball_view(m).unwrap();
            assert!((0.56..=0.87).contains(&d));
            for cm in 56..=87 {
                let range = f64::from(cm) * 0.01;
                let p = m.to_optical(Polar { range, bearing: 0. }).unwrap();
                let f = a.sensor.vertical_fraction(p).unwrap();
                if range > d {
                    assert!(f < 0.62);
                }
                if range == d && cm > 56 {
                    assert!(f >= 0.62);
                }
            }
        }
    }
    #[test]
    fn release_options_never_reverse_after_last_or_on_transit() {
        use verified::Departure::*;
        for field in 1..=2 {
            for rule in [Rule::Either, Rule::Split, Rule::Left, Rule::Right] {
                let c = Course::example(field, rule).unwrap();
                let mut backs = 0;
                for &leg in c.legs() {
                    assert!(!Pivot.retreat(leg) && !Stand285.retreat(leg));
                    assert_eq!(leg.stand(), Retreat30.stand(leg));
                    if leg.via || leg.kind == Kind::Ball {
                        assert!(!Retreat30.retreat(leg));
                        assert_eq!(Retreat80.reverse_m(leg), None);
                        assert_eq!(Stand285.stand(leg), leg.stand());
                    } else {
                        assert!((Stand285.stand(leg) - (crate::DROP + 0.015)).abs() < 1.0e-10);
                        assert_eq!(Retreat30.retreat(leg), leg.stage() != 19);
                        assert_eq!(Retreat30.reverse_m(leg), (leg.seq < 10).then_some(-0.030));
                        assert_eq!(Retreat80.reverse_m(leg), (leg.seq < 10).then_some(-0.080));
                        backs += usize::from(Retreat30.retreat(leg));
                    }
                }
                assert_eq!(backs, 9);
            }
        }
    }
    #[test]
    fn tuning_mismatch_stops_before_motion() {
        let mut p = Blackout::default();
        let mut opt = verified::Options::example();
        opt.camera.fx += 1.;
        let result = verified::run_tuned(
            &mut p,
            &Course::example(1, Rule::Left).unwrap(),
            &fixture(),
            Settings::example(Response::example(0.03, 0.10)),
            opt,
            verified::Approach::Stationary,
            policy(13.),
        );
        assert_eq!(result.unwrap_err(), Fault::Calibration);
        assert_eq!(
            (p.stop_count, p.shots, p.actions, p.active),
            (1, 0, 0, false)
        );
    }
    #[test]
    fn tuned_route_under_blackout_does_not_open() {
        let mut p = Blackout::default();
        let cfg = Settings::example(Response::example(0.03, 0.10));
        let result = verified::run_tuned(
            &mut p,
            &Course::example(1, Rule::Left).unwrap(),
            &fixture(),
            cfg,
            verified::Options::example(),
            verified::Approach::Stationary,
            policy(13.),
        );
        assert_eq!(result.unwrap_err(), Fault::Unconfirmed);
        assert!(p.shots >= 2);
        assert_eq!((p.stop_count, p.actions, p.active), (1, 0, false));
    }
    fn dry(p: &mut Blackout, k: u8) -> Result<Report, Fault> {
        let mut cfg = Settings::example(Response::example(0.03, 0.10));
        cfg.retries = k;
        run(p, &Course::example(1, Rule::Left).unwrap(), &fixture(), cfg)
    }
    #[test]
    fn reject_incomplete_counted_backend_before_movement() {
        use crate::counted::{Clearance, Settling};
        let plan = Course::example(1, Rule::Left).unwrap();
        for observe_counts in [false, true] {
            let mut p = Blackout {
                observe_counts,
                ..Default::default()
            };
            let result = verified::run_tuned(
                &mut p,
                &plan,
                &fixture(),
                Settings::example(Response::example(0.084, 0.125)),
                verified::Options::example(),
                verified::Approach::Counted(Counted {
                    advance_m: 0.055,
                    settling: Settling::Images,
                    clearance: Clearance::Direct,
                }),
                policy(13.),
            );
            assert_eq!(result.unwrap_err(), Fault::Calibration);
            assert_eq!(
                (p.polls, p.shots, p.stop_count, p.actions, p.active),
                (0, 0, 1, 0, false)
            );
        }
    }
    #[test]
    fn no_fallback_on_feedback_loss() {
        let mut p = Blackout {
            observe_counts: true,
            ..Default::default()
        };
        assert_eq!(dry(&mut p, 4).unwrap_err(), Fault::BadFrame);
        assert_eq!(
            (p.polls, p.stop_count, p.actions, p.active),
            (2, 1, 0, false)
        );
    }
    #[test]
    fn no_blind_action() {
        for k in 0..=4 {
            let mut p = Blackout::default();
            assert_eq!(dry(&mut p, k).unwrap_err(), Fault::Unconfirmed);
            assert_eq!(p.shots, 2 + 2 * u64::from(k));
            assert_eq!(p.stop_count, 1);
            assert_eq!(p.actions, 0);
            assert!(!p.active);
        }
    }
    #[test]
    fn bad_transport_and_invalid_settings() {
        let mut p = Blackout {
            bad: true,
            ..Blackout::default()
        };
        assert_eq!(dry(&mut p, 1).unwrap_err(), Fault::Actuator);
        assert_eq!(p.stop_count, 1);
        p.fail_stop = true;
        assert_eq!(dry(&mut p, 1).unwrap_err(), Fault::Stop);
        assert_eq!(p.stop_count, 2);
        let mut q = Blackout::default();
        assert_eq!(dry(&mut q, 5).unwrap_err(), Fault::Calibration);
        assert_eq!(q.stop_count, 1);
        assert_eq!(q.shots, 0);
    }
    #[test]
    fn invalid_preview_calibration_stops_before_the_first_image() {
        let mut plant = Blackout::default();
        let opt = verified::Options::example();
        let camera = crate::sphere::SphereCamera {
            lens: opt.camera,
            rows: 0,
            fy: opt.camera.fx,
            cy: 180.,
            height: 0.106,
            pitch: 0.2,
        };
        let run = verified::run_with_approach(
            &mut plant,
            &Course::example(1, Rule::Left).unwrap(),
            &fixture(),
            Settings::example(Response::example(0.03, 0.10)),
            opt,
            verified::Approach::IfCropped {
                camera,
                minimum: 0.58,
            },
        );
        assert_eq!(run.unwrap_err(), Fault::Calibration);
        assert_eq!((plant.stop_count, plant.shots, plant.actions), (1, 0, 0));
    }
    #[test]
    fn stale_replay_stops() {
        let mut p = Blackout {
            old: true,
            ..Blackout::default()
        };
        assert_eq!(dry(&mut p, 4).unwrap_err(), Fault::BadFrame);
        assert_eq!(p.stop_count, 1);
        assert_eq!(p.shots, 2);
        assert_eq!(p.actions, 0);
    }
}
