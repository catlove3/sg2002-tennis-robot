//! Synchronous, bounded route execution for deterministic replay.
//! There is no device implementation here. A backend must stop the wheels on
//! a transport failure and enforce an independent command timeout.
use crate::tuning::policy;
use crate::tactics::tactics;
use crate::{
    calibration::{Calibration, Pulse},
    counted::{Arrival, Counted},
    course::{Course, Kind, Leg},
    encoder::{EncoderConfig, Reading, Tracker},
    filter::Estimate,
    geom::{angle, Point, Pose},
    motion::{Cruise, Response, Rolling, PIVOT_WAIT},
    vision::Frame,
    Fault,
};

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
pub trait Backend {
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
    fn steer_target(&mut self, _range:f64, _angle:f64, _track:f64) {}
    fn approach(&mut self, _key: u32, _cmd: Cruise, _arrival: Arrival) -> Result<(), Fault> {
        Err(Fault::Actuator)
    }
    fn capture(&mut self, kind: Kind, key: u32) -> Result<Frame, Fault>;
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
    fn observe(&mut self, leg: Leg, second: bool, key: u32) -> Result<(Option<Point>, i8), Fault> {
        let frame = self.plant.capture(leg.kind, key)?;
        frame.validate(self.last_frame, leg.kind, self.settings.max_latency)?;
        self.last_frame = Some(frame.serial);
        self.report.images += 1;
        if key >= 2020 {
            self.report.retried += 1
        }
        // Propagate to exposure, correct at that pose, then integrate the remaining latency.
        let tail = if let Some(tracker) = self.odometry.as_mut().filter(|_| frame.before > 0.) {
            if !self.tracked {
                return Err(Fault::BadFrame);
            }
            let reading = self.plant.encoders()?;
            let (head, tail, travel) =
                self.model
                    .delayed_path(tracker, reading, self.plant.wheel_history()?, frame)?;
            self.last_travel = travel;
            head.apply(&mut self.state)?;
            Some(tail)
        } else {
            self.model.hold(frame.before).apply(&mut self.state)?;
            None
        };
        let mut goal = None;
        let predicted = self.state.pose().predict(leg.target);
        if let Some(z) = frame.detections.associate(predicted, leg.kind) {
            if self.state.update(leg.target, leg.kind, z, second)? {
                self.report.accepted += 1;
                let now = self.state.pose();
                let post = now.predict(leg.target);
                let weight = if leg.kind == Kind::Bin {
                    tactics().rim_fusion
                } else if second {
                    policy().fusion
                } else {
                    0.
                };
                let distance = post.range + weight * (z.range - post.range);
                let bearing = post.bearing + 1.0 * angle(z.bearing - post.bearing);
                let mark = now.p + Point::polar(distance, now.yaw + bearing);
                self.plant.accepted(now, mark)?;
                goal = Some(mark);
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
            if !second { return Ok(None); }
            let z = self.state.pose().predict(leg.target);
            if z.range > self.departure.stand(leg) + 0.155 && z.bearing.abs() < 0.21 {
                (goal, hint) = self.observe(leg, second, 1500 + stage)?;
            }
        }
        if goal.is_none() && self.settings.retries > 0 {
            self.brake(base + 10, 0.050)?;
            let mut bin_search = verified::BinSearch::default();
            let origin = self.state.pose().yaw;
            for j in 0..u32::from(self.settings.retries) {
                if j == 1 && self.plant.sprint() && second && leg.kind == Kind::Bin
                    && self.state.pose().predict(leg.target).range < 0.47 {
                    let step = self.cal.pulse(-policy().retry, false)?;
                    self.pulse(step, false, 5150 + stage, 0.12)?;
                    hint = 0;
                }
                let scan = self.tracked && leg.kind == Kind::Ball && hint == 0 && j > 0;
                if (hint != 0 || scan) && !(self.plant.sprint() && j == 0) {
                    let yaw = if scan {
                        // Repeat once in place, then look on either side and
                        // return to the starting yaw. Edge hints take priority.
                        let offset = match j {
                            1 => 0.34,
                            2 => -0.34,
                            _ => 0.,
                        };
                        angle(origin + offset - self.state.pose().yaw).clamp(-1.0, 1.0)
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
        let early = if leg.kind == Kind::Bin { policy().far + 0.25 + tactics().bin_far } else { policy().far };
        if early <= first + 0.07 || self.state.pose().predict(leg.target).range <= early + 0.19 {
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

    fn leg(&mut self, leg: Leg, prev: Point, rest: &[Leg]) -> Result<(), Fault> {
        let stage = leg.stage() as u8;
        let base = 32 * u32::from(stage) + if leg.via { 16 } else { 0 };
        self.plant.begin(stage, leg.via)?;
        self.reliable_views = 0;
        if self.guarded && stage == 0 && !leg.via && !self.plant.sprint() {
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
        if self.guarded && stage == 1 && !leg.via && (prev.x - leg.target.x).abs() > 1. {
            // Both maps start on the high-y side of the field.
            offset.y -= tactics().cross;
        }
        if self.plant.sprint() {
            let near = leg.kind == Kind::Bin
                && !leg.via
                && self.state.pose().predict(leg.target).range <= 0.85;
            self.plant.tight_turn(near || self.plant.sprint())?;
        }
        let original=leg.target+offset;
        let sight=if self.plant.sprint() && !leg.via && stage>0 && self.counted.is_some() {
            crate::arcs::turn_mark(self.state.pose(), original, first, leg.kind == Kind::Bin)
        } else {original};
        let (turn, straight) = self.model.aim(
            &self.state,
            sight,
            if leg.via { 0. } else { first },
            self.cal,
            leg.via,
        )?;
        let wait = if self.plant.sprint()
            && !leg.via
            && self.state.pose().predict(leg.target).range > first + 0.25
        {
            0.018
        } else if self.tracked && !leg.via {
            0.045
        } else {
            PIVOT_WAIT
        };
        let wait = if self.plant.sprint() && !leg.via {
            let short = self.state.pose().predict(leg.target).range < 0.68;
            if crate::coast::long(self.settings.response.brake > 0.15) {
                if short { 0.17 + policy().short } else { (0.036000000000000004 + policy().wait).max(0.) }
            } else if short { (0.06 + policy().short).max(0.) } else { policy().wait.max(0.) }
        } else { wait };
        // Extra settling is based on the public route and calibrated inertia class.
        let mut wait=wait;
        if self.plant.sprint() && !leg.via {
            if self.report.completed_actions > 0 && leg.kind == Kind::Ball
                && self.state.pose().predict(leg.target).range < 0.82 {
                wait+=tactics().next_wait;
            }
            if self.guarded && crate::coast::long(self.settings.response.brake > 0.15) {
                wait+=if leg.kind==Kind::Bin {tactics().rim_wait} else {tactics().ball_wait};
            }
        }
        let wait = crate::coast::wait(wait);
        self.pulse(turn, true, base, wait)?;
        if let Some(brake) = crate::coast::response() {
            self.model.set_brake(brake)?;
        }
        if leg.via {
            return self.pulse(straight, false, base + 1, 0.10);
        }
        if self.plant.arm_feedback() && leg.kind == Kind::Bin {
            // Keep the tool tucked through all pivots, extend high on approach.
            self.plant.deploy()?;
        }
        let stop_target = self.departure.stand(leg) - if leg.kind==Kind::Bin
            && crate::coast::long(self.settings.response.brake > 0.15) { policy().bin } else if leg.kind==Kind::Ball { policy().pickup } else { tactics().light_bin };
        let mut goal = leg.target;
        let mut anchor = leg.target;
        if self.guarded {
            goal = self
                .early_view(leg, offset, first, base)?
                .unwrap_or(leg.target);
        }
        for (i, stand) in [first, second, stop_target].into_iter().enumerate() {
            let last = i == 2;
            // The shifted aim never enters the map, association or EKF.
            let aim = if i == 0 { goal + offset } else { goal };
            let steps = self.model.steer(&self.state, aim, stand, last, self.cal)?;
            for (j, &cmd) in steps.parts().iter().enumerate() {
                let key = base + 1 + i as u32 * 3 + j as u32;
                if last && self.counted.is_some() {
                    let target = self.state.pose().predict(goal);
                    let remaining_m = self.state.compensated(target.range - stand, false);
                    if !remaining_m.is_finite() {
                        return Err(Fault::InvalidMotion);
                    }
                    self.plant.steer_target(target.range, target.bearing, self.cal.track());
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
                    goal = leg.target;
                    continue;
                }
            }
            if i == 1 && self.plant.sprint() && leg.kind == Kind::Ball {
                let target = self.state.pose().predict(anchor);
                if target.bearing.abs() <= policy().stage && (0.25..=0.62).contains(&target.range) {
                    self.plant.stage_open()?;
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
                let turn_limit = if self.tracked { policy().heading } else { 0.115 };
                if off.bearing.abs() > turn_limit || off.range < stop_target + 0.074 {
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
                self.plant.sprint(),
                leg.seq < 10,
                if leg.kind == Kind::Ball { 3000 } else { 1600 },
            )?;
            self.plant.arm_start(leg.kind)?;
            loop {
                let f = self.plant.arm_poll()?;
                if let Some(ack) = monitor.poll(f)? {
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
            course.check_launch()?;
        }
        let adaptive = match approach {
            Approach::Adaptive(cfg) | Approach::Guarded(cfg) => Some(cfg),
            _ => None,
        };
        let tracked = matches!(approach, Approach::Tracked(_)) || adaptive.is_some();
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
            state: Estimate::new(course.start())?,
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
        };
        let mut prev = course.start().p;
        for (i, &leg) in course.legs().iter().enumerate() {
            driver.leg(leg, prev, &course.legs()[i + 1..])?;
            prev = leg.nominal.p;
        }
        if driver.report.completed_actions != 20 {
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
