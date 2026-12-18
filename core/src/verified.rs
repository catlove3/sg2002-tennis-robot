//! Stationary preconditions for arm requests. Predictions cannot replace a
//! fresh image, an arm receipt or proof of a deposit.
#[path = "adaptive.rs"]
mod adaptive;
#[path = "alignment.rs"]
mod alignment;
#[path = "grasp.rs"]
mod grasp;
use super::{Backend, Driver, Report, Settings};
use crate::{
    calibration::Calibration,
    course::{Course, Kind, Leg},
    geom::{Point, Polar},
    motion::PIVOT_WAIT,
    vision::{Camera, Frame, Mount},
    Fault,
};
pub use adaptive::{Adaptive, ArmTimes};
pub use alignment::Alignment;
pub(super) use alignment::BinSearch;
use grasp::GraspView;

pub(super) const PREVIEW: f64 = 0.065;

/// Optional replay policies for cameras whose view ends before the jaws.
/// Every policy still requires fresh, unambiguous images while stationary.
/// Preview makes one final metered move without another visual check.
/// It requires independently measured braking, scale and grip geometry.
#[derive(Clone, Copy, Debug, Default)]
pub enum Approach {
    #[default]
    Stationary,
    Preview,
    /// Requires calibrated optics, a simultaneous encoder pair, observed
    /// speeds and a backend that can brake within an approach segment.
    Counted(crate::counted::Counted),
    /// Opt-in measured-wheel replay. Integrate the retained samples, search
    /// both sides on a lost ball, and recheck orientation at the terminal.
    /// Also requires Backend::wheel_history and a two-axis calibration.
    Tracked(crate::counted::Counted),
    /// Tracked replay with a calibrated direct approach, one bounded
    /// reverse-and-reacquire attempt, and explicit post-confirmation costs.
    Adaptive(Adaptive),
    /// Fixed-field replay with a mid-course observation, altered close
    /// viewpoints, and one bounded yaw correction after a metered feed.
    /// Requires Retreat80, calibrated optics and a <= 5 mm/s feed limit.
    Guarded(Adaptive),
    /// Decide once from installation geometry. The camera must be the one
    /// used to decode the ball boxes. No simulator visibility flag is used.
    IfCropped {
        camera: crate::sphere::SphereCamera,
        minimum: f64,
    },
}
impl Approach {
    pub(super) fn use_preview(
        self,
        opt: Options,
        installation: Option<(crate::sphere::SphereCamera, f64)>,
    ) -> Result<bool, Fault> {
        match self {
            Self::Stationary => Ok(false),
            Self::Adaptive(cfg) | Self::Guarded(cfg) => {
                let (camera, top) = installation.ok_or(Fault::Calibration)?;
                cfg.preview(opt, camera, top, matches!(self, Self::Guarded(_)))
            }
            Self::Preview => Ok(true),
            Self::Counted(mode) | Self::Tracked(mode) => {
                mode.validate()?;
                Ok(true)
            }
            Self::IfCropped { camera, minimum } => {
                let a = camera.lens;
                let b = opt.camera;
                if !(0.0..=1.0).contains(&minimum)
                    || a.fx != b.fx
                    || a.cx != b.cx
                    || a.ball_diameter != b.ball_diameter
                {
                    return Err(Fault::Calibration);
                }
                let z = opt.mount.to_optical(Polar {
                    range: crate::GRIP,
                    bearing: 0.,
                })?;
                Ok(camera.vertical_fraction(z)? < minimum)
            }
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Rim {
    /// Fraction of the image covered by the largest red component.
    pub area: f64,
    /// Horizontal centre in pixels relative to the image midpoint, positive right.
    pub offset: f64,
}
impl Rim {
    fn validate(self) -> Result<(), Fault> {
        if !(0.0..=1.).contains(&self.area) || !(-440.0..=440.).contains(&self.offset) {
            return Err(Fault::BadFrame);
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Evidence {
    pub frame: Frame,
    pub rim: Option<Rim>,
}
/// A completed stationary observation and the additional wall time it cost.
/// A camera can start the next frame while the previous one is processed.
/// The exposure age remains the full frame.after even if wait is shorter.
#[derive(Clone, Copy, Debug)]
pub struct Readout {
    pub evidence: Evidence,
    pub wait: f64,
}
impl Readout {
    pub fn serial(evidence: Evidence) -> Self {
        Self {
            wait: evidence.frame.before + evidence.frame.after,
            evidence,
        }
    }
    fn exposure(self, elapsed: f64, limit: f64) -> Result<f64, Fault> {
        let f = self.evidence.frame;
        let latency = f.before + f.after;
        if !self.wait.is_finite()
            || self.wait <= 0.
            || self.wait > limit
            || !latency.is_finite()
            || latency <= 0.
            || latency > limit
            || !elapsed.is_finite()
            || elapsed < 0.
            || elapsed + self.wait + 1e-9 < latency
        {
            return Err(Fault::BadFrame);
        }
        // The stream starts anew at every stop or corrective motion. Any
        // pre-motion exposure or a queued frame older than the stop is invalid.
        if self.wait == latency {
            Ok(elapsed + f.before)
        } else {
            Ok((elapsed + self.wait - f.after).max(0.))
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Options {
    pub camera: Camera,
    pub mount: Mount,
    pub alignment: Alignment,
    pub range_tolerance: f64,
    pub bearing_tolerance: f64,
    pub max_spread: f64,
    /// Absolute cap, including frames taken while the wheels are still settling.
    pub max_frames: u8,
    pub trim_limit: u8,
}
impl Options {
    pub const STATIONARY_FRAMES: u8 = 18;
    pub const TRACKED_FRAMES: u8 = Self::STATIONARY_FRAMES + 14;
    pub fn example() -> Self {
        Self {
            camera: Camera::example(),
            mount: Mount::default(),
            alignment: Alignment::CAMERA,
            range_tolerance: 0.024,
            bearing_tolerance: 0.095,
            max_spread: 0.020,
            max_frames: Self::STATIONARY_FRAMES,
            trim_limit: 1,
        }
    }
    /// Expected extent of a tall red cylinder at the nominal deposit pose.
    /// Derive the reference from the installation, not an observed red blob.
    pub fn rim_at_goal(self) -> Result<Rim, Fault> {
        self.camera.validate()?;
        let z = self.mount.to_optical(Polar {
            range: crate::DROP,
            bearing: 0.,
        })?;
        if z.range <= self.camera.bin_radius || z.bearing.abs() >= 1.20 {
            return Err(Fault::Calibration);
        }
        let half = (self.camera.bin_radius / z.range).asin();
        let edge = |a: f64| {
            if a >= std::f64::consts::FRAC_PI_2 {
                0.
            } else if a <= -std::f64::consts::FRAC_PI_2 {
                640.
            } else {
                (self.camera.cx - self.camera.fx * a.tan()).clamp(0., 640.)
            }
        };
        let left = edge(z.bearing + half);
        let right = edge(z.bearing - half);
        let area = (right - left) / 640.;
        let offset = 0.5 * (left + right) - 320.;
        if area < 0.78 || offset.abs() > 72. {
            return Err(Fault::Calibration);
        }
        Ok(Rim { area, offset })
    }
    pub(super) fn validate(self) -> Result<(), Fault> {
        self.camera.validate()?;
        self.mount.validate()?;
        self.rim_at_goal()?;
        if !(0.005..=0.030).contains(&self.range_tolerance)
            || !(0.03..=0.105).contains(&self.bearing_tolerance)
            || !(0.003..=0.030).contains(&self.max_spread)
            || !(4..=48).contains(&self.max_frames)
            || self.trim_limit > 2
        {
            return Err(Fault::Calibration);
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug)]
enum Decision {
    Wait,
    Pass,
    Adjust(Polar),
}
#[derive(Default)]
struct Window {
    sight: [Polar; 4],
    hits: usize,
    since: Option<f64>,
    last: Option<f64>,
    pending: Option<Polar>,
    entered_at: Option<f64>,
    rim_lock: Option<(Rim, u8)>,
}
impl Window {
    fn advance(&mut self, exposure: f64) -> Result<(), Fault> {
        if let Some(past) = self.last {
            if exposure <= past + 1e-9 {
                return Err(Fault::BadFrame);
            }
            if exposure - past > 0.240 + 1e-9 {
                *self = Self::default()
            }
        }
        self.last = Some(exposure);
        Ok(())
    }
    /// Odometry may request a single additional turn after a credible
    /// moving observation. It never creates positive evidence for grasp
    /// or release. The caller discards the old window after any correction.
    fn heading_check(
        &self,
        kind: Kind,
        decision: Decision,
        p: Polar,
        elapsed: f64,
        ahead: f64,
    ) -> Option<Polar> {
        let b = p.bearing;
        match (kind, decision) {
            (Kind::Bin, Decision::Pass) if b.abs() > 0.12 && b.abs() <= 0.24 => Some(Polar {
                range: crate::DROP,
                bearing: b,
            }),
            (Kind::Ball, Decision::Wait)
                if self.hits == 0
                    && elapsed >= 0.600 - 1e-9
                    && b.abs() > 0.10
                    && b.abs() <= 0.42
                    && (0.185..=0.31).contains(&p.range) =>
            {
                Some(Polar {
                    range: crate::GRIP + ahead,
                    bearing: b.clamp(-0.23, 0.23),
                })
            }
            _ => None,
        }
    }
    fn suggest(&mut self, z: Polar, stand: f64) -> Decision {
        // Require consistent evidence, including the sign of the offending axis.
        let prev = self.pending.replace(z);
        if let Some(p) = prev {
            let r = 0.5 * (p.range + z.range);
            let b = 0.5 * (p.bearing + z.bearing);
            if (p.range - z.range).abs() <= 0.009
                && (p.bearing - z.bearing).abs() <= 0.035
                && ((r - stand).abs() <= 0.012 || (p.range - stand) * (z.range - stand) > 0.)
                && (b.abs() <= 0.040 || p.bearing * z.bearing > 0.)
            {
                return Decision::Adjust(Polar {
                    range: r,
                    bearing: b,
                });
            }
        }
        Decision::Wait
    }
    fn candidate(ev: Evidence) -> Option<Polar> {
        let mut candidates = ev
            .frame
            .detections
            .points()
            .iter()
            .copied()
            .filter(|p| p.range <= 0.320 && p.bearing.abs() <= 0.31);
        let z = candidates.next()?;
        candidates.next().is_none().then_some(z)
    }
    fn reset_hits(&mut self) -> Decision {
        *self = Self {
            last: self.last,
            ..Self::default()
        };
        Decision::Wait
    }
    fn jaw(&mut self, ev: Evidence, exposure: f64, opt: Options, ahead: f64) -> Decision {
        let Some(z) = Self::candidate(ev) else {
            return self.reset_hits();
        };
        self.jaw_point(z, exposure, opt, ahead, 0.300)
    }
    fn jaw_point(
        &mut self,
        z: Polar,
        exposure: f64,
        opt: Options,
        ahead: f64,
        span_s: f64,
    ) -> Decision {
        if (z.range - crate::GRIP - ahead).abs() > opt.range_tolerance
            || z.bearing.abs() > opt.bearing_tolerance
        {
            self.hits = 0;
            self.since = None;
            if (0.148..=0.249).contains(&(z.range - ahead)) && z.bearing.abs() <= 0.23 {
                return self.suggest(z, crate::GRIP + ahead);
            }
            self.pending = None;
            return Decision::Wait;
        }
        self.pending = None;
        self.sight[self.hits % 4] = z;
        self.hits += 1;
        if self.hits == 2 {
            self.since = Some(exposure)
        }
        if self.hits < 4 || !self.since.is_some_and(|t| exposure - t >= span_s - 1e-9) {
            return Decision::Wait;
        }
        for a in self.sight {
            for b in self.sight {
                if (a.range - b.range).abs() > opt.max_spread
                    || (a.bearing - b.bearing).abs() > 0.040
                {
                    return Decision::Wait;
                }
            }
        }
        Decision::Pass
    }
    fn bin(&mut self, ev: Evidence, received: f64, opt: Options) -> Result<Decision, Fault> {
        if self.since.is_some_and(|start| received - start >= 1.85) {
            return Err(Fault::NoRimEvidence);
        }
        let Some(rim) = ev.rim else {
            self.hits = 0;
            self.pending = None;
            return Ok(Decision::Wait);
        };
        rim.validate()?;
        let exposure = self.last.unwrap_or(received);
        let expected = opt.rim_at_goal()?;
        let skew = rim.offset - expected.offset;
        let enter = (0.90 * expected.area).max(0.795);
        let hold = (0.855 * expected.area).max(0.77);
        if let Some(t) = self.since {
            if rim.area >= hold && skew.abs() <= 32. {
                self.pending = None;
                self.hits += 1;
                if self.hits >= 3
                    && received - t >= 0.350 - 1e-9
                    && self
                        .entered_at
                        .is_some_and(|start| exposure - start >= 0.350 - 1e-9)
                {
                    return Ok(Decision::Pass);
                }
                return Ok(Decision::Wait);
            }
        } else if rim.area >= enter {
            self.since = Some(received);
            self.entered_at = Some(exposure);
            self.pending = None;
            return Ok(Decision::Wait);
        }
        self.hits = 0;
        let boxes = ev.frame.detections;
        if let [p] = boxes.points() {
            if (0.245..=(crate::DROP + 0.063)).contains(&p.range) && p.bearing.abs() <= 0.22 {
                return Ok(self.suggest(*p, crate::DROP));
            }
        } else if boxes.edge_hint() != 0
            && skew.abs() > 32.
            && rim.offset.abs() < 126.
            && rim.offset * f64::from(boxes.edge_hint()) < 0.
        {
            // One edge is clipped. Only adjust heading. A cropped silhouette
            // does not support an independent range estimate.
            let at_goal = opt.mount.to_optical(Polar {
                range: crate::DROP,
                bearing: 0.,
            })?;
            if at_goal.range <= opt.camera.bin_radius {
                return Err(Fault::Calibration);
            }
            let visible = if boxes.edge_hint() > 0 {
                640. + 2. * rim.offset
            } else {
                2. * rim.offset
            };
            let edge = ((opt.camera.cx - visible) / opt.camera.fx).atan();
            let half = (opt.camera.bin_radius / at_goal.range).asin();
            let angle = edge + f64::from(boxes.edge_hint()) * half;
            let bearing = opt
                .mount
                .from_optical(Polar {
                    range: at_goal.range,
                    bearing: angle,
                })?
                .bearing;
            if !(0.04..=0.35).contains(&bearing.abs()) {
                self.pending = None;
                return Ok(Decision::Wait);
            }
            let bearing = bearing.clamp(-0.19, 0.19);
            return Ok(self.suggest(
                Polar {
                    range: crate::DROP,
                    bearing,
                },
                crate::DROP,
            ));
        }
        self.pending = None;
        Ok(Decision::Wait)
    }

    // For a measured stop, compare the latest mask with the last approach
    // fix propagated by the encoders. Four stable masks can replace the
    // timed hold, but each must clear the original entry threshold.
    fn parked_bin(
        &mut self,
        ev: Evidence,
        elapsed: f64,
        opt: Options,
        approach: Option<Polar>,
    ) -> Result<Decision, Fault> {
        let ordinary = self.bin(ev, elapsed, opt)?;
        let expected = opt.rim_at_goal()?;
        let centred = |z: Polar| (z.range - crate::DROP).abs() <= 0.024 && z.bearing.abs() <= 0.080;
        let Some(rim) = ev.rim.filter(|r| {
            approach.is_some_and(centred)
                && (r.offset - expected.offset).abs() <= 32.
                && r.area >= (0.90 * expected.area).max(0.795)
                && match ev.frame.detections.points() {
                    [p] => centred(*p),
                    [] => true,
                    _ => false,
                }
        }) else {
            self.rim_lock = None;
            return Ok(ordinary);
        };
        let n = match self.rim_lock {
            Some((last, n))
                if (last.area - rim.area).abs() <= 0.04
                    && (last.offset - rim.offset).abs() <= 9. =>
            {
                n + 1
            }
            _ => 1,
        };
        self.rim_lock = Some((rim, n));
        self.pending = None;
        Ok(if n >= 4 {
            Decision::Pass
        } else {
            Decision::Wait
        })
    }
}

impl<B: Backend> Driver<'_, B> {
    fn still_for_inspection(&self, started_still: bool) -> Result<bool, Fault> {
        Ok(started_still
            && self.model.measured_max()? <= 0.005
            && self.last_travel.iter().all(|d| d.abs() < 0.001))
    }

    fn feed(&mut self, gate: &Window, stage: u32) -> Result<(), Fault> {
        // Average in chassis coordinates. Orthogonal offsets do not commute
        // with averaging bearing angles, especially with a displaced camera.
        let tip = gate.sight.iter().fold(Point::default(), |q, z| {
            q + Point::polar(z.range, z.bearing)
        }) * 0.25;
        let pose = self.state.pose();
        let mark = pose.p + tip.rotated(pose.yaw);
        let (turn, go) = self
            .model
            .aim(&self.state, mark, crate::GRIP, self.cal, true)?;
        if gate.hits < 4
            || turn.settled_metres.abs() > 0.020
            || !(0.0..=0.120).contains(&go.settled_metres)
            || go.request <= 0
        {
            return Err(Fault::NoJawEvidence);
        }
        let id = 8000 + 2 * stage;
        let eps = if self.adaptive.is_some() {
            0.045
        } else {
            0.025
        };
        if tip.arg().abs() > eps {
            let correction = if self.adaptive.is_some() {
                self.cal.pulse(turn.settled_metres * 0.25, true)?
            } else {
                turn
            };
            self.pulse(correction, true, id, PIVOT_WAIT)?;
        }
        // The four pre-feed images pay the observation budget. The final
        // pulse and its own brake wait are always charged separately.
        let go = if self.plant.predictive_vision() {
            // aim() solves an open-loop pulse including its coast. The board
            // instead brakes on measured travel plus predicted coast. Send
            // the remaining distance to the filtered mark after any turn,
            // otherwise both stages subtract the stopping distance.
            let at_stop = self.model.stopped_pose(self.state.pose());
            let forward = (mark - at_stop.p).rotated(-at_stop.yaw).x - crate::GRIP;
            let feed = self
                .cal
                .pulse(self.state.compensated(forward, false), false)?;
            if feed.request <= 0 || !(0.0..=0.120).contains(&feed.settled_metres) {
                return Err(Fault::NoJawEvidence);
            }
            feed
        } else {
            go
        };
        let response = self.settings.response;
        let settle = response.brake_delay + (4.05 * response.brake).max(0.100);
        self.pulse(go, false, id + 1, settle)?;
        self.wait_slow()?;
        if self.guarded {
            // The target mark is held fixed during both moves. Re-evaluate it
            // using the integrated wheel history, including the settle wait.
            if let Some(yaw) = adaptive::feed_turn(self.state.pose().predict(mark))? {
                let turn = self.cal.pulse(0.5 * self.cal.track() * yaw, true)?;
                self.pulse(turn, true, 8500 + stage, settle)?;
                self.wait_slow()?;
            }
            adaptive::check_feed(self.state.pose().predict(mark), 0.096)?;
        }
        Ok(())
    }
    fn wait_slow(&mut self) -> Result<(), Fault> {
        // Only a recent synchronized pair can end this extra wait. Never
        // extend the feed itself or silently fall back to open loop.
        if let Some(limit) = self.adaptive.and_then(|config| config.feed_limit_m_s) {
            for _ in 0..15 {
                if self.model.measured_max()? <= limit {
                    return Ok(());
                }
                self.plant
                    .command(super::Command::Still { seconds: 0.040 })?;
                let d = self.model.coast(0.040);
                self.integrate(d)?;
            }
            if self.model.measured_max()? > limit {
                return Err(Fault::NoJawEvidence);
            }
        }
        Ok(())
    }
    pub(super) fn confirm(&mut self, leg: Leg, opt: Options, anchor: Point) -> Result<f64, Fault> {
        if self.model.active() {
            return Err(Fault::InvalidMotion);
        }
        let mut ahead = if self.preview_m > 0. && leg.kind == Kind::Ball {
            self.preview_m
        } else {
            0.
        };
        let mut gate = Window::default();
        let mut tries = 0;
        let mut elapsed = 0.;
        let mut total = 0.;
        let mut loss = adaptive::Missing::default();
        let mut fast =
            self.plant.sprint() && self.guarded && self.reliable_views >= 2 && ahead == 0.;
        let mut prior: Option<(f64, f64, f64)> = None;
        let mut stable_bin = None::<(f64, f64, f64, u8)>;
        let mut clean_rims = true;
        // A clipped first approach frame may leave just one unambiguous
        // association. Insist on three more, all after a measured stop.
        let mut reacquire = self.plant.sprint()
            && self.guarded
            && self.reliable_views == 1
            && leg.kind == Kind::Ball
            && ahead == 0.;
        let mut stationary_lock = None::<(f64, f64, f64, u8)>;
        let tracked_view = self.plant.predictive_vision();
        let filtered = leg.kind == Kind::Ball && tracked_view;
        let tracked_bin = leg.kind == Kind::Bin && tracked_view;
        let mut limit = if tracked_view {
            opt.max_frames.min(Options::STATIONARY_FRAMES)
        } else {
            opt.max_frames
        };
        for j in 0..opt.max_frames {
            if j >= limit || (tracked_view && total >= 4.0) {
                break;
            }
            let key = 60000 + leg.stage() as u32 * 50 + u32::from(j);
            let stationary = self.model.measured_max()? <= 0.007;
            let camera_pose = self.state.pose();
            let obs = self.plant.readout(leg.kind, key)?;
            let ev = obs.evidence;
            self.report.terminal_images += 1;
            ev.frame
                .validate(self.last_frame, leg.kind, self.settings.max_latency)?;
            let exposure = obs.exposure(elapsed, self.settings.max_latency)?;
            self.last_frame = Some(ev.frame.serial);
            gate.advance(exposure)?;
            elapsed += obs.wait;
            total += obs.wait;
            let jaw = if filtered {
                match self.grasp_observation(leg, obs, stationary)? {
                    // Keep the time and wheel updates. Only measured motion
                    // earns a replacement image, never a miss or a disputed fix.
                    GraspView::Settling => {
                        limit = (limit + 1).min(opt.max_frames);
                        None
                    }
                    GraspView::Unresolved => None,
                    GraspView::Measured(fix) => Some(fix),
                }
            } else {
                if tracked_bin {
                    grasp::serial_lead(ev.frame.before, ev.frame.after, obs.wait)?;
                }
                let delta = self.model.hold(obs.wait);
                self.integrate(delta)?;
                if tracked_bin && !self.still_for_inspection(stationary)? {
                    // A moving mask can be centred while the car is still turning.
                    // Start a fresh sequence after the last measured displacement.
                    if let Some(rim) = ev.rim {
                        rim.validate()?;
                    }
                    gate.reset_hits();
                    limit = (limit + 1).min(opt.max_frames);
                    continue;
                }
                None
            };
            // Optional overlap of servo travel with the tail of a commanded
            // stop. The image precedes the encoder integration by obs.wait.
            // Only a confirmed previous approach authorises this shortcut.
            const PREDICT: bool = true;
            if PREDICT
                && self.plant.sprint()
                && self.guarded
                && tries == 0
                && (self.reliable_views > 0 || j > 0)
                && ahead == 0.
                && ev.frame.before == 0.
                && (0.049..=0.121).contains(&obs.wait)
                && obs.wait >= ev.frame.after
                && self.model.measured_max()? <= 0.355
            {
                let stop = self.model.stopped_pose(self.state.pose());
                let reference = stop.predict(anchor);
                let mut measured = reference;
                let centred = match leg.kind {
                    Kind::Ball => match {
                        let mut near = ev
                            .frame
                            .detections
                            .points()
                            .iter()
                            .filter(|p| p.range < 0.37);
                        (near.next(), near.next())
                    } {
                        (Some(p), None) => {
                            let q =
                                camera_pose.p + Point::polar(p.range, camera_pose.yaw + p.bearing);
                            let z = stop.predict(q);
                            measured = z;
                            (z.range - crate::GRIP).abs() < 0.022
                                && z.bearing.abs() < 0.093
                                && (reference.range - z.range).abs() < 0.028
                                && (reference.bearing - z.bearing).abs() < 0.098
                        }
                        _ => false,
                    },
                    Kind::Bin => {
                        let expected = opt.rim_at_goal()?;
                        (reference.range - crate::DROP).abs() < 0.021
                            && reference.bearing.abs() < 0.097
                            && ev.rim.is_some_and(|r| {
                                (r.offset - expected.offset).abs() < 53.
                                    && r.area > (expected.area * 0.67).max(0.59)
                            })
                    }
                };
                if centred {
                    let s = crate::preview::strategy().for_leg(
                        leg.kind,
                        crate::coast::long(self.settings.response.brake > 0.15),
                    );
                    let bias = if leg.kind == Kind::Ball {
                        s.pickup_bias
                    } else {
                        s.drop_bias
                    };
                    self.learned[usize::from(leg.kind == Kind::Bin)].update(
                        measured.range - leg.stand() - bias,
                        measured.bearing,
                        s.distance_learning,
                        s.angle_learning,
                    );
                    return Ok(elapsed);
                }
            }
            let action = match leg.kind {
                Kind::Ball if filtered => gate.filtered_jaw(jaw, exposure, opt, ahead),
                Kind::Ball => gate.jaw(ev, exposure, opt, ahead),
                Kind::Bin if tracked_bin => gate.parked_bin(
                    ev,
                    elapsed,
                    opt,
                    (self.reliable_views > 0).then(|| self.state.pose().predict(anchor)),
                )?,
                Kind::Bin => gate.bin(ev, elapsed, opt)?,
            };
            if reacquire && tries == 0 && stationary {
                let pred = self.state.pose().predict(anchor);
                let lock = match ev.frame.detections.points() {
                    [p] if ev.frame.detections.edge_hint() == 0
                        && self.model.measured_max()? <= 0.005
                        && self.last_travel.iter().all(|d| d.abs() < 0.001)
                        && (0.049..=0.121).contains(&obs.wait)
                        && obs.wait >= ev.frame.after
                        && (p.range - crate::GRIP).abs() < 0.016
                        && p.bearing.abs() < 0.067
                        && (p.range - pred.range).abs() < 0.016
                        && (p.bearing - pred.bearing).abs() < 0.055 =>
                    {
                        Some((p.range, p.bearing))
                    }
                    _ => None,
                };
                stationary_lock = lock.and_then(|(r, b)| {
                    let n = match stationary_lock {
                        None => 1,
                        Some((u, v, t, k))
                            if (r - u).abs() < 0.008
                                && (b - v).abs() < 0.028
                                && (0.049..=0.121).contains(&(exposure - t)) =>
                        {
                            k + 1
                        }
                        _ => return None,
                    };
                    Some((r, b, exposure, n))
                });
                reacquire = stationary_lock.is_some();
                if stationary_lock.is_some_and(|(_, _, _, n)| n >= 3) {
                    return Ok(elapsed);
                }
            } else if stationary_lock.is_some() {
                reacquire = false;
            }
            // At extended reach a single clipped edge is common even at
            // correct yaw. Check the projected rim against the last approach
            // estimate. Three consistent red masks are required. A missing
            // edge yields no independent range estimate.
            if self.plant.sprint() && leg.kind == Kind::Bin && crate::DROP >= 0.30 && tries == 0 {
                let pred = self.state.pose().predict(anchor);
                let expected = opt.rim_at_goal()?;
                let matches = match ev.frame.detections.points() {
                    [] => true,
                    [p] => {
                        (p.range - crate::DROP).abs() < 0.028
                            && p.bearing.abs() < 0.090
                            && (p.bearing - pred.bearing).abs() < 0.055
                    }
                    _ => false,
                };
                let eligible = matches
                    && stationary
                    && self.model.measured_max()? <= 0.005
                    && self.last_travel.iter().all(|d| d.abs() < 0.001)
                    && (pred.range - crate::DROP).abs() < 0.023
                    && pred.bearing.abs() < 0.080
                    && (0.049..=0.121).contains(&obs.wait)
                    && obs.wait >= ev.frame.after;
                stable_bin = ev
                    .rim
                    .filter(|r| {
                        eligible
                            && (r.offset - expected.offset).abs() < 49.
                            && r.area >= (expected.area * 0.87).max(0.77)
                    })
                    .map(|r| {
                        let n = match stable_bin {
                            Some((d, a, t, k))
                                if (d - r.area).abs() < 0.040
                                    && (a - r.offset).abs() < 9.
                                    && (0.049..=0.121).contains(&(exposure - t)) =>
                            {
                                k + 1
                            }
                            _ => 1,
                        };
                        (r.area, r.offset, exposure, n)
                    });
                if stationary && (stable_bin.is_none() || matches!(action, Decision::Adjust(_))) {
                    clean_rims = false;
                }
                let centered = (pred.range - crate::DROP).abs() < 0.016
                    && pred.bearing.abs() < 0.060
                    && ev
                        .rim
                        .is_some_and(|r| (r.offset - expected.offset).abs() < 30.);
                if stable_bin.is_some_and(|(_, _, _, n)| n >= 3)
                    && clean_rims
                    && (self.reliable_views >= 2 || (self.reliable_views == 1 && centered))
                {
                    return Ok(elapsed);
                }
            }
            // Short confirmation still requires fresh post-stop imagery and
            // reliable approach views. Once compromised, use the entire
            // existing confirmation policy, including any trim and feed.
            if fast && tries == 0 && stationary {
                let pred = self.state.pose().predict(anchor);
                let points = ev.frame.detections.points();
                let z = match leg.kind {
                    Kind::Ball if points.len() == 1 && ev.frame.detections.edge_hint() == 0 => {
                        let p = points[0];
                        ((p.range - crate::GRIP).abs() <= 0.018
                            && p.bearing.abs() <= 0.070
                            && (p.range - pred.range).abs() < 0.017
                            && (p.bearing - pred.bearing).abs() < 0.060)
                            .then_some((p.range, p.bearing, 0.008, 0.028))
                    }
                    Kind::Bin
                        if (pred.range - crate::DROP).abs() <= 0.022
                            && pred.bearing.abs() <= 0.080 =>
                    {
                        let target = opt.rim_at_goal()?;
                        ev.rim
                            .filter(|r| {
                                r.area >= (0.935 * target.area).max(0.80)
                                    && (r.offset - target.offset).abs() <= 22.
                            })
                            .map(|r| (r.area, r.offset, 0.052, 12.))
                    }
                    _ => None,
                };
                if obs.wait > 0.121
                    || obs.wait + 1e-9 < ev.frame.after
                    || z.is_none()
                    || matches!(action, Decision::Adjust(_))
                {
                    fast = false;
                } else if stationary
                    && self.model.measured_max()? <= 0.005
                    && self.last_travel.iter().all(|a| a.abs() < 0.001)
                {
                    if let Some((x, y, dx, dy)) = z {
                        // A tightly centred, single new post-stop observation
                        // needs two clean, unambiguous leading associations.
                        // A cropped rim needs the extra stationary sample.
                        let tight = match leg.kind {
                            Kind::Ball => (x - crate::GRIP).abs() < 0.013 && y.abs() < 0.055,
                            Kind::Bin => {
                                ev.frame.detections.edge_hint() == 0
                                    && (pred.range - crate::DROP).abs() < 0.015
                                    && pred.bearing.abs() < 0.055
                            }
                        };
                        if tight && elapsed >= 0.10 && self.reliable_views >= 2 && prior.is_none() {
                            return Ok(elapsed);
                        }
                        if let Some((u, v, t)) = prior {
                            if (x - u).abs() <= dx
                                && (y - v).abs() <= dy
                                && (0.049..=0.121).contains(&(exposure - t))
                            {
                                return Ok(elapsed);
                            }
                            fast = false;
                        }
                        prior = Some((x, y, exposure));
                    }
                } else {
                    prior = None;
                }
            }
            // A stale approach bearing must not override conflicting fresh boxes.
            let reference = if filtered {
                self.state.aim(leg)
            } else {
                anchor
            };
            let predicted = self.state.pose().predict(reference);
            let correction = if self.tracked && tries == 0 && !filtered {
                gate.heading_check(leg.kind, action, predicted, elapsed, ahead)
            } else {
                None
            };
            if let Some(config) = self.adaptive {
                if leg.kind == Kind::Ball && ahead == 0. {
                    loss.observe(exposure, ev.frame.detections.points());
                    if matches!(action, Decision::Wait)
                        && correction.is_none()
                        && tries < opt.trim_limit
                        && limit - j > 4
                        && total < 4.0
                        && loss.retry(elapsed, predicted)
                    {
                        // A retreat uses up a correction and switches to the
                        // preview path. Discard every pre-retreat observation.
                        let id = 9001 + leg.stage() as u32 * 8 + u32::from(tries) * 2;
                        ahead = config.motion.advance_m;
                        let retreat = self
                            .cal
                            .pulse(self.state.compensated(-ahead, false), false)?;
                        if retreat.request >= 0 {
                            return Err(Fault::InvalidMotion);
                        }
                        self.pulse(retreat, false, id, PIVOT_WAIT)?;
                        self.report.corrections += 1;
                        tries += 1;
                        gate = Window::default();
                        loss = adaptive::Missing::default();
                        elapsed = 0.;
                        continue;
                    }
                }
            }
            match correction.map(Decision::Adjust).unwrap_or(action) {
                Decision::Wait => (),
                Decision::Pass => {
                    if self.adaptive.is_some() && !tracked_view {
                        // Keep the timed check without a measured stop on every image.
                        let hold = if leg.kind == Kind::Bin { 0.45 } else { 0.60 };
                        if elapsed + 1e-9 < hold {
                            if total >= 4.0 {
                                break;
                            }
                            continue;
                        }
                    }
                    if ahead > 0. {
                        if let Some(mode) = self.counted {
                            if !mode.settling.ready(elapsed, obs.wait, self.last_travel)? {
                                // The next pass must still contain four fresh,
                                // consistent images after the most recent move.
                                if total >= 4. {
                                    break;
                                }
                                continue;
                            }
                        }
                        self.feed(&gate, leg.stage() as u32)?;
                    }
                    // R12 includes .60/.45 seconds of observation. The optional
                    // feed above has already paid for its independent brake.
                    let allowance = if leg.kind == Kind::Bin { 0.45 } else { 0.60 };
                    return Ok(elapsed.min(allowance));
                }
                Decision::Adjust(z) => {
                    if tries >= opt.trim_limit
                        || (!tracked_view && elapsed < 0.390)
                        || limit - j <= 4
                    {
                        continue;
                    }
                    let id = 9000 + leg.stage() as u32 * 8 + u32::from(tries) * 2;
                    let pose = self.state.pose();
                    let mark = pose.p + Point::polar(z.range, pose.yaw + z.bearing);
                    let (turn, go) =
                        self.model
                            .aim(&self.state, mark, leg.stand() + ahead, self.cal, true)?;
                    let only_yaw = correction.is_some()
                        || leg.kind == Kind::Bin && ev.frame.detections.points().is_empty();
                    if turn.settled_metres.abs() > 0.027
                        || (!only_yaw && go.settled_metres.abs() > 0.067)
                    {
                        return Err(if leg.kind == Kind::Ball {
                            Fault::NoJawEvidence
                        } else {
                            Fault::NoRimEvidence
                        });
                    }
                    self.pulse(turn, true, id, PIVOT_WAIT)?;
                    if !only_yaw {
                        self.pulse(go, false, id + 1, 0.030)?
                    }
                    self.report.corrections += 1;
                    tries += 1;
                    loss = adaptive::Missing::default();
                    gate = Window::default();
                    elapsed = 0.;
                }
            }
            if total >= 4. {
                break;
            }
        }
        Err(if leg.kind == Kind::Bin {
            Fault::NoRimEvidence
        } else {
            Fault::NoJawEvidence
        })
    }
}
pub fn run<B: Backend>(
    plant: &mut B,
    course: &Course,
    cal: &Calibration,
    settings: Settings,
    options: Options,
) -> Result<Report, Fault> {
    run_with_approach(plant, course, cal, settings, options, Approach::Stationary)
}

/// Explicit opt-in for the projected-visibility and early-stop experiments.
/// An arm acknowledgement is not evidence that the ball was deposited.
pub fn run_with_approach<B: Backend>(
    plant: &mut B,
    course: &Course,
    cal: &Calibration,
    settings: Settings,
    options: Options,
    approach: Approach,
) -> Result<Report, Fault> {
    super::execute(plant, course, cal, settings, Some(options), approach, None)
}

/// Use calibrated bin observation distances and an explicit ball policy.
/// Pass the same optical calibration used to decode both classes of images.
pub fn run_calibrated<B: Backend>(
    plant: &mut B,
    course: &Course,
    cal: &Calibration,
    settings: Settings,
    options: Options,
    approach: Approach,
    sensor: crate::sphere::SphereCamera,
) -> Result<Report, Fault> {
    super::execute(
        plant,
        course,
        cal,
        settings,
        Some(options),
        approach,
        Some((sensor, None)),
    )
}

/// Fixed, mutually exclusive simulator policies. Moving the approach stop
/// does not move the nominal release point or relax stationary checks.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum Departure {
    /// Stop on the nominal release axis and turn in place after opening.
    Pivot,
    /// Retreat 30 mm before the next turn, except after the last release.
    Retreat30,
    /// Retreat 80 mm after a successful opening, except after the last release.
    Retreat80,
    /// End the final approach 15 mm earlier; no reversing.
    Stand285,
}
impl Departure {
    pub(super) fn stand(self, leg: Leg) -> f64 {
        let margin = if !leg.via && leg.kind == Kind::Bin && self == Self::Stand285 {
            0.015
        } else {
            0.
        };
        leg.stand() + margin
    }
    pub(super) fn retreat(self, leg: Leg) -> bool {
        matches!(self, Self::Retreat30 | Self::Retreat80)
            && leg.kind == Kind::Bin
            && !leg.via
            && leg.seq < 10
    }
    pub(super) fn reverse_m(self, leg: Leg) -> Option<f64> {
        self.retreat(leg).then_some(if self == Self::Retreat80 {
            -0.080
        } else {
            -0.030
        })
    }
}

/// Opt-in replay settings for a measured camera and post-deposit clearance.
/// These are hypotheses for a separately checked chassis and release reach.
#[derive(Debug, Clone, Copy)]
pub struct Tuning {
    pub sensor: crate::sphere::SphereCamera,
    pub departure: Departure,
}
impl Tuning {
    /// Furthest point on the tested 1 cm grid retaining 62% of the predicted
    /// vertical extent. When none qualifies, retain the nearest observation
    /// attempt. A view alone never permits an arm action.
    pub fn first_ball_view(self, mount: Mount) -> Result<f64, Fault> {
        mount.validate()?;
        for cm in (56..=87).rev() {
            let range = f64::from(cm) * 0.01;
            let z = mount.to_optical(Polar { range, bearing: 0. })?;
            if self.sensor.vertical_fraction(z)? >= 0.62 {
                return Ok(range);
            }
        }
        Ok(0.56)
    }
}

/// As run_calibrated, also selecting a first ball view from the mount and
/// applying one explicit departure policy. No implicit change to old runs.
pub fn run_tuned<B: Backend>(
    plant: &mut B,
    course: &Course,
    cal: &Calibration,
    settings: Settings,
    options: Options,
    approach: Approach,
    tuning: Tuning,
) -> Result<Report, Fault> {
    super::execute(
        plant,
        course,
        cal,
        settings,
        Some(options),
        approach,
        Some((tuning.sensor, Some(tuning.departure))),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vision::Detections;
    #[test]
    fn heading_check_cannot_create_an_action() {
        let mut w = Window::default();
        let mut z = Polar {
            range: 0.24,
            bearing: 0.28,
        };
        assert!(w
            .heading_check(Kind::Ball, Decision::Wait, z, 0.55, 0.055)
            .is_none());
        let a = w
            .heading_check(Kind::Ball, Decision::Wait, z, 0.6, 0.055)
            .unwrap();
        assert_eq!(a.bearing, 0.23);
        assert_eq!(a.range, crate::GRIP + 0.055);
        assert!(w
            .heading_check(Kind::Ball, Decision::Pass, z, 0.65, 0.055)
            .is_none());
        w.hits = 1;
        assert!(w
            .heading_check(Kind::Ball, Decision::Wait, z, 0.65, 0.055)
            .is_none());
        assert!(w
            .heading_check(Kind::Bin, Decision::Pass, z, 0.6, 0.)
            .is_none());
        z.bearing = -0.16;
        assert!(w
            .heading_check(Kind::Bin, Decision::Wait, z, 0.65, 0.)
            .is_none());
        let a = w
            .heading_check(Kind::Bin, Decision::Pass, z, 0.6, 0.)
            .unwrap();
        assert_eq!(a.bearing, -0.16);
        assert_eq!(a.range, crate::DROP);
        w.hits = 0;
        for r in [0.18, 0.32, f64::NAN] {
            assert!(w
                .heading_check(
                    Kind::Ball,
                    Decision::Wait,
                    Polar { range: r, ..z },
                    0.65,
                    0.055
                )
                .is_none())
        }
    }
    fn ev(p: &[Polar]) -> Evidence {
        Evidence {
            frame: Frame {
                kind: Kind::Ball,
                serial: 100,
                before: 0.,
                after: 0.15,
                detections: Detections::from_slice(p, 0).unwrap(),
            },
            rim: None,
        }
    }
    #[test]
    fn preview_needs_four_fresh_observations_at_its_own_pose() {
        let center = Polar {
            range: crate::GRIP + PREVIEW,
            bearing: 0.01,
        };
        let opt = Options::example();
        let mut gate = Window::default();
        for i in 0..8 {
            let t = i as f64 * 0.15;
            gate.advance(t).unwrap();
            let frame = if i == 3 {
                ev(&[center, center])
            } else {
                ev(&[center])
            };
            assert_eq!(
                matches!(gate.jaw(frame, t, opt, PREVIEW), Decision::Pass),
                i == 7
            );
        }
        let mut old = Window::default();
        for i in 0..6 {
            assert!(!matches!(
                old.jaw(ev(&[center]), 0.15 * i as f64, opt, 0.),
                Decision::Pass
            ));
        }
    }
    #[test]
    fn adaptive_needs_valid_geometry_counts_and_arm_budget() {
        use crate::counted::{Clearance, Counted, Settling};
        let mut opt = Options::example();
        opt.mount.forward = 0.055;
        let cam = crate::sphere::SphereCamera {
            lens: opt.camera,
            rows: 480,
            fy: opt.camera.fx,
            cy: 240.,
            height: 0.106,
            pitch: 25f64.to_radians(),
        };
        let config = Adaptive {
            motion: Counted {
                advance_m: 0.055,
                settling: Settling::Images,
                clearance: Clearance::Direct,
            },
            arm: ArmTimes::RACE,
            feed_limit_m_s: Some(0.005),
        };
        let pick = Approach::Adaptive(config);
        assert_eq!(pick.use_preview(opt, None), Err(Fault::Calibration));
        assert_eq!(pick.use_preview(opt, Some((cam, 0.25))), Ok(false));
        assert_eq!(pick.use_preview(opt, Some((cam, 0.29))), Ok(true));
        let cropped = crate::sphere::SphereCamera { pitch: 0., ..cam };
        assert_eq!(pick.use_preview(opt, Some((cropped, 0.24))), Ok(true));
        let guarded = Approach::Guarded(config);
        assert_eq!(guarded.use_preview(opt, None), Err(Fault::Calibration));
        assert_eq!(guarded.use_preview(opt, Some((cam, 0.29))), Ok(false));
        assert_eq!(guarded.use_preview(opt, Some((cropped, 0.29))), Ok(true));
        for top in [0., -0.1, f64::NAN, f64::INFINITY] {
            assert_eq!(
                guarded.use_preview(opt, Some((cam, top))),
                Err(Fault::Calibration)
            );
        }
        for limit in [None, Some(0.0051), Some(0.010)] {
            let unsafe_setting = Approach::Guarded(Adaptive {
                feed_limit_m_s: limit,
                ..config
            });
            assert_eq!(
                unsafe_setting.use_preview(opt, Some((cam, 0.25))),
                Err(Fault::Calibration)
            );
        }
        for invalid in [f64::NAN, 0., 0.05] {
            assert_eq!(
                Adaptive {
                    feed_limit_m_s: Some(invalid),
                    ..config
                }
                .validate(),
                Err(Fault::Calibration)
            );
        }
        let mut changed = cam;
        changed.lens.fx += 5.;
        assert_eq!(
            pick.use_preview(opt, Some((changed, 0.29))),
            Err(Fault::Calibration)
        );
    }

    #[test]
    fn preview_choice_uses_the_installed_camera() {
        let mut opt = Options::example();
        opt.mount.forward = 0.055;
        let mut camera = crate::sphere::SphereCamera {
            lens: opt.camera,
            rows: 360,
            fy: opt.camera.fx,
            cy: 180.,
            height: 0.106,
            pitch: 8f64.to_radians(),
        };
        let check =
            |camera, minimum| Approach::IfCropped { camera, minimum }.use_preview(opt, None);
        assert_eq!(check(camera, 0.58), Ok(true));
        camera.pitch = 25f64.to_radians();
        assert_eq!(check(camera, 0.58), Ok(false));
        assert_eq!(check(camera, f64::NAN), Err(Fault::Calibration));
        camera.lens.fx += 1.;
        assert_eq!(check(camera, 0.58), Err(Fault::Calibration));
        assert!(!Approach::default().use_preview(opt, None).unwrap());
    }
    #[test]
    fn sign_check_uses_the_requested_observation_distance() {
        let mut w = Window::default();
        let target = crate::GRIP + PREVIEW;
        for dz in [0.012, -0.011] {
            let z = Polar {
                range: target + dz,
                bearing: 0.15,
            };
            assert!(matches!(w.suggest(z, target), Decision::Wait));
        }
        let z = Polar {
            range: target - 0.010,
            bearing: 0.14,
        };
        assert!(matches!(w.suggest(z, target), Decision::Adjust(_)));
    }
    #[test]
    fn pipeline_charges_actual_time_and_keeps_full_age() {
        let mut reading = Readout::serial(ev(&[Polar {
            range: 0.19,
            bearing: 0.0,
        }]));
        reading.evidence.frame.after = 0.220;
        reading.wait = 0.150;
        assert_eq!(reading.exposure(0., 0.240), Err(Fault::BadFrame));
        assert!((reading.exposure(0.220, 0.240).unwrap() - 0.150).abs() < 1e-9);
        assert_eq!(reading.exposure(0.220, 0.180), Err(Fault::BadFrame));
        for w in [-0.01, 0., f64::NAN, 0.31] {
            reading.wait = w;
            assert_eq!(reading.exposure(1., 0.24), Err(Fault::BadFrame));
        }
        let mut g = Window::default();
        g.advance(0.10).unwrap();
        assert_eq!(g.advance(0.10 + 1e-13), Err(Fault::BadFrame));
    }
    #[test]
    fn bin_does_not_pass_on_queued_burst() {
        let mut z = ev(&[]);
        z.frame.kind = Kind::Bin;
        z.rim = Some(Rim {
            area: 0.95,
            offset: 0.,
        });
        let mut w = Window::default();
        for i in 0..5 {
            w.advance(i as f64 * 0.090).unwrap();
            let r = w
                .bin(z, 0.05 + i as f64 * 0.12, Options::example())
                .unwrap();
            assert_eq!(matches!(r, Decision::Pass), i == 4);
        }
    }
    #[test]
    fn four_pipelined_views_still_need_time_to_stabilize() {
        let mut gate = Window::default();
        let z = ev(&[Polar {
            range: 0.19,
            bearing: 0.01,
        }]);
        for i in 0..=4 {
            let t = i as f64 * 0.10;
            gate.advance(t).unwrap();
            assert_eq!(
                matches!(gate.jaw(z, t, Options::example(), 0.), Decision::Pass),
                i == 4
            )
        }
    }
    #[test]
    fn require_four_recent_frames() {
        let mut w = Window::default();
        let z = ev(&[Polar {
            range: 0.19,
            bearing: 0.03,
        }]);
        for i in 0..4 {
            let t = i as f64 * 0.15;
            w.advance(t).unwrap();
            assert_eq!(
                matches!(w.jaw(z, t, Options::example(), 0.), Decision::Pass),
                i == 3
            )
        }
        w.advance(1.).unwrap();
        assert!(!matches!(
            w.jaw(z, 1., Options::example(), 0.),
            Decision::Pass
        ));
        assert!(w.advance(1.).is_err());
    }
    #[test]
    fn no_trim_on_conflicting_evidence() {
        let mut w = Window::default();
        let p = Polar {
            range: 0.221,
            bearing: -0.14,
        };
        let q = Polar {
            range: 0.225,
            bearing: 0.14,
        };
        let opt = Options::example();
        assert!(matches!(w.jaw(ev(&[p]), 0., opt, 0.), Decision::Wait));
        assert!(matches!(w.jaw(ev(&[q]), 0.15, opt, 0.), Decision::Wait));
        assert!(matches!(w.jaw(ev(&[q, p]), 0.30, opt, 0.), Decision::Wait));
        assert!(matches!(w.jaw(ev(&[q]), 0.45, opt, 0.), Decision::Wait));
        assert!(matches!(
            w.jaw(ev(&[q]), 0.60, opt, 0.),
            Decision::Adjust(_)
        ));
    }
    #[test]
    fn bounded_rim_confirmation() {
        let mut w = Window::default();
        let mut z = ev(&[]);
        z.frame.kind = Kind::Bin;
        let opt = Options::example();
        for i in 0..7 {
            z.rim = if i == 2 {
                None
            } else {
                Some(Rim {
                    area: if i == 0 { 0.94 } else { 0.86 },
                    offset: 18.,
                })
            };
            let d = w.bin(z, i as f64 * 0.15, opt).unwrap();
            assert_eq!(matches!(d, Decision::Pass), i >= 5)
        }
        z.rim = Some(Rim {
            area: f64::NAN,
            offset: 0.,
        });
        assert!(w.bin(z, 2., opt).is_err());
    }
    #[test]
    fn side_mount_sees_a_shifted_rim() {
        let mut opt = Options::example();
        opt.mount.left = 0.025;
        let expected = opt.rim_at_goal().unwrap();
        assert!(expected.offset > 32. && expected.area < 0.90);
        let mut w = Window::default();
        let mut z = ev(&[]);
        z.frame.kind = Kind::Bin;
        z.rim = Some(expected);
        for i in 0..4 {
            let ready = matches!(w.bin(z, i as f64 * 0.15, opt), Ok(Decision::Pass));
            assert_eq!(ready, i == 3)
        }
        opt.mount.left = 0.14;
        assert!(opt.rim_at_goal().is_err());
    }
    #[test]
    fn one_clipped_edge_yields_only_yaw() {
        let mut w = Window::default();
        let mut z = ev(&[]);
        z.frame.kind = Kind::Bin;
        z.frame.detections = Detections::from_slice(&[], -1).unwrap();
        z.rim = Some(Rim {
            area: 0.81,
            offset: 54.,
        });
        let opt = Options::example();
        assert!(matches!(w.bin(z, 0.15, opt), Ok(Decision::Wait)));
        let Decision::Adjust(turn) = w.bin(z, 0.30, opt).unwrap() else {
            panic!("expected turn")
        };
        assert_eq!(turn.range, crate::DROP);
        assert!(turn.bearing < 0.);
    }
}
