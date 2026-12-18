//! Physical adapter for the pinned ten-ball release. No referee, object IDs
//! from the camera, clock-only arm receipts or synthetic wheel measurements.
use super::*;
use std::sync::atomic::{AtomicBool, Ordering};
use tennis_route::{
    arm::{Feedback, Monitor},
    calibration::{pwm, Calibration, Curve},
    coast,
    control::{
        verified::{self, Approach, Departure, Evidence, Options, Rim},
        Backend, Command, Receipt, Settings, GAP_METRES, GAP_US,
    },
    counted::{Arrival, Clearance, Counted, Settling},
    course::{Course, Kind, Rule},
    encoder::{EncoderConfig, Reading, Snapshot, Tracker},
    lens::Lens,
    motion::{Cruise, Response},
    red::{Component, Fusion},
    regulator::{Directive, Regulator, Segment},
    sphere::{Bounds, Policy, SphereCamera},
    vision::{Detections, Frame},
    Fault,
};

include!("release.rs");
type Result<T> = std::result::Result<T, Fault>;

fn err(f: Fault) -> io::Error {
    io::Error::other(format!("ten {f:?}"))
}
fn transport(e: io::Error) -> Fault {
    println!("TEN_IO {e}");
    Fault::Actuator
}
fn duration(s: f64) -> Result<u64> {
    if !(0.0..=24.).contains(&s) {
        return Err(Fault::InvalidMotion);
    }
    Ok((s * 1e6).round() as u64)
}
fn until(start: Instant, at: u64) {
    let delta = at.saturating_sub(us(start));
    if delta > 0 {
        thread::sleep(Duration::from_micros(delta))
    }
}

struct Profile {
    cal: Calibration,
    settings: Settings,
    opt: Options,
    sensor: SphereCamera,
    counts: EncoderConfig,
    approach: Approach,
}
impl Profile {
    fn new(t: Tune, cfg: Config, rows: u16) -> Result<Self> {
        install();
        if cfg.motor.ppr == 0
            || cfg.motor.speed_scale <= 0
            || cfg.chassis.turn_reverse
            || !(1..=100).contains(&t.far)
            || !(1..=100).contains(&t.carry)
            || ![t.down_ms, t.lift_ms, t.open_ms, t.close_ms]
                .into_iter()
                .all(|ms| (100..=3000).contains(&ms))
            || t.pad_ms > 500
            || !cfg.arm.angle_max.is_finite()
            || cfg.arm.pulse_max <= cfg.arm.pulse_min
            || (cfg.arm.id2_angle_open - cfg.arm.id2_angle_close).abs() < 1.
        {
            return Err(Fault::Calibration);
        }
        let scale = std::f64::consts::PI * f64::from(t.wheel_mm) / 1000.;
        let track = f64::from(t.track_mm) / (10. * f64::from(t.yaw_percent));
        let pitch = scale / f64::from(cfg.motor.ppr);
        let counts = EncoderConfig {
            scale: [-pitch, pitch],
            extrapolate: false,
            update_speeds: true,
        };
        // ESP32 setMotorSpeed maps a signed percentage to a 150 rpm reference.
        // RPM is the assumed motor capacity, not the protocol's full scale.
        // This changes the planner's speed estimate, never the wire limit.
        const COMMAND_RPM: f64 = 150.;
        let target_rpm = COMMAND_RPM * f64::from(limit(t, cfg)) / 100.;
        let top = scale * target_rpm.min(RPM) / 60.;
        let times = [0., 0.05, 0.10, 0.125, 0.18, 0.28, 0.7, 1.6, 2.8];
        let values = times.map(|s: f64| {
            let d = (s - 0.100).max(0.);
            d + 0.07 * (-d / 0.1).exp_m1()
        });
        let c = Curve::new(&times, &values)?;
        let cal = Calibration::measured(c.clone(), c, top, track)?;
        let settings = Settings::example(Response::example(0.084, 0.100));
        let lens = Lens::default();
        let sensor = SphereCamera {
            rows,
            cy: f64::from(rows) / 2.,
            ..lens.sensor
        }
        .validate()?;
        let opt = Options {
            camera: sensor.lens,
            mount: lens.mount,
            max_frames: Options::TRACKED_FRAMES,
            ..Options::example()
        };
        opt.rim_at_goal()?;
        sensor.bin_stands(opt.mount)?;
        let a = tennis_route::tactics::tactics();
        let approach = Approach::Guarded(verified::Adaptive {
            motion: Counted {
                // Inspect at 280 mm while more of the ball is visible.
                // Measured wheel travel still ends at the 210 mm grip point.
                advance_m: 0.070,
                settling: Settling::Images,
                clearance: Clearance::Inward {
                    wall_margin: a.wall,
                    inward: a.inward,
                    corridor: a.corridor,
                    away: a.away,
                },
            },
            arm: verified::ArmTimes::RACE,
            feed_limit_m_s: Some(0.005),
        });
        Ok(Self {
            cal,
            settings,
            opt,
            sensor,
            counts,
            approach,
        })
    }
}

fn course() -> Result<Course> {
    let c = Course::race(FIELD, RULE)?;
    if c.active_balls().len() != 10
        || c.legs().iter().filter(|l| !l.via).count() != 20
        || c.legs()
            .iter()
            .filter(|l| !l.via)
            .enumerate()
            .any(|(n, l)| l.stage() != n)
    {
        return Err(Fault::Course);
    }
    Ok(c)
}
pub(super) fn preflight(t: Tune, cfg: Config) -> io::Result<()> {
    course().map_err(err)?;
    for h in [360, 480] {
        Profile::new(t, cfg, h).map_err(err)?;
    }
    Ok(())
}
fn limit(t: Tune, cfg: Config) -> i16 {
    wheel_pwm(
        t.far.min(t.carry),
        cfg.motor.min_speed,
        cfg.motor.speed_scale,
    )
}
// Convert the simulation's 13..65 levels through the real dead zone. No
// override of the paired motor configuration and no unbounded extrapolation.
fn request(level: i16, t: Tune, cfg: Config) -> Result<i32> {
    if level == 0 {
        return Ok(0);
    }
    if !(13..=65).contains(&level.unsigned_abs()) {
        return Err(Fault::InvalidMotion);
    }
    let m = cfg.motor;
    let target = (level.abs() * limit(t, cfg) + 32) / 65;
    let q = (1..=t.far.min(t.carry))
        .min_by_key(|&v| (wheel_pwm(v, m.min_speed, m.speed_scale) - target).abs())
        .ok_or(Fault::Calibration)?;
    Ok(q * i32::from(level.signum()))
}
// Bound forward travel between visual observations. A missing wheel,
// reversed encoder or implausible jump must not run down the cruise timer.
fn forward_progress(cfg: EncoderConfig, base: Snapshot, now: Snapshot, limit: f64) -> Result<()> {
    let dt = now.at_us.checked_sub(base.at_us).ok_or(Fault::BadFrame)? as f64 * 1e-6;
    for i in 0..2 {
        let advance = f64::from(now.raw[i].wrapping_sub(base.raw[i])) * cfg.scale[i];
        if advance < -0.010
            || advance > (dt * 0.55 + 0.001).min(limit + 0.040)
            || (dt > 0.4 && advance < 0.002)
        {
            return Err(Fault::InvalidMotion);
        }
    }
    Ok(())
}

fn snapshot(m: &mut Motor, start: Instant) -> Result<Snapshot> {
    let sent = us(start);
    let raw = m.counts().map_err(transport)?;
    let got = us(start);
    if got - sent > 20_000 {
        return Err(Fault::BadFrame);
    }
    Ok(Snapshot {
        at_us: sent + (got - sent) / 2,
        raw,
    })
}

fn reading(m: &mut Motor, start: Instant, previous: Option<Snapshot>) -> Result<Reading> {
    let previous = match previous {
        Some(s) if us(start).saturating_sub(s.at_us) < 28_000 => s,
        _ => snapshot(m, start)?,
    };
    until(start, previous.at_us + 6_000);
    let latest = snapshot(m, start)?;
    Ok(Reading {
        previous,
        latest,
        now_us: us(start),
    })
}

fn motion_ok(car: &Car) -> Result<()> {
    car.check().map_err(transport)?;
    if us(car.start) > 300_000_000 {
        return Err(Fault::Deadline);
    }
    Ok(())
}

struct Board<'a> {
    car: &'a mut Car,
    vision: &'a mut Vision,
    p: &'a Profile,
    cfg: Config,
    t: Tune,
    last: Option<Reading>,
    queued: Option<Reading>,
    history: Vec<Snapshot>,
    discard: bool,
    braked: bool,
    hold_pivot: bool,
    brake_latched: bool,
    target: Option<(f64, f64, f64)>,
    holding: bool,
    cycle: u8,
}
impl Board<'_> {
    fn brake(&mut self) -> Result<()> {
        self.car.brake().map_err(transport)?;
        self.braked = true;
        self.discard = true;
        Ok(())
    }
    fn drive(&mut self, l: i16, r: i16) -> Result<()> {
        motion_ok(self.car)?;
        self.braked = false;
        self.car
            .m
            .drive(request(l, self.t, self.cfg)?, request(r, self.t, self.cfg)?);
        self.discard = true;
        motion_ok(self.car)
    }
    fn wait(&self, seconds: f64) -> Result<()> {
        self.car
            .wait(duration(seconds)?.div_ceil(1000))
            .map_err(transport)?;
        motion_ok(self.car)
    }
    // Refresh a successful brake only during the existing pivot settle wait.
    // The motor API checks both replies. A failed command is never retried.
    fn settle_pivot(&mut self, seconds: f64) -> Result<()> {
        let start = Instant::now();
        let end = duration(seconds)?;
        let mut next = 10_000;
        while next < end.min(600_000) {
            until(start, next);
            if us(start) >= end.min(600_000) {
                break;
            }
            motion_ok(self.car)?;
            self.brake()?;
            next = us(start) + 10_000;
        }
        self.wait(end.saturating_sub(us(start)) as f64 * 1e-6)
    }
    fn regulate(&mut self, segment: Segment, seconds: f64, mut levels: [i16; 2]) -> Result<()> {
        let start = self.car.start;
        let first = reading(&mut self.car.m, start, self.last.map(|r| r.latest))?;
        // Use the same decay estimate as the route planner. The brief
        // approach stop and repeated pivot brakes have a different response
        // from the single brake following a metered straight.
        let pivot = matches!(segment, Segment::Pulse { pivot: true, .. });
        let refreshed = (pivot && self.hold_pivot) || matches!(segment, Segment::Approach { .. });
        let brake = coast::braking(self.p.settings.response.brake, refreshed, false, 0., 0.);
        let mut reg = Regulator::new(self.p.counts, first, segment, seconds, brake)?;
        if matches!(segment, Segment::Approach { .. }) {
            if let Some((r, b, w)) = self.target.take() {
                reg.track_target(r, b, w)?
            }
        }
        let change = matches!(
            segment,
            Segment::Approach {
                arrival: Arrival { last: false, .. },
                ..
            }
        );
        let mut prev = first.latest;
        let end = first.now_us + duration(seconds)?;
        self.drive(levels[0], levels[1])?;
        let mut refreshed = us(start);
        while let Some(next) = reg.next_poll_us() {
            motion_ok(self.car)?;
            // A non-final segment hands off at its duration, without fabricating
            // an exact-deadline encoder sample on a non-real-time serial port.
            if change && next >= end {
                until(start, end);
                return Ok(());
            }
            until(start, next.saturating_sub(2_000));
            let r = reading(&mut self.car.m, start, Some(prev))?;
            prev = r.latest;
            if change && r.now_us >= end {
                return Ok(());
            }
            match reg.poll(r)? {
                Directive::ChangeSpeed => return Ok(()),
                Directive::Brake => {
                    self.brake_latched = matches!(segment, Segment::Approach { .. });
                    self.brake()?;
                    if pivot && self.hold_pivot {
                        coast::stop_pivot(r);
                    }
                    return Ok(());
                }
                Directive::Continue => {}
                Directive::Slow(v) => {
                    let v = v.map(i16::from);
                    if v != levels {
                        levels = v;
                        self.drive(levels[0], levels[1])?;
                        refreshed = us(start);
                    }
                }
                _ => return Err(Fault::InvalidMotion),
            }
            if us(start) - refreshed >= 70_000 {
                self.drive(levels[0], levels[1])?;
                refreshed = us(start);
            }
        }
        Err(Fault::Deadline)
    }
}

fn observe(sensor: SphereCamera, kind: Kind, image: &Image) -> Result<(Detections, Option<Rim>)> {
    if image.w != 640 || image.h != i32::from(sensor.rows) {
        return Err(Fault::BadFrame);
    }
    if kind == Kind::Bin {
        let Some(b) = &image.red else {
            return Ok((Detections::default(), None));
        };
        let d = sensor.bin(
            Component {
                left: f64::from(b.x),
                width: f64::from(b.w),
                top: f64::from(b.y),
                bottom: f64::from(b.y + b.h),
            },
            0.,
            Fusion::Weighted {
                radius_sd: 0.0025,
                optical_scale: 1.5,
            },
        )?;
        return Ok((
            d,
            Some(Rim {
                area: f64::from(b.area_ratio),
                offset: f64::from(b.cx) - 320.,
            }),
        ));
    }
    let mut boxes = Vec::new();
    let mut scores = Vec::new();
    for d in &image.boxes {
        let b = d.bbox;
        if ![b.x, b.y, b.w, b.h].into_iter().all(f32::is_finite) || b.w <= 0. || b.h <= 0. {
            return Err(Fault::BadFrame);
        }
        let mut r = Bounds::from_center(b.x.into(), b.y.into(), b.w.into(), b.h.into());
        r.left = r.left.max(0.);
        r.right = r.right.min(640.);
        r.top = r.top.max(0.);
        r.bottom = r.bottom.min(f64::from(sensor.rows));
        boxes.push(r);
        scores.push(d.score);
    }
    Ok((sensor.scored_balls(&boxes, Policy::Cap, &scores)?, None))
}

const VIEW_TIMEOUT_US: u64 = 215_000;

// fresh_capture calls this before its interruptible 12 ms wait. It alone
// classifies EIO/EINTR/EAGAIN and requires a new, complete camera buffer.
// Share one retry across flushing a buffered frame and taking the real one.
fn camera_retry(stopped: bool, elapsed_us: impl Fn() -> u64) -> impl FnMut() -> io::Result<()> {
    let mut available = stopped;
    move || {
        ensure(
            std::mem::take(&mut available)
                && !stop_requested()
                && elapsed_us() < VIEW_TIMEOUT_US - 12_000,
            "ten camera retry unavailable",
        )
    }
}

fn stopped_for_capture(braked: bool, boundary: Reading) -> bool {
    braked && boundary.previous.raw == boundary.latest.raw
}

// False means a transient UVC read failure. A partial buffer, a lost device,
// or a failed TPU invocation must propagate as an error instead.
fn camera_buffer(read: io::Result<()>) -> io::Result<bool> {
    match read {
        Ok(()) => Ok(true),
        Err(e) if matches!(e.raw_os_error(), Some(5 | 4 | 11)) => Ok(false),
        Err(e) => Err(e),
    }
}

fn in_stride(
    kind: Kind,
    rows: u16,
    gap: &AtomicBool,
    elapsed: impl Fn() -> u64,
    mut read: impl FnMut() -> io::Result<Option<Image>>,
) -> io::Result<Image> {
    let first = read()?;
    let missing = first.is_none();
    if let Some(image) = first {
        // A clipped, ambiguous or mismatching object is not a blank scene.
        if image.w != 640
            || image.h != i32::from(rows)
            || (kind == Kind::Ball && !image.boxes.is_empty())
            || (kind == Kind::Bin && image.red.is_some())
            || elapsed() >= GAP_US / 2
        {
            return Ok(image);
        }
    }
    ensure(
        !stop_requested() && elapsed() < GAP_US / 2,
        "ten camera gap too late",
    )?;
    gap.store(true, Ordering::Release);
    if missing {
        interruptible_wait(12);
    }
    ensure(
        !stop_requested() && elapsed() < GAP_US,
        "ten camera gap expired",
    )?;
    // One budget shared by an empty detection and a transient camera error.
    let fresh = read()?.ok_or_else(|| io::Error::other("ten repeated camera error"))?;
    ensure(
        !stop_requested() && elapsed() < GAP_US,
        "ten camera recovery late",
    )?;
    Ok(fresh)
}

fn check_gap(cfg: EncoderConfig, base: Snapshot, now: Snapshot, elapsed: u64) -> Result<()> {
    if elapsed >= GAP_US || stop_requested() {
        return Err(Fault::Deadline);
    }
    forward_progress(cfg, base, now, GAP_METRES)?;
    let [l, r] = [0, 1].map(|i| f64::from(now.raw[i].wrapping_sub(base.raw[i])) * cfg.scale[i]);
    if [l, r].iter().any(|d| !(-0.001..GAP_METRES).contains(d))
        || (l - r).abs() > 0.010
        || elapsed >= 65_000 && l.min(r) < 0.0003
    {
        return Err(Fault::InvalidMotion);
    }
    Ok(())
}

impl Board<'_> {
    fn view(&mut self, kind: Kind, inspect: bool, in_motion: bool) -> Result<Evidence> {
        motion_ok(self.car)?;
        let start = self.car.start;
        let boundary = self.last.ok_or(Fault::InvalidState)?;
        let m = &mut self.car.m;
        let vision = &mut self.vision;
        let discard = inspect && self.discard;
        let elapsed = || us(start).saturating_sub(boundary.now_us);
        let mut retry = camera_retry(stopped_for_capture(self.braked, boundary), elapsed);
        let done = AtomicBool::new(false);
        let gap = AtomicBool::new(false);
        let coast = in_motion && !inspect && !self.braked;
        let counts = self.p.counts;
        let rows = self.p.sensor.rows;
        // CVI stays on this thread. A second reader owns the motor exclusively
        // until capture and inference finish. No simultaneous UART users.
        let (image, mut samples) = thread::scope(|s| -> Result<_> {
            let reader = s.spawn(|| -> Result<Vec<Snapshot>> {
                let mut hist = Vec::new();
                let mut last = boundary.latest.at_us;
                while !done.load(Ordering::Acquire) {
                    let budget = if gap.load(Ordering::Acquire) {
                        GAP_US
                    } else {
                        VIEW_TIMEOUT_US
                    };
                    if elapsed() >= budget || stop_requested() {
                        m.brake();
                        return Err(Fault::Deadline);
                    }
                    if us(start).saturating_sub(last) >= 18_000 {
                        let snap = snapshot(m, start).inspect_err(|_| {
                            m.brake();
                        })?;
                        if gap.load(Ordering::Acquire) {
                            check_gap(counts, boundary.latest, snap, elapsed()).inspect_err(
                                |_| {
                                    m.brake();
                                },
                            )?;
                        }
                        last = snap.at_us;
                        hist.push(snap);
                    } else {
                        thread::sleep(Duration::from_millis(2))
                    }
                }
                Ok(hist)
            });
            let get = (|| -> io::Result<Image> {
                if coast {
                    return in_stride(kind, rows, &gap, elapsed, || {
                        let begin = us(start);
                        if !camera_buffer(vision.camera.get_frame_into(&mut vision.frame))? {
                            vision.dropped += 1;
                            return Ok(None);
                        }
                        vision
                            .infer_captured(begin, kind == Kind::Bin, false)
                            .map(Some)
                    });
                }
                if discard {
                    fresh_capture(
                        &mut vision.dropped,
                        || vision.camera.get_frame_into(&mut vision.frame),
                        &mut retry,
                    )?;
                }
                vision.next(kind == Kind::Bin, false, retry)
            })();
            done.store(true, Ordering::Release);
            let hist = reader.join().map_err(|_| Fault::Actuator)??;
            if elapsed() > VIEW_TIMEOUT_US {
                return Err(Fault::Deadline);
            }
            Ok((get.map_err(transport)?, hist))
        })?;
        if inspect {
            self.discard = false;
        }
        let (detections, rim) = observe(self.p.sensor, kind, &image)?;
        let end = reading(m, start, samples.last().copied().or(Some(boundary.latest)))?;
        if end.previous.at_us > boundary.latest.at_us && samples.last() != Some(&end.previous) {
            samples.push(end.previous);
        }
        if samples.len() > 10 || image.stamp <= boundary.now_us || end.latest.at_us < image.stamp {
            return Err(Fault::BadFrame);
        }
        if gap.load(Ordering::Acquire) {
            check_gap(counts, boundary.latest, end.latest, elapsed())?;
            println!(
                "TEN_GAP {:?} wait_us={}",
                kind,
                end.now_us - boundary.now_us
            );
        }
        self.history = samples;
        self.queued = Some(end);
        // No sensor shutter timestamp in this UVC ABI. Use host frame delivery
        // as an estimate and keep sprint and overlapping arm travel disabled.
        let frame = Frame {
            serial: image.stamp,
            kind,
            before: (image.stamp - boundary.now_us) as f64 * 1e-6,
            after: (end.now_us - image.stamp) as f64 * 1e-6,
            detections: self.p.opt.mount.map(detections)?,
        };
        println!(
            "TEN_FRAME {} {:?} terminal={} n={} wait_us={} infer_us={}",
            image.stamp,
            kind,
            inspect,
            frame.detections.points().len(),
            end.now_us - boundary.now_us,
            image.timing.forward_us
        );
        Ok(Evidence { frame, rim })
    }
}

fn angles(cfg: Config, raw: [i32; 3]) -> Result<[f32; 3]> {
    let a = cfg.arm;
    if raw.iter().any(|v| !(a.pulse_min..=a.pulse_max).contains(v)) {
        return Err(Fault::Actuator);
    }
    Ok(raw.map(|v| (v - a.pulse_min) as f32 * a.angle_max / (a.pulse_max - a.pulse_min) as f32))
}
fn feedback(cfg: Config, joints: [f32; 3], elapsed_ms: u32) -> Result<Feedback> {
    let a = cfg.arm;
    let span = a.id2_angle_open - a.id2_angle_close;
    let opening = (joints[2] - a.id2_angle_close) / span;
    if !(-0.05..=1.05).contains(&opening) {
        return Err(Fault::Actuator);
    }
    let delta = (a.servo0_grab - a.servo0_lift).abs();
    if delta < 1. {
        return Err(Fault::Calibration);
    }
    let err0 = (joints[0] - a.servo0_lift).abs();
    let err1 = (joints[1] - a.servo1_lift).abs();
    let clear = err0 <= 3. && err1 <= 3.;
    let jaw_open = if (joints[2] - a.id2_angle_open).abs() <= 0.45 {
        1.
    } else {
        f64::from(opening.clamp(0., 1.))
    };
    // A blocked, partially closed jaw is a grip proxy, not a load cell.
    let loaded = opening * span.abs() > a.grab_close_tolerance_deg && opening <= 0.60;
    Ok(Feedback {
        elapsed_ms,
        loaded,
        clear,
        home: false,
        jaw_open,
        lift: if clear {
            1.
        } else {
            f64::from((1. - err0 / delta).clamp(0., 1.))
        },
    })
}

impl Board<'_> {
    fn joints(&mut self) -> Result<[f32; 3]> {
        let arm = self.car.arm().map_err(transport)?;
        let mut raw = [0; 3];
        for (id, val) in raw.iter_mut().enumerate() {
            *val = arm.query_position(id as i32).ok_or_else(|| {
                println!("NO_PRAD id={id}");
                Fault::Actuator
            })?;
        }
        angles(self.cfg, raw)
    }
    fn home(&mut self) -> Result<()> {
        let a = self.cfg.arm;
        let t = self.t;
        let arm = self.car.arm().map_err(transport)?;
        arm.set_angle(0, a.servo0_ready, t.lift_ms);
        arm.set_angle(1, a.servo1_ready, t.lift_ms);
        arm.set_angle(2, a.id2_angle_open, t.open_ms);
        self.car
            .wait((t.lift_ms.max(t.open_ms) + t.pad_ms) as u64)
            .map_err(transport)?;
        let [u, v, w] = self.joints()?;
        if (u - a.servo0_ready).abs() > 4.
            || (v - a.servo1_ready).abs() > 4.
            || (w - a.id2_angle_open).abs() > 4.
        {
            return Err(Fault::Actuator);
        }
        Ok(())
    }
    fn stationary(&mut self) -> Result<()> {
        self.brake()?;
        for _ in 0..15 {
            self.car.poll().map_err(transport)?;
            if self.car.odom.now.stopped() {
                self.car.wait(20).map_err(transport)?;
                self.car.poll().map_err(transport)?;
                if self.car.odom.now.stopped() {
                    return Ok(());
                }
            }
            self.car.wait(15).map_err(transport)?;
        }
        Err(Fault::Stop)
    }
    fn move_arm(&mut self, kind: Kind) -> Result<Receipt> {
        self.stationary()?;
        let a = self.cfg.arm;
        let t = self.t;
        if self.holding != (kind == Kind::Bin) {
            return Err(Fault::InvalidState);
        }
        if kind == Kind::Ball {
            let arm = self.car.arm().map_err(transport)?;
            arm.set_angle(2, a.id2_angle_open, t.down_ms);
            arm.set_angle(0, a.servo0_grab, t.down_ms);
            arm.set_angle(1, a.servo1_grab, t.down_ms);
            self.car
                .wait((t.down_ms + t.pad_ms) as u64)
                .map_err(transport)?;
            let [u, v, w] = self.joints()?;
            if (u - a.servo0_grab).abs() > 4.
                || (v - a.servo1_grab).abs() > 4.
                || (w - a.id2_angle_open).abs() > 4.
            {
                return Err(Fault::Actuator);
            }
            self.car
                .arm()
                .map_err(transport)?
                .set_angle(2, a.id2_angle_close, t.close_ms);
            self.car
                .wait((t.close_ms + t.pad_ms) as u64)
                .map_err(transport)?;
            let arm = self.car.arm().map_err(transport)?;
            arm.set_angle(0, a.servo0_lift, t.lift_ms);
            arm.set_angle(1, a.servo1_lift, t.lift_ms);
            self.car
                .wait((t.lift_ms + t.pad_ms) as u64)
                .map_err(transport)?;
        } else {
            let f = feedback(self.cfg, self.joints()?, 0)?;
            if !f.loaded || !f.clear {
                return Err(Fault::Grip);
            }
            self.car
                .arm()
                .map_err(transport)?
                .set_angle(2, a.id2_angle_open, t.open_ms);
            self.car
                .wait((t.open_ms + t.pad_ms) as u64)
                .map_err(transport)?;
        }
        // The monitor's clock starts at the first post-move poll. All
        // positioning waits above are separately bounded and interruptible.
        let mut monitor = Monitor::start(kind, false, false, 600)?;
        let start = Instant::now();
        let mut next = 0;
        loop {
            until(start, next);
            next = us(start) + 40_000;
            let joints = self.joints()?;
            let f = feedback(self.cfg, joints, start.elapsed().as_millis().max(1) as u32)?;
            println!(
                "TEN_ARM {kind:?} {joints:?} {} loaded={} clear={}",
                f.elapsed_ms, f.loaded, f.clear
            );
            if let Some(r) = monitor.poll(f)? {
                self.holding = r == Receipt::Held;
                if r == Receipt::Opened {
                    self.cycle += 1;
                    println!(
                        "RELEASE_CYCLE {} ten={} verify_bottom_impact_in_video",
                        us(self.car.start),
                        self.cycle
                    );
                    if self.cycle < 10 {
                        self.home()?;
                    }
                }
                return Ok(r);
            }
        }
    }
}

impl Backend for Board<'_> {
    fn predictive_vision(&self) -> bool {
        true
    }
    fn tight_turn(&mut self, enabled: bool) -> Result<()> {
        self.hold_pivot = enabled;
        Ok(())
    }
    fn encoder_config(&self) -> Option<EncoderConfig> {
        Some(self.p.counts)
    }
    fn counted_motion(&self) -> bool {
        true
    }
    fn encoders(&mut self) -> Result<Reading> {
        motion_ok(self.car)?;
        let r = if let Some(r) = self.queued.take() {
            r
        } else {
            self.history.clear();
            reading(&mut self.car.m, self.car.start, self.last.map(|r| r.latest))?
        };
        let before = coast::diagnostic()[0];
        coast::observe(r);
        let [class, elapsed, attempts] = coast::diagnostic();
        if class != before {
            println!("TEN_BRAKE class={class} elapsed_ms={elapsed} attempts={attempts}");
        }
        self.last = Some(r);
        Ok(r)
    }
    fn wheel_history(&self) -> Result<&[Snapshot]> {
        Ok(&self.history)
    }
    fn begin(&mut self, stage: u8, via: bool) -> Result<()> {
        if stage != 2 * self.cycle + u8::from(self.holding) {
            return Err(Fault::InvalidState);
        }
        println!("TEN_STAGE {} via={via} us={}", stage, us(self.car.start));
        motion_ok(self.car)
    }
    fn command(&mut self, cmd: Command) -> Result<()> {
        motion_ok(self.car)?;
        match cmd {
            Command::Pulse {
                cmd, pivot, wait, ..
            } => {
                let level =
                    i16::from(pwm(cmd.request.unsigned_abs())?) * i16::from(cmd.request.signum());
                self.regulate(
                    Segment::Pulse {
                        metres: cmd.settled_metres,
                        pivot,
                        separate: false,
                    },
                    cmd.seconds,
                    [if pivot { -level } else { level }, level],
                )?;
                if pivot && self.hold_pivot && self.braked {
                    return self.settle_pivot(wait);
                }
                self.wait(wait)
            }
            Command::Cruise { cmd, .. } => {
                let start = self.car.start;
                let base = self.last.ok_or(Fault::InvalidState)?.latest;
                let max = self.p.cal.top() * cmd.seconds;
                let end = us(start) + duration(cmd.seconds)?;
                let mut window = base;
                let mut refreshed = None;
                loop {
                    if refreshed.is_none_or(|t| us(start) - t > 50_000) {
                        self.drive(cmd.left_pwm.into(), cmd.right_pwm.into())?;
                        refreshed = Some(us(start));
                    }
                    until(start, (us(start) + 24_000).min(end));
                    let now = snapshot(&mut self.car.m, start)?;
                    forward_progress(self.p.counts, base, now, max)?;
                    forward_progress(self.p.counts, window, now, max)?;
                    if now.at_us - window.at_us >= 410_000 {
                        window = now;
                    }
                    if us(start) >= end {
                        break;
                    }
                }
                motion_ok(self.car)
            }
            Command::Brake { wait, .. } => {
                self.brake_latched = false;
                self.brake()?;
                self.wait(wait)
            }
            Command::Still { seconds } => {
                self.brake()?;
                self.wait(seconds)
            }
        }
    }
    fn steer_target(&mut self, range: f64, bearing: f64, track: f64) {
        self.target = Some((range, bearing, track));
    }
    fn approach(&mut self, _: u32, cmd: Cruise, arrival: Arrival) -> Result<()> {
        if !arrival.remaining_m.is_finite() {
            return Err(Fault::InvalidMotion);
        }
        if self.brake_latched || arrival.remaining_m <= 0. {
            self.brake_latched = true;
            return self.brake();
        }
        let levels = [cmd.left_pwm, cmd.right_pwm];
        self.regulate(
            Segment::Approach {
                arrival,
                levels,
                top_m_s: self.p.cal.top(),
            },
            cmd.seconds,
            levels.map(i16::from),
        )
    }
    fn capture(&mut self, kind: Kind, _: u32) -> Result<Frame> {
        Ok(self.view(kind, false, false)?.frame)
    }
    fn capture_in_stride(&mut self, kind: Kind, _: u32) -> Result<Frame> {
        Ok(self.view(kind, false, true)?.frame)
    }
    fn inspect(&mut self, kind: Kind, _: u32) -> Result<Evidence> {
        self.view(kind, true, false)
    }
    fn action(&mut self, kind: Kind, _: f64) -> Result<Receipt> {
        self.move_arm(kind)
    }
    fn stop(&mut self) -> Result<()> {
        self.brake()
    }
}

fn execute<B: Backend>(backend: &mut B, course: &Course, p: &Profile) -> Result<()> {
    let report = verified::run_tuned(
        backend,
        course,
        &p.cal,
        p.settings,
        p.opt,
        p.approach,
        verified::Tuning {
            sensor: p.sensor,
            departure: Departure::Retreat80,
        },
    )?;
    if report.completed_actions != 20 {
        return Err(Fault::Unconfirmed);
    }
    println!(
        "TEN_DONE actions={} views={} terminal={} verify_deposits_in_video",
        report.completed_actions, report.images, report.terminal_images
    );
    Ok(())
}

// The start gate requires one accepted ball in at most two images. An
// additional image after a hit cannot improve that decision.
fn check_start(
    sensor: SphereCamera,
    mut next: impl FnMut() -> io::Result<Image>,
) -> io::Result<()> {
    for _ in 0..2 {
        let (detections, _) = observe(sensor, Kind::Ball, &next()?).map_err(err)?;
        if !detections.points().is_empty() {
            return Ok(());
        }
    }
    Err(io::Error::other("ten has no starting ball in view"))
}

pub(super) fn race(t: Tune, cfg: Config, start: Instant) -> io::Result<()> {
    let route = course().map_err(err)?;
    println!("TEN_START field={FIELD} rule={RULE:?} chart={CHART} balls=10");
    let mut vision = Vision::open(t, start)?;
    let p = Profile::new(t, cfg, vision.camera.info().height).map_err(err)?;
    // No actuator is open yet. Allow at most one failed read across both images.
    let preflight = Instant::now();
    let mut retry = camera_retry(true, || us(preflight));
    check_start(p.sensor, || vision.next(false, false, &mut retry))?;
    let mut car = Car::open(t, cfg, start, true)?;
    let mut board = Board {
        car: &mut car,
        vision: &mut vision,
        p: &p,
        cfg,
        t,
        last: None,
        queued: None,
        history: Vec::new(),
        discard: true,
        braked: false,
        hold_pivot: false,
        brake_latched: false,
        target: None,
        holding: false,
        cycle: 0,
    };
    let run = (|| -> Result<()> {
        board.stationary()?;
        let first = board.encoders()?;
        Tracker::new(p.counts, first)?;
        if first.previous.raw != first.latest.raw {
            return Err(Fault::Stop);
        }
        board.joints()?;
        board.home()?;
        execute(&mut board, &route, &p)
    })();
    car.stop();
    run.map_err(err)?;
    ensure(!car.m.faulted(), "ten final brake")
}

#[cfg(test)]
mod tests {
    use super::*;
    fn config() -> (Tune, Config) {
        let mut t = Tune::parse(include_str!("../../../params.toml")).unwrap();
        // Actual card limits, not the older example's 48/42 bench settings.
        t.far = 90;
        t.carry = 84;
        let mut cfg = Config::default();
        cfg.motor.min_speed = 22;
        cfg.motor.speed_scale = 50;
        cfg.motor.ppr = 4680;
        (t, cfg)
    }
    #[test]
    fn stopped_camera_retries_one_read_not_one_per_buffer() {
        // Trial 20: one EIO after lift, then CAPTURE_RECOVERED retries=1.
        let mut dropped = 0;
        let mut retry = camera_retry(true, || 30_000);
        let mut reads = [5, 0].into_iter();
        fresh_capture(
            &mut dropped,
            || match reads.next().unwrap() {
                0 => Ok(()),
                code => Err(io::Error::from_raw_os_error(code)),
            },
            &mut retry,
        )
        .unwrap();
        assert_eq!((dropped, reads.len()), (1, 0));
        let mut attempts = 0;
        assert!(fresh_capture(
            &mut dropped,
            || {
                attempts += 1;
                Err(io::Error::from_raw_os_error(5))
            },
            retry
        )
        .is_err());
        assert_eq!(attempts, 1);
    }

    #[test]
    fn capture_faults_still_stop_moving_or_expired_views() {
        let s = Snapshot {
            at_us: 10_000,
            raw: [-4, 7],
        };
        let mut pair = Reading {
            previous: s,
            latest: Snapshot { at_us: 20_000, ..s },
            now_us: 21_000,
        };
        assert!(stopped_for_capture(true, pair));
        assert!(!stopped_for_capture(false, pair));
        pair.latest.raw[0] -= 1;
        assert!(!stopped_for_capture(true, pair));
        for (stopped, age, errno, expected_reads) in [
            (false, 0, 5, 1),
            (true, VIEW_TIMEOUT_US - 12_000, 5, 1),
            (true, 0, 19, 1),
            (true, 0, 5, 2),
        ] {
            let mut attempts = 0;
            let result = fresh_capture(
                &mut 0,
                || {
                    attempts += 1;
                    Err(io::Error::from_raw_os_error(errno))
                },
                camera_retry(stopped, || age),
            );
            assert!(result.is_err());
            assert_eq!(attempts, expected_reads);
        }
    }
    #[test]
    fn stride_replays_empty_frame_then_reacquired_box_and_retries_eio_once() {
        // R09 boot-00000020 had no detection at 4056907 us. The next
        // complete box arrived at 4104146 us, with no stationary interval.
        let image = |stamp, got_ball| Image {
            w: 640,
            h: 360,
            begin: stamp - 4000,
            stamp,
            timing: Default::default(),
            red_us: 0,
            red: None,
            boxes: if got_ball {
                vec![Detection {
                    bbox: crate::detector::Box2d {
                        x: 309.4,
                        y: 190.,
                        w: 44.1,
                        h: 41.6,
                    },
                    score: 0.666,
                    ..Default::default()
                }]
            } else {
                vec![]
            },
        };
        let gap = AtomicBool::new(false);
        for first in [Some(image(4056907, false)), None] {
            gap.store(false, Ordering::Release);
            let mut frames = [first, Some(image(4104146, true))].into_iter();
            let got = in_stride(
                Kind::Ball,
                360,
                &gap,
                || 47_239,
                || Ok(frames.next().unwrap()),
            )
            .unwrap();
            assert_eq!(got.stamp, 4104146);
            assert_eq!(got.boxes.len(), 1);
            assert!(gap.load(Ordering::Acquire));
        }
        gap.store(false, Ordering::Release);
        let mut frames = [Some(image(4104146, true))].into_iter();
        in_stride(
            Kind::Ball,
            360,
            &gap,
            || 47_239,
            || Ok(frames.next().unwrap()),
        )
        .unwrap();
        assert!(!gap.load(Ordering::Acquire));
    }

    #[test]
    fn stride_rejects_repeat_late_partial_and_disconnected_reads() {
        for errno in [4, 5, 11] {
            assert!(!camera_buffer(Err(io::Error::from_raw_os_error(errno))).unwrap());
        }
        assert!(camera_buffer(Err(io::Error::from_raw_os_error(19))).is_err());
        assert!(camera_buffer(Err(io::ErrorKind::UnexpectedEof.into())).is_err());
        for (age, attempts) in [(0, 2), (GAP_US / 2, 1)] {
            let gap = AtomicBool::new(false);
            let mut reads = 0;
            assert!(in_stride(
                Kind::Ball,
                360,
                &gap,
                || age,
                || {
                    reads += 1;
                    Ok(None)
                }
            )
            .is_err());
            assert_eq!(reads, attempts);
        }
        let mut reads = 0;
        assert!(in_stride(
            Kind::Ball,
            360,
            &AtomicBool::new(false),
            || 0,
            || {
                reads += 1;
                Err(io::Error::other("inference failed"))
            }
        )
        .is_err());
        assert_eq!(reads, 1);
    }

    #[test]
    fn stride_fails_closed_on_wheel_fault_or_expiry() {
        let cfg = EncoderConfig {
            scale: [-0.00004, 0.00004],
            extrapolate: false,
            update_speeds: true,
        };
        let base = Snapshot {
            at_us: 0,
            raw: [0, 0],
        };
        let check = |raw, at_us| check_gap(cfg, base, Snapshot { at_us, raw }, at_us);
        assert_eq!(check([-425, 435], 90_000), Ok(()));
        for pair in [[100, 200], [-440, 0], [-450, 100], [-1001, 1001], [0, 0]] {
            assert_eq!(check(pair, 105_000), Err(Fault::InvalidMotion));
        }
        assert_eq!(check([-500, 505], GAP_US), Err(Fault::Deadline));
    }

    #[test]
    fn first_ball_gate_replays_six_distinct_single_ball_starts() {
        // First logged 640x360 box and score in each distinct R09 race.
        // Each of these rows had exactly one post-NMS detection.
        let (t, c) = config();
        let sensor = Profile::new(t, c, 360).unwrap().sensor;
        let frame = |[x, y, w, h, score]: [f32; 5]| Image {
            w: 640,
            h: 360,
            begin: 10,
            stamp: 20,
            timing: Default::default(),
            red_us: 0,
            red: None,
            boxes: vec![Detection {
                bbox: crate::detector::Box2d { x, y, w, h },
                score,
                ..Default::default()
            }],
        };
        let starts = [
            [148.1, 186.2, 39.0, 41.6, 0.756],
            [309.0, 188.8, 37.1, 39.1, 0.707],
            [311.2, 190.0, 39.1, 39.0, 0.707],
            [315.0, 188.8, 39.1, 37.8, 0.707],
            [331.9, 190.0, 39.1, 37.7, 0.707],
            [270.3, 191.6, 39.7, 37.1, 0.666],
        ];
        for row in starts {
            let mut images = std::iter::once(frame(row));
            check_start(sensor, || {
                Ok(images.next().expect("redundant second frame"))
            })
            .unwrap();
        }
        for hits in [[false, true], [false, false]] {
            let mut n = 0;
            let result = check_start(sensor, || {
                let mut img = frame(starts[0]);
                if !hits[n] {
                    img.boxes.clear();
                }
                n += 1;
                Ok(img)
            });
            assert_eq!(n, 2);
            assert_eq!(result.is_ok(), hits[1]);
        }
        assert!(check_start(sensor, || Err(io::Error::other("camera offline"))).is_err());
        let mut invalid = starts[0];
        invalid[2] = f32::NAN;
        assert!(check_start(sensor, || Ok(frame(invalid))).is_err());
    }
    #[test]
    fn selected_route_and_tuning() {
        let (t, c) = config();
        preflight(t, c).unwrap();
        let p = Profile::new(t, c, 360).unwrap();
        assert_eq!(p.opt.max_frames, Options::TRACKED_FRAMES);
        let Approach::Guarded(profile) = p.approach else {
            panic!()
        };
        assert_eq!(profile.motion.advance_m, 0.070);
        let r = course().unwrap();
        let mut visited = [false; 10];
        let mut drops = [0; 2];
        for leg in r.legs().iter().filter(|l| !l.via) {
            if leg.kind == Kind::Ball {
                assert!(!visited[leg.id]);
                visited[leg.id] = true;
            } else {
                drops[leg.id] += 1;
            }
        }
        assert!(visited.iter().all(|b| *b));
        if RULE == Rule::Split {
            assert_eq!(drops, [5, 5]);
        }
        assert_eq!(tennis_route::tuning::policy().aim, 0.01052);
    }
    #[test]
    fn ten_receipts_need_real_joints() {
        let (_, mut cfg) = config();
        cfg.arm.servo0_grab = 240.;
        cfg.arm.servo0_lift = 150.;
        cfg.arm.servo1_lift = 95.;
        cfg.arm.id2_angle_open = 140.;
        cfg.arm.id2_angle_close = 40.;
        cfg.arm.grab_close_tolerance_deg = 15.;
        let f = |j, t| feedback(cfg, j, t).unwrap();
        let mut pick = Monitor::start(Kind::Ball, false, false, 600).unwrap();
        assert_eq!(pick.poll(f([150., 95., 40.], 40)), Ok(None));
        assert_eq!(pick.poll(f([160., 95., 80.], 80)), Ok(None));
        assert_eq!(pick.poll(f([150., 95., 80.], 120)), Ok(Some(Receipt::Held)));
        let mut drop = Monitor::start(Kind::Bin, false, false, 600).unwrap();
        assert_eq!(drop.poll(f([150., 95., 140.], 40)), Ok(None));
        assert_eq!(
            drop.poll(f([150., 95., 140.], 80)),
            Ok(Some(Receipt::Opened))
        );
        assert!(angles(cfg, [-1; 3]).is_err());
    }
    #[test]
    fn board_caps_and_signs() {
        let (t, c) = config();
        let mut last = 0;
        for v in 13..=65 {
            let a = request(v, t, c).unwrap();
            assert!(a > 0 && a >= last && a <= t.carry.min(t.far));
            assert_eq!(request(-v, t, c).unwrap(), -a);
            last = a;
        }
        assert!(request(66, t, c).is_err());
        assert_eq!(request(0, t, c), Ok(0));
    }

    #[test]
    fn card_speed_matches_the_command_sent_to_the_esp32() {
        let (t, c) = config();
        let m = c.motor;
        let wire = |v| wheel_pwm(request(v, t, c).unwrap(), m.min_speed, m.speed_scale);
        for level in 13..=65 {
            let expected = ((level * 43 + 32) / 65).max(11);
            assert_eq!((wire(level), wire(-level)), (expected, -expected));
        }
        // Trial 20 reported 63..71 rpm during steady Drive(84,84).
        let p = Profile::new(t, c, 360).unwrap();
        assert!((p.cal.top() - std::f64::consts::PI * 0.062 * 64.5 / 60.).abs() < 1e-9);
    }

    #[test]
    fn guarded_backend_aborts_and_brakes_on_failed_first_command() {
        struct Probe {
            e: EncoderConfig,
            predictive: bool,
            tried: bool,
            stopped: bool,
        }
        impl Backend for Probe {
            fn predictive_vision(&self) -> bool {
                self.predictive
            }
            fn encoder_config(&self) -> Option<EncoderConfig> {
                Some(self.e)
            }
            fn counted_motion(&self) -> bool {
                true
            }
            fn encoders(&mut self) -> Result<Reading> {
                Ok(Reading {
                    previous: Snapshot {
                        at_us: 10_000,
                        raw: [0, 0],
                    },
                    latest: Snapshot {
                        at_us: 20_000,
                        raw: [0, 0],
                    },
                    now_us: 21_000,
                })
            }
            fn wheel_history(&self) -> Result<&[Snapshot]> {
                Ok(&[])
            }
            fn begin(&mut self, stage: u8, via: bool) -> Result<()> {
                assert_eq!((stage, via), (0, false));
                Ok(())
            }
            fn command(&mut self, cmd: Command) -> Result<()> {
                let Command::Pulse { pivot, key, .. } = cmd else {
                    panic!("unexpected first command: {cmd:?}")
                };
                assert_eq!(
                    (pivot, key),
                    if self.predictive {
                        (true, 0)
                    } else {
                        (false, 6100)
                    }
                );
                self.tried = true;
                Err(Fault::Actuator)
            }
            fn capture(&mut self, _: Kind, _: u32) -> Result<Frame> {
                panic!()
            }
            fn action(&mut self, _: Kind, _: f64) -> Result<Receipt> {
                panic!()
            }
            fn stop(&mut self) -> Result<()> {
                self.stopped = true;
                Ok(())
            }
        }
        let (t, c) = config();
        for h in [360, 480] {
            let p = Profile::new(t, c, h).unwrap();
            for predictive in [false, true] {
                let mut probe = Probe {
                    e: p.counts,
                    predictive,
                    tried: false,
                    stopped: false,
                };
                assert_eq!(
                    execute(&mut probe, &course().unwrap(), &p),
                    Err(Fault::Actuator)
                );
                assert!(probe.tried && probe.stopped);
            }
        }
    }

    #[test]
    fn watch_forward_wheels() {
        let (t, c) = config();
        let e = Profile::new(t, c, 360).unwrap().counts;
        let a = Snapshot {
            at_us: 20000,
            raw: [0, 0],
        };
        let check = |raw| forward_progress(e, a, Snapshot { at_us: 500000, raw }, 0.080);
        assert_eq!(check([-1200, 1200]), Ok(()));
        for bad in [[0, 0], [0, 1200], [1200, 1200], [-5000, 5000]] {
            assert_eq!(check(bad), Err(Fault::InvalidMotion));
        }
    }
    #[test]
    fn sensor_coordinates_and_rim() {
        let (t, c) = config();
        for rows in [360, 480] {
            let sensor = Profile::new(t, c, rows).unwrap().sensor;
            let mut frame = Image {
                w: 640,
                h: i32::from(rows),
                begin: 10,
                stamp: 20,
                timing: Default::default(),
                red_us: 0,
                boxes: Vec::new(),
                red: None,
            };
            assert!(observe(sensor, Kind::Ball, &frame)
                .unwrap()
                .0
                .points()
                .is_empty());
            assert!(observe(sensor, Kind::Bin, &frame).unwrap().1.is_none());
            frame.boxes.push(Detection {
                bbox: crate::detector::Box2d {
                    x: 320.,
                    y: f32::from(rows) / 2. + 55.,
                    w: 50.,
                    h: 50.,
                },
                score: 0.9,
                ..Default::default()
            });
            let (balls, _) = observe(sensor, Kind::Ball, &frame).unwrap();
            assert_eq!(balls.points().len(), 1);
            assert!(balls.points()[0].bearing.abs() < 0.002);
            frame.boxes[0].bbox.w = f32::NAN;
            assert!(observe(sensor, Kind::Ball, &frame).is_err());
            frame.red = Some(BucketResult {
                area_ratio: 0.85,
                cx: 322,
                cy: 155,
                x: 32,
                y: 0,
                w: 580,
                h: i32::from(rows),
            });
            let rim = observe(sensor, Kind::Bin, &frame).unwrap().1.unwrap();
            assert_eq!(rim.offset, 2.);
            assert!((rim.area - 0.85).abs() < 1e-6);
        }
    }
}
