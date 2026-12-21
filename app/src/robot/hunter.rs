use super::straight::{Status, Straight};
use super::*;
use crate::bucket::BucketPhase;
use crate::camera::{CameraFrame, PlanarFormat};
use crate::telemetry::{Frame, Summary, Trace};
use crate::tracking::{largest, BallTracker, TrackingMode};
use std::io;

const ERROR_LIMIT: u64 = 5;
pub(crate) const MAX_OBSERVATION_DELAY: Duration = Duration::from_millis(240);

enum ModelInput<'a> {
    Direct(&'a CameraFrame),
    Staged(&'a [u8]),
}

pub fn run_bucket_scan(
    mut camera: UsbCamera,
    frames: u64,
    trace: std::path::PathBuf,
) -> io::Result<()> {
    let options = RobotConfig {
        bucket_scan: true,
        frames: Some(frames),
        trace: Some(trace),
        time_limit: Some(Duration::from_secs(420)),
        ..Default::default()
    };
    let summary = deadline::with_limit(options.time_limit, || {
        run_loop(
            (0, 0),
            ModelInputFormat::Yuv420Planar,
            None,
            options,
            |frame| camera.get_frame_into(frame),
            |_, _, _, _| unreachable!("bucket scan does not use a model"),
        )
    })?;
    check_result(&summary, false)
}

/// None means vision-only. No serial device, pinmux, grab or motion calls.
pub fn run_tennis_hunter(
    mut camera: UsbCamera,
    mut model: YoloModel,
    actuators: Option<(Motor, Arm)>,
    config: RobotConfig,
) -> io::Result<()> {
    let format = model.input_format();
    let inference = config.inference;
    let single_ball = config.single_ball;
    let measuring = config.brake_test.is_some();
    let summary = deadline::with_limit(config.time_limit, || {
        run_loop(
            model.input_dimensions(),
            format,
            actuators,
            config,
            |frame| camera.get_frame_into(frame),
            |input, w, h, timing| {
                match input {
                    ModelInput::Direct(frame) => model.infer_timed(frame, inference, Some(timing)),
                    ModelInput::Staged(data) if format == ModelInputFormat::RgbPlanar => {
                        model.infer_rgb_planar_timed(data, w, h, inference, Some(timing))
                    }
                    ModelInput::Staged(data) => {
                        model.infer_yuv420_timed(data, w, h, inference, Some(timing))
                    }
                }
                .map_err(io::Error::other)
            },
        )
    })?;
    if measuring && summary.reason != "brake_measured" {
        return Err(io::Error::other(format!(
            "brake test ended: {}",
            summary.reason
        )));
    }
    check_result(&summary, single_ball)
}

/// Only the chassis UART is opened in this mode. There is no arm endpoint.
pub fn run_brake_test(
    camera: UsbCamera,
    model: YoloModel,
    motor: Motor,
    options: RobotConfig,
) -> io::Result<()> {
    if options.brake_test.is_none() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "missing brake test",
        ));
    }
    run_tennis_hunter(camera, model, Some((motor, Arm::mock())), options)
}

fn check_result(summary: &Summary, single_ball: bool) -> io::Result<()> {
    if summary.ok == 0
        || matches!(
            summary.reason,
            "errors" | "actuator_fault" | "timeout" | "deposit_unverified"
        )
        || (single_ball && summary.reason != "deposit_cycle")
    {
        return Err(io::Error::other(format!("hunt ended: {}", summary.reason)));
    }
    Ok(())
}

impl RobotState {
    fn phase_name(&self) -> &'static str {
        match self.bucket.phase() {
            BucketPhase::Find => "bucket_find",
            BucketPhase::Approaching => "bucket_approach",
            BucketPhase::Braking { .. } => "bucket_brake",
            BucketPhase::DepositRelease { .. } => "bucket_release",
            BucketPhase::DepositHome { .. } => "bucket_home",
            BucketPhase::Backoff { .. } => "bucket_reverse",
            BucketPhase::Idle => match self.grab_phase {
                GrabPhase::Idle => "chase",
                GrabPhase::Backoff => "backoff",
                GrabPhase::BackoffSettle { .. } => "settle",
                GrabPhase::Turn => "grab",
                _ => "return",
            },
        }
    }

    pub(super) fn invalidate_observation(&mut self) {
        self.gate.reset();
        self.preview.reset();
        self.steer_phase = SteerPhase::Straight;
        self.miss_count = 0;
        self.ball_clipped = false;
        // Never resume a pending blind maneuver using pre-error evidence.
        if matches!(
            self.grab_phase,
            GrabPhase::Turn | GrabPhase::Backoff | GrabPhase::BackoffSettle { .. }
        ) {
            self.grab_phase = GrabPhase::Idle;
            self.status = RobotStatus::ChaseTennis;
        }
        self.bucket.invalidate_observation();
    }
}

fn run_loop(
    dst: (i32, i32),
    format: ModelInputFormat,
    mut actuators: Option<(Motor, Arm)>,
    options: RobotConfig,
    mut capture: impl FnMut(&mut CameraFrame) -> io::Result<()>,
    mut infer: impl FnMut(ModelInput<'_>, i32, i32, &mut InferTiming) -> io::Result<Vec<Detection>>,
) -> io::Result<Summary> {
    let vision_only = actuators.is_none();
    if let Some(plan) = options.brake_test {
        plan.validate(&config::get())
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
        if !options.wheel_status
            || options.single_ball
            || options.require_grip
            || options.tracking == TrackingMode::Kalman
            || options.inference.classes_num != 1
            || options
                .time_limit
                .is_none_or(|d| d > Duration::from_secs(15))
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid straight test options",
            ));
        }
    }
    if options.frames == Some(0)
        || !options
            .circle
            .valid(options.trace.is_some(), options.inference.classes_num)
        || options.brake_lead_ms > 180
        || (options.brake_lead_ms != 0 && options.tracking != TrackingMode::Kalman)
        || (vision_only && (options.single_ball || options.require_grip || options.wheel_status))
        || (options.wheel_status
            && (options.trace.is_none()
                || !actuators.as_ref().is_some_and(|(m, _)| m.supervised_ack())))
        || (options.bucket_scan
            && (!vision_only
                || options.circle != CircleMode::Off
                || options.tracking != TrackingMode::Off
                || options.trace.is_none()))
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "invalid hunt options",
        ));
    }
    let mut input = if options.bucket_scan || options.direct_input {
        None
    } else {
        Some(vec![
            0;
            format
                .buffer_len(dst.0, dst.1)
                .map_err(io::Error::other)?
        ])
    };
    let mut image = CameraFrame::default();
    let mut robot = RobotState::default();
    let mut tracker = BallTracker::default();
    let mut circles = Vec::new();
    let mut prev_offset = None;
    let mut previous_seen = None;
    let mut last_wheel_read = None;
    let mut straight = Straight::default();
    let mut test_status = Status::Running;
    let mut trace = options
        .trace
        .as_deref()
        .map(|path| Trace::create(path, &options, vision_only))
        .transpose()?;
    let mut stats = Summary {
        reason: "signal",
        ..Default::default()
    };
    let mut errors = 0;
    if let Some((motor, arm)) = &mut actuators {
        if options.require_grip {
            arm.require_grip();
        }
        motor.standby();
        if options.brake_test.is_none() && !stop_requested() && !motor.faulted() {
            arm.grab_pos();
        }
    }
    let start = Instant::now();
    let us = || start.elapsed().as_micros() as u64;
    while !stop_requested() {
        if actuators
            .as_ref()
            .is_some_and(|(m, a)| m.faulted() || a.faulted())
        {
            stats.reason = "actuator_fault";
            break;
        }
        stats.attempts += 1;
        let mut f = Frame {
            id: stats.attempts,
            start_us: us(),
            status: "ok",
            phase: if options.bucket_scan {
                "bucket_scan"
            } else if vision_only {
                "vision"
            } else {
                robot.phase_name()
            },
            ..Default::default()
        };
        let mut deposited = false;
        let mut unverified = false;
        let mut boxes = Vec::new();
        circles.clear();
        let result = capture(&mut image);
        f.observed_us = us();
        let stamp = Duration::from_micros(f.observed_us);
        if let Err(err) = result {
            f.status = "capture_error";
            eprintln!("[camera] {err}");
        } else {
            f.width = i32::from(image.width);
            f.height = i32::from(image.height);
            if robot.bucket.is_active() || options.bucket_scan {
                // Include bucket detection in observation latency, just like YOLO.
                let read_start = Instant::now();
                let frame = bucket::FrameView {
                    pixels: &image.pixels,
                    width: f.width,
                    height: f.height,
                    planar: PlanarFormat::I422,
                };
                f.bucket = if options.bucket_scan {
                    bucket::detect_bucket(
                        frame.pixels,
                        frame.width,
                        frame.height,
                        frame.planar,
                        config::get().bucket.min_area_fullres,
                    )
                } else {
                    robot.bucket.observe(frame)
                };
                f.bucket_us = read_start.elapsed().as_micros() as u64;
            } else {
                let result = if let Some(buffer) = input.as_deref_mut() {
                    let pre = Instant::now();
                    let r = crate::tpu::preprocess_frame(&image, buffer, format, dst);
                    f.pre_us = pre.elapsed().as_micros() as u64;
                    r.map(|()| ModelInput::Staged(&*buffer))
                } else {
                    Ok(ModelInput::Direct(&image))
                };
                match result {
                    Err(err) => {
                        f.status = "pre_error";
                        eprintln!("[pre] {err}");
                    }
                    Ok(data) => {
                        let mut timing = InferTiming::default();
                        match infer(data, f.width, f.height, &mut timing) {
                            Ok(detections) => {
                                boxes = detections;
                                if options.direct_input {
                                    f.pre_us = timing.preprocess_us.max(0) as u64;
                                } else {
                                    f.copy_us = timing.preprocess_us.max(0) as u64;
                                }
                                f.fwd_us = timing.forward_us.max(0) as u64;
                                f.post_us = timing.postprocess_us.max(0) as u64;
                            }
                            Err(err) => {
                                f.status = "infer_error";
                                eprintln!("[tpu] {err}");
                            }
                        }
                    }
                }
            }
        }

        if options.circle != CircleMode::Off && !boxes.is_empty() {
            let fit = Instant::now();
            options.circle.apply(&image, &mut boxes, &mut circles);
            f.circle_us = fit.elapsed().as_micros() as u64;
        }
        f.control_at_us = us();
        let delay = Duration::from_micros(f.control_at_us - f.observed_us);
        if stop_requested() {
            f.status = "interrupted";
        } else if actuators
            .as_ref()
            .is_some_and(|(m, a)| m.faulted() || a.faulted())
        {
            f.status = "actuator_error";
        } else if !vision_only && f.status == "ok" && delay > MAX_OBSERVATION_DELAY {
            f.status = "stale";
        }
        if f.status != "ok" {
            if options.brake_test.is_some() {
                test_status = Status::Abort("invalid frame");
            }
            if let Some((motor, _)) = &mut actuators {
                motor.brake();
            }
            robot.invalidate_observation();
            tracker.reset();
            prev_offset = None;
            previous_seen = None;
        } else if robot.bucket.is_active() || options.bucket_scan {
            if let Some((motor, arm)) = &mut actuators {
                let outcome = robot.bucket.advance(
                    f.bucket,
                    f.width,
                    motor,
                    arm,
                    start + Duration::from_micros(f.control_at_us),
                );
                unverified = outcome == BucketOutcome::Unverified;
                if outcome == BucketOutcome::Finished
                    || (options.single_ball
                        && matches!(robot.bucket.phase(), BucketPhase::Backoff { .. }))
                {
                    robot = RobotState::default();
                    deposited = true;
                }
            }
            prev_offset = None;
            previous_seen = None;
            tracker.reset();
        } else {
            // A single slow frame must not fulfill the entire stationary dwell.
            if previous_seen.is_some_and(|last| stamp.saturating_sub(last) > MAX_OBSERVATION_DELAY)
                && !matches!(robot.grab_phase, GrabPhase::BackoffSettle { .. })
            {
                robot.invalidate_observation();
                prev_offset = None;
                tracker.reset();
            }
            previous_seen = Some(stamp);
            f.boxes = &boxes;
            f.circles = &circles;
            f.raw = largest(&boxes, f.width, f.height);
            if options.tracking != TrackingMode::Off {
                f.estimate = tracker.observe(stamp, f.width, f.height, &boxes);
            }
            let active = options.tracking == TrackingMode::Kalman;
            f.selected = if active {
                f.estimate.map(|e| e.index)
            } else {
                f.raw
            };
            if let Some((motor, arm)) = &mut actuators {
                let observation = Observation {
                    detection: f.selected.map(|i| &boxes[i]),
                    estimate: if active { f.estimate } else { None },
                    width: f.width,
                    height: f.height,
                    delay,
                    decision_at: Instant::now(),
                    brake_lead: Duration::from_millis(options.brake_lead_ms),
                };
                if let Some(plan) = options.brake_test {
                    test_status = straight.step(
                        plan,
                        start + Duration::from_micros(f.control_at_us),
                        f.width,
                        f.height,
                        &boxes,
                        motor,
                    );
                } else {
                    prev_offset =
                        handle_detections(observation, prev_offset, &mut robot, motor, arm);
                }
                if matches!(f.phase, "backoff" | "grab" | "return") {
                    // A pulse/arm sequence is an unobserved change of pose.
                    tracker.reset();
                    prev_offset = None;
                }
            }
        }
        if let Some((motor, arm)) = &mut actuators {
            f.grip = arm.take_grip();
            if options.wheel_status
                && f.status == "ok"
                && !arm.faulted()
                && last_wheel_read.is_none_or(|last: u64| us().saturating_sub(last) >= 100_000)
            {
                let begin = us();
                if let Some(s) = motor.sample_wheels() {
                    let end = us();
                    last_wheel_read = Some(end);
                    f.wheels = Some((begin, end, s));
                    if options.brake_test.is_some() && test_status == Status::Running {
                        test_status = straight.wheels(start + Duration::from_micros(end), s.rpm);
                        if matches!(test_status, Status::Abort(_)) {
                            motor.brake();
                        }
                    }
                }
            }
            if motor.faulted() || arm.faulted() {
                motor.brake();
                f.status = "actuator_error";
            } else if stop_requested() {
                motor.brake();
                f.status = "interrupted";
            }
            f.motion = Some(motor.motion());
        }
        f.end_us = us();
        if f.status == "ok" {
            errors = 0;
            stats.ok += 1;
        } else {
            errors += 1;
        }
        if let Some(out) = &mut trace {
            if let Err(e) = out.frame(&f) {
                if let Some((m, _)) = &mut actuators {
                    m.brake();
                }
                return Err(e);
            }
        }
        stats.elapsed_us = us();
        if f.id.is_multiple_of(30) || servo_log() {
            eprintln!("[time] frame={} phase={} capture={} pre={} copy={} fwd={} post={} control={} us wall_fps={:.2}",
                f.id, f.phase, f.observed_us - f.start_us, f.pre_us, f.copy_us, f.fwd_us,
                f.post_us, f.end_us - f.control_at_us, stats.fps());
        }
        if f.status == "actuator_error" {
            stats.reason = "actuator_fault";
            break;
        }
        if stop_requested() {
            break;
        }
        if errors >= ERROR_LIMIT {
            stats.reason = "errors";
            break;
        }
        match test_status {
            Status::Done => {
                stats.reason = "brake_measured";
                break;
            }
            Status::Abort(reason) => {
                eprintln!("[brake-test] {reason}");
                stats.reason = "brake_aborted";
                break;
            }
            Status::Running => {}
        }
        if unverified {
            stats.reason = "deposit_unverified";
            break;
        }
        if deposited && options.single_ball {
            stats.reason = "deposit_cycle";
            break;
        }
        if options.frames.is_some_and(|n| stats.attempts >= n) {
            stats.reason = "limit";
            break;
        }
        if errors != 0 && !stop_requested() {
            thread::sleep(Duration::from_millis(100));
        }
    }
    if stats.reason == "signal" && deadline::expired() {
        stats.reason = "timeout";
    }
    if let Some((motor, _)) = &mut actuators {
        motor.brake();
        motor.standby();
        if motor.faulted() {
            stats.reason = "actuator_fault";
        }
    }
    if let Some(out) = &mut trace {
        out.flush()?;
    }
    stats.elapsed_us = us();
    if let Some(out) = &mut trace {
        out.finish(&stats)?;
    }
    eprintln!(
        "[summary] attempts={} ok={} elapsed_us={} wall_fps={:.3} reason={}",
        stats.attempts,
        stats.ok,
        stats.elapsed_us,
        stats.fps(),
        stats.reason
    );
    Ok(stats)
}

#[cfg(test)]
mod tests;
