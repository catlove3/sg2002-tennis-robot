use super::*;
use crate::detector::Box2d;
use crate::motor::Motion;
use std::path::PathBuf;

fn path(test: &str) -> PathBuf {
    std::env::temp_dir().join(format!("akars-{}-{test}.csv", std::process::id()))
}

fn read(path: PathBuf) -> String {
    let text = std::fs::read_to_string(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    text
}

fn image(frame: &mut CameraFrame) -> io::Result<()> {
    frame.width = 640;
    frame.height = 480;
    frame.pixels.resize(640 * 480 * 2, 128);
    Ok(())
}

fn ball(x: f32, side: f32) -> Detection {
    Detection {
        bbox: Box2d {
            x,
            y: 240.0,
            w: side,
            h: side,
        },
        score: 0.95,
        ..Default::default()
    }
}

fn simulate(
    test: &str,
    mode: TrackingMode,
    actuate: bool,
    count: u64,
    capture: impl FnMut(&mut CameraFrame) -> io::Result<()>,
    mut infer: impl FnMut() -> io::Result<Vec<Detection>>,
) -> (Summary, String) {
    let trace = path(test);
    let stats = run_loop(
        (640, 480),
        ModelInputFormat::Yuv420Planar,
        actuate.then(|| (Motor::mock(), Arm::mock())),
        RobotConfig {
            tracking: mode,
            frames: Some(count),
            trace: Some(trace.clone()),
            single_ball: actuate,
            ..Default::default()
        },
        capture,
        |_, _, _, _| infer(),
    )
    .unwrap();
    (stats, read(trace))
}

#[test]
fn direct_frame_accounting_skips_staging_and_separates_forward_time() {
    let dest = path("direct");
    let summary = run_loop(
        (640, 480),
        ModelInputFormat::Yuv420Planar,
        None,
        RobotConfig {
            frames: Some(1),
            direct_input: true,
            trace: Some(dest.clone()),
            ..Default::default()
        },
        image,
        |data, w, h, timing| {
            let ModelInput::Direct(frame) = data else {
                panic!("unnecessary copy")
            };
            assert_eq!((w, h, frame.pixels.len()), (640, 480, 614400));
            thread::sleep(Duration::from_millis(1));
            timing.preprocess_us = 150;
            timing.forward_us = 300;
            timing.postprocess_us = 55;
            Ok(vec![])
        },
    )
    .unwrap();
    assert_eq!(summary.ok, 1);
    let text = read(dest);
    assert!(text.lines().next().unwrap().contains("direct_input=true"));
    let fields: Vec<_> = text.lines().nth(2).unwrap().split(',').collect();
    assert_eq!(&fields[10..14], &["150", "0", "300", "55"]);
}

#[test]
fn shadow_cannot_change_selection_and_vision_cannot_drive() {
    for mode in [
        TrackingMode::Off,
        TrackingMode::Shadow,
        TrackingMode::Kalman,
    ] {
        let mut n = 0;
        let (stats, trace) = simulate("shadow", mode, false, 2, image, || {
            n += 1;
            let mut boxes = vec![ball(245.0, 45.0)];
            if n > 1 {
                boxes.push(ball(520.0, 190.0));
            }
            Ok(boxes)
        });
        assert_eq!(stats.attempts, 2);
        assert_eq!(stats.reason, "limit");
        let row: Vec<_> = trace.lines().nth(3).unwrap().split(',').collect();
        assert_eq!(row[1], "vision");
        assert_eq!(row[15], "1");
        assert_eq!(
            row[16],
            if mode == TrackingMode::Kalman {
                "0"
            } else {
                "1"
            }
        );
        assert_eq!(row[17], if mode == TrackingMode::Off { "-1" } else { "0" });
        assert_eq!(row[24], "none");
    }
}

#[test]
fn no_action_on_first_seed_or_outlier_and_no_old_velocity_after_error() {
    let mut n = 0;
    let (s, text) = simulate("errors", TrackingMode::Kalman, true, 6, image, || {
        n += 1;
        match n {
            3 => Err(io::Error::other("injected failure")),
            5 => Ok(vec![ball(540.0, 130.0)]),
            6 => Ok(vec![]),
            _ => Ok(vec![ball(320.0, 80.0)]),
        }
    });
    assert_eq!((s.attempts, s.ok), (6, 5));
    assert!(s.elapsed_us >= 100_000);
    let rows: Vec<_> = text
        .lines()
        .skip(2)
        .take(6)
        .map(|r| r.split(',').collect::<Vec<_>>())
        .collect();
    assert_eq!(rows[2][2], "infer_error");
    for i in [0, 2, 3, 4, 5] {
        assert_eq!(rows[i][24], "brake");
    }
    assert_eq!(rows[1][24], "drive");
    assert_eq!(rows[3][22], "1");
    assert_eq!(rows[4][16], "-1");
}

#[test]
fn broken_camera_or_buffer_cannot_make_an_infinite_smoke_test() {
    let mut n = 0;
    let (s, text) = simulate(
        "camera",
        TrackingMode::Off,
        true,
        100,
        |frame| {
            n += 1;
            if n == 1 {
                image(frame)?;
                frame.pixels.truncate(1);
                return Ok(());
            }
            Err(io::Error::other("disconnected"))
        },
        || panic!("must not infer a partial frame"),
    );
    assert_eq!((s.attempts, s.ok, s.reason), (ERROR_LIMIT, 0, "errors"));
    assert!(text.contains(",pre_error,"));
    assert_eq!(text.matches(",capture_error,").count(), 4);
    assert_eq!(text.matches(",brake,").count(), 5);
}

#[test]
fn timeout_during_inference_brakes_and_marks_incomplete_task() {
    let (summary, csv) = deadline::with_limit(Some(Duration::from_millis(100)), || {
        Ok(simulate(
            "timeout",
            TrackingMode::Off,
            true,
            10,
            image,
            || {
                thread::sleep(Duration::from_millis(120));
                Ok(vec![ball(320.0, 85.0)])
            },
        ))
    })
    .unwrap();
    assert_eq!(summary.reason, "timeout");
    assert_eq!(summary.attempts, 1);
    assert!(csv.contains(",interrupted,"));
    assert!(csv.contains(",brake,"));
    assert!(!stop_requested());
    let incomplete = Summary {
        ok: 15,
        attempts: 15,
        reason: "limit",
        ..Default::default()
    };
    assert!(check_result(&incomplete, true).is_err());
    assert!(check_result(&incomplete, false).is_ok());
}

#[test]
fn late_inference_cannot_trigger_a_drive() {
    let (s, text) = simulate("stale", TrackingMode::Off, true, 1, image, || {
        thread::sleep(MAX_OBSERVATION_DELAY + Duration::from_millis(10));
        Ok(vec![ball(320.0, 80.0)])
    });
    assert_eq!(s.ok, 0);
    assert!(text.contains(",stale,"));
    assert!(text.contains(",brake,"));
}

#[test]
fn missing_or_off_axis_frame_cancels_pending_grab() {
    for phase in [
        GrabPhase::Turn,
        GrabPhase::Backoff,
        GrabPhase::BackoffSettle {
            until: Instant::now(),
        },
    ] {
        let mut robot = RobotState {
            grab_phase: phase,
            ..Default::default()
        };
        robot.gate.ema = 0.47;
        let mut motor = Motor::mock();
        let obs = Observation {
            detection: None,
            estimate: None,
            width: 640,
            height: 480,
            delay: Duration::ZERO,
            decision_at: Instant::now(),
            brake_lead: Duration::ZERO,
        };
        handle_detections(obs, None, &mut robot, &mut motor, &mut Arm::mock());
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));
        assert_eq!(motor.motion(), Motion::Brake);
        assert_eq!(robot.gate.ema, 0.0);
        robot.grab_phase = GrabPhase::Turn;
        let b = ball(440.0, 370.0);
        handle_detections(
            Observation {
                detection: Some(&b),
                ..obs
            },
            None,
            &mut robot,
            &mut motor,
            &mut Arm::mock(),
        );
        assert!(matches!(robot.grab_phase, GrabPhase::Idle));
        assert!(!robot.bucket.is_active());
    }
}

#[test]
fn steering_covers_the_gap_between_the_grasp_margin_and_lane_threshold() {
    let mut r = RobotState::default();
    r.gate.engaged = true;
    r.gate.ema = 0.25;
    assert_eq!(proximity_center_margin(640, 0.25), 75);
    advance_steer_phase(&mut r, 76, None, 640, 0.25, Instant::now());
    assert!(matches!(
        r.steer_phase,
        SteerPhase::Correcting { dir: 1, .. }
    ));
}

#[test]
fn single_ball_runs_the_deposit_cycle_once_without_driving_back() {
    // Exercise the real motion state machines (including dwell, sleeps, and
    // claw readback Unknown). Synthetic boxes and blue I422; UARTs are mocks.
    let (stats, text) = simulate(
        "deposit",
        TrackingMode::Kalman,
        true,
        200,
        |frame| {
            thread::sleep(Duration::from_millis(35));
            image(frame)?;
            frame.pixels[..307200].fill(105);
            frame.pixels[307200..460800].fill(220);
            frame.pixels[460800..].fill(85);
            Ok(())
        },
        || Ok(vec![ball(320.0, 380.0)]),
    );
    assert_eq!(stats.reason, "deposit_cycle");
    assert_eq!(stats.attempts, stats.ok);
    assert_eq!(text.matches(",grab,").count(), 1);
    for phase in [
        "bucket_find",
        "bucket_approach",
        "bucket_brake",
        "bucket_release",
        "bucket_home",
    ] {
        assert!(text.contains(phase), "missing {phase}");
    }
    assert!(!text.contains("bucket_reverse"));
    assert!(stats.elapsed_us >= 4_000_000);
    assert!(text
        .lines()
        .last()
        .unwrap()
        .ends_with("reason=deposit_cycle"));
    // Optional cross-language integration fixture. Refuse to overwrite data.
    if let Some(dest) = std::env::var_os("AKARS_TEST_TRACE") {
        use std::io::Write;
        let text = text.replacen("version=3,", "version=3,fixture=mock_defaults,", 1);
        std::fs::File::create_new(dest)
            .unwrap()
            .write_all(text.as_bytes())
            .unwrap();
    }
}

#[test]
fn circle_profile_records_raw_geometry_without_steering_and_scaled_mode_is_auditable() {
    for (name, mode) in [
        ("circle", CircleMode::Profile),
        ("adjusted", CircleMode::Scale(1.04)),
    ] {
        let trace = path(name);
        let stats = run_loop(
            (640, 480),
            ModelInputFormat::Yuv420Planar,
            None,
            RobotConfig {
                frames: Some(3),
                circle: mode,
                trace: Some(trace.clone()),
                ..Default::default()
            },
            |frame| {
                image(frame)?;
                for y in 0..480_i32 {
                    for x in (0..640_i32).step_by(2) {
                        if (x - 320).pow(2) + (y - 240).pow(2) < 140 * 140 {
                            let i = (y * 320 + x / 2) as usize;
                            frame.pixels[307200 + i] = 58;
                            frame.pixels[460800 + i] = 132;
                        }
                    }
                }
                Ok(())
            },
            |_, _, _, _| Ok(vec![ball(320., 280.)]),
        )
        .unwrap();
        assert_eq!(stats.ok, 3);
        let text = read(trace);
        assert!(text.starts_with("#akars,version=2,"));
        let row: Vec<_> = text.lines().nth(2).unwrap().split(',').collect();
        assert_eq!(row.len(), 30);
        assert_eq!(row[24], "none");
        assert!(row[29].starts_with("0:280:280:"));
        if mode == CircleMode::Profile {
            assert!(row[29].ends_with(":0"));
            assert!(row[27].starts_with("320:240:280:280:"));
        } else {
            assert!(row[29].ends_with(":1"));
            assert!(!row[27].starts_with("320:240:280:280:"));
        }
        if let Some(dir) = std::env::var_os("AKARS_TEST_CIRCLE_DIR") {
            use std::io::Write;
            let p = PathBuf::from(dir).join(format!("{name}.csv"));
            let fixture = text.replacen("version=2,", "version=2,fixture=mock_defaults,", 1);
            std::fs::File::create_new(p)
                .unwrap()
                .write_all(fixture.as_bytes())
                .unwrap();
        }
    }
}
