use super::*;

fn settings() -> Tune {
    Tune::parse(include_str!("../../../params.toml")).unwrap()
}

fn rig() -> Plan {
    let t = settings();
    let mut cfg = Config::default();
    cfg.motor.speed_scale = 50;
    cfg.motor.min_speed = 22;
    cfg.chassis.chase_mid_area = 0.12;
    cfg.chassis.chase_far_area = 0.03;
    cfg.chassis.turn_inplace_area = 0.2;
    cfg.chassis.turn_reverse = false;
    cfg.chassis.backward_speed = 35;
    Plan::new(t, t.apply(cfg))
}
fn ball(x: f32, area: f32, score: f32) -> Detection {
    let d = (area * 640. * 360.).sqrt();
    Detection {
        bbox: crate::detector::Box2d {
            x,
            y: 180.,
            w: d,
            h: d,
        },
        score,
        ..Default::default()
    }
}
fn red(x: i32, area: f32) -> BucketResult {
    let w = (area.sqrt() * 640.).round() as i32;
    let h = (area.sqrt() * 360.).round() as i32;
    BucketResult {
        cx: x,
        cy: 180,
        x: x - w / 2,
        y: 180 - h / 2,
        w,
        h,
        area_ratio: area,
    }
}
fn frame(ms: u64, balls: &[Detection], red: Option<BucketResult>, car: Travel) -> View<'_> {
    View {
        stamp: ms * 1000,
        now: ms * 1000 + 35_000,
        w: 640,
        h: 360,
        balls,
        red,
        car,
    }
}
#[test]
fn wheels_are_signed_and_rest_does_not_integrate_a_stale_sample() {
    let mut od = Odom::new(settings(), 4680);
    for i in 0..=20 {
        od.sample(1 + i * 50_000, [60, 60]).unwrap();
    }
    assert!((od.now.pose.p.x - 0.19478).abs() < 0.001);
    od.rest();
    od.sample(5_000_000, [-60, 60]).unwrap();
    od.sample(5_100_000, [-60, 60]).unwrap();
    assert!((od.now.pose.yaw - 0.2226).abs() < 0.002);
    assert!((od.now.pose.p.x - 0.19478).abs() < 0.001);
    od.sample(5_200_000, [260, 0]).unwrap();
    assert_eq!(od.now.rpm, [260, 0]);
}
#[test]
fn calibrated_grid_area_is_in_camera_coordinates() {
    let mut mask = vec![0; 320 * 360];
    for y in 100..200 {
        mask[320 * y + 100..320 * y + 200].fill(1);
    }
    let mut regions = Vec::new();
    let b = bucket::red_components(&mask, 640, 360, 1000, &mut regions).unwrap();
    assert_eq!(regions, [b]);
    assert_eq!((b.cx, b.cy, b.w, b.h), (300, 150, 200, 100));
    assert!((b.area_ratio - 20_000. / 230_400.).abs() < 1e-6);
}

#[test]
fn return_grid_matches_inspection_in_both_camera_modes() {
    for h in [360, 480] {
        let n = 640 * h;
        let frame: Vec<u8> = (0..2 * n).map(|i| ((i * 397 + 13) % 251) as u8).collect();
        let mut actual = vec![42; n / 2];
        let mut expected = vec![1; n / 2];
        let mut input = vec![0; 512 * 384 * 3 / 2];
        crate::b08::prepare(
            &frame,
            (640, h),
            &mut input,
            (512, 384),
            Some(&mut expected),
        )
        .unwrap();
        bucket::scan_red(&frame, &mut actual, 640, h as i32).unwrap();
        assert!(actual == expected);
        assert!(bucket::scan_red(&frame[1..], &mut actual, 640, h as i32).is_err());
    }
}

#[test]
fn board_profile_accepts_legacy_keys_and_independent_speeds() {
    let current = include_str!("../../../params.toml");
    let older = format!("{current}\nconfirm_ms=120\nbackoff_ms=100\nbrake_ms=260\n");
    assert_eq!(Tune::parse(&older).unwrap().model, 7);
    let t = Tune::parse(&current.replace("mid = 32", "mid = 100")).unwrap();
    let mut cfg = Config::default();
    cfg.motor.speed_scale = 100;
    cfg.arm.grab_verify = false;
    cfg.bucket.verify_deposit = false;
    cfg.bucket.confirm_frames = 1;
    assert_eq!(t.apply(cfg).motor.speed_scale, 100);
    assert_eq!(t.mid, 100);
    assert!(Tune::parse(&current.replace("model = 7", "model = 5")).is_err());
    assert!(Tune::parse(&current.replace("wheel_mm = 62", "wheel_mm = 0")).is_err());
}

#[test]
fn requested_units_map_to_pwm_not_rpm() {
    assert_eq!(wheel_pwm(48, 22, 50), 29);
    assert_eq!(wheel_pwm(32, 22, 50), 23);
    assert_eq!(wheel_pwm(42, 22, 50), 27);
    assert_eq!(wheel_pwm(100, 22, 50), 50);
    assert_eq!(wheel_pwm(150, 22, 50), 50);
}

#[test]
fn first_observation_starts_and_steers_from_any_horizontal_position() {
    let car = Travel::default();
    for x in [75., 132., 167., 320., 558.] {
        let mut p = rig();
        let a = p.step(frame(10, &[ball(x, 0.008, 0.9)], None, car));
        let Action::Drive(l, r) = a else {
            panic!("{x} {a:?}")
        };
        assert_eq!(l.cmp(&r), (x as i32).cmp(&320));
    }
}

#[test]
fn tracking_uses_one_current_box_and_reseeds_on_a_jump() {
    let mut p = rig();
    let car = Travel::default();
    let start = [ball(320., 0.008, 0.91), ball(425., 0.035, 0.56)];
    assert_eq!(p.step(frame(10, &start, None, car)), Action::Drive(48, 48));
    assert_eq!(p.estimate.unwrap().index, 0);
    p.step(frame(60, &start, None, car));
    assert_eq!(p.estimate.unwrap().hits, 2);
    assert_eq!(
        p.step(frame(110, &[ball(320., 0.32, 0.92)], None, car)),
        Action::Pick
    );
    assert_eq!(p.step(frame(160, &[], None, car)), Action::Drive(-35, 35));
    assert!(p.estimate.is_none());
}

#[test]
fn search_turns_toward_the_last_ball_and_reacquires_on_first_frame() {
    let car = Travel::default();
    let mut p = rig();
    assert_eq!(p.step(frame(0, &[], None, car)), Action::Drive(-35, 35));
    for (i, x, side) in [(1, 520., 1), (2, 110., -1)] {
        let ms = i * 500;
        p.step(frame(ms, &[ball(x, 0.012, 0.9)], None, car));
        for offset in [50, 100, 150] {
            assert_eq!(
                p.step(frame(ms + offset, &[], None, car)),
                Action::Drive(side * 35, -side * 35)
            );
            assert!(p.estimate.is_none());
        }
        let seen = [ball(320., 0.008, 0.9)];
        assert_eq!(
            p.step(frame(ms + 200, &seen, None, car)),
            Action::Drive(48, 48)
        );
        assert_eq!(p.estimate.unwrap().hits, 1);
    }
}

#[test]
fn repeated_overshoots_reverse_until_the_first_usable_box_then_pick() {
    let mut p = rig();
    let mut car = Travel::default();
    let mut clipped = ball(320., 0.31, 0.92);
    clipped.bbox.y = 360. - clipped.bbox.h * 0.5;
    let too_large = ball(320., 0.48, 0.92);
    let reachable = ball(320., 0.32, 0.92);
    for i in 0..4 {
        let ms = i * 200;
        assert_eq!(
            p.step(frame(ms, &[too_large], None, car)),
            Action::Drive(-35, -35)
        );
        car.rpm = [-19, -18];
        assert_eq!(
            p.step(frame(ms + 50, &[clipped], None, car)),
            Action::Drive(-35, -35)
        );
        assert_eq!(
            p.step(frame(ms + 100, &[reachable], None, car)),
            Action::Brake
        );
        car.rpm = [0, 0];
        assert_eq!(
            p.step(frame(ms + 150, &[reachable], None, car)),
            Action::Pick
        );
    }
}

#[test]
fn reverse_uses_only_live_measurements_and_resumes_if_it_went_too_far() {
    let mut p = rig();
    let car = Travel::default();
    let clipped = [ball(320., 0.49, 0.95)];
    assert_eq!(
        p.step(frame(1, &clipped, None, car)),
        Action::Drive(-35, -35)
    );
    assert_eq!(p.step(frame(51, &[], None, car)), Action::Drive(-35, 35));
    assert_eq!(
        p.step(frame(101, &clipped, None, car)),
        Action::Drive(-35, -35)
    );
    assert_eq!(
        p.step(frame(151, &[ball(320., 0.23, 0.9)], None, car)),
        Action::Drive(32, 32)
    );
}

#[test]
fn prediction_can_brake_but_only_current_area_can_trigger_pick() {
    let mut p = rig();
    let mut car = Travel::default();
    p.step(frame(10, &[ball(320., 0.0064, 0.9)], None, car));
    car.rpm = [24, 24];
    car.speed = 0.08;
    let approaching = [ball(320., 0.28, 0.9)];
    assert_eq!(p.step(frame(700, &approaching, None, car)), Action::Brake);
    assert!(p.preview >= 0.285);
    car.rpm = [0, 0];
    assert_eq!(
        p.step(frame(750, &approaching, None, car)),
        Action::Drive(32, 32)
    );
}

#[test]
fn no_route_budget_frame_deadline_or_wheel_mismatch_abort() {
    let mut p = rig();
    let mut car = Travel::default();
    car.pose.p.x = 8.0;
    let targets = [ball(320., 0.008, 0.91)];
    for i in 1..=40 {
        car.rpm = if i < 20 { [0, 0] } else { [-5, 30] };
        let mut v = frame(i * 550, &targets, None, car);
        v.now += 230000;
        assert_eq!(p.step(v), Action::Drive(48, 48));
    }
    p.after_pick();
    for i in 1..=15 {
        car.pose.yaw = i as f64;
        car.pose.p.x -= 1.;
        assert!(matches!(p.step(frame(30000+i*50, &[], None, car)), Action::Drive(l,r) if l == -r));
    }
    assert_eq!(
        p.step(frame(32000, &[], Some(red(320, 0.3)), car)),
        Action::Drive(42, 42)
    );
}

#[test]
fn observed_pick_and_release_need_only_the_first_stationary_frame() {
    // debug-00000004, recorded box and red mask on 2026-12-17.
    let mut p = rig();
    let mut car = Travel::default();
    let mut b = ball(335., 0.3185, 0.638);
    b.bbox.y = 208.8;
    b.bbox.w = 257.5;
    b.bbox.h = 285.;
    car.rpm = [19, 21];
    assert_eq!(p.step(frame(10300, &[b], None, car)), Action::Brake);
    car.rpm = [0, 0];
    assert_eq!(p.step(frame(10413, &[b], None, car)), Action::Pick);
    p.after_pick();
    car.rpm = [15, 12];
    assert_eq!(
        p.step(frame(27500, &[], Some(red(323, 0.9431)), car)),
        Action::Brake
    );
    car.rpm = [0, 0];
    assert_eq!(
        p.step(frame(27664, &[], Some(red(323, 0.9431)), car)),
        Action::Release
    );
}

#[test]
fn first_red_observation_overrides_odometry_without_shape_or_distance_tests() {
    let mut p = rig();
    p.after_pick();
    let mut car = Travel::default();
    car.pose.p.x = 0.9;
    let mut rim = red(320, 0.02);
    rim.h = 12;
    assert_eq!(
        p.step(frame(10, &[], Some(rim), car)),
        Action::Drive(42, 42)
    );
    assert_eq!(
        p.step(frame(60, &[], Some(red(320, 0.62)), car)),
        Action::Drive(32, 32)
    );
    assert_eq!(
        p.step(frame(110, &[], Some(red(320, 0.92)), car)),
        Action::Release
    );
}

#[test]
fn close_off_axis_target_gets_a_turn_in_both_phases() {
    let mut p = rig();
    let car = Travel::default();
    assert_eq!(
        p.step(frame(10, &[ball(240., 0.32, 0.9)], None, car)),
        Action::Drive(-35, 35)
    );
    p.after_pick();
    assert_eq!(
        p.step(frame(60, &[], Some(red(380, 0.70)), car)),
        Action::Drive(35, -35)
    );
}

#[test]
fn long_trial_still_accepts_measurements_and_logs_events() {
    let mut p = rig();
    let car = Travel::default();
    for i in 1..=5000 {
        assert_eq!(
            p.step(frame(i * 50, &[], None, car)),
            Action::Drive(-35, 35)
        );
    }
    assert_eq!(
        p.step(frame(250050, &[ball(320., 0.008, 0.91)], None, car)),
        Action::Drive(48, 48)
    );
    assert_eq!(
        p.step(frame(260000, &[ball(320., 0.31, 0.91)], None, car)),
        Action::Pick
    );
    p.after_pick();
    assert_eq!(
        p.step(frame(510000, &[], Some(red(320, 0.94)), car)),
        Action::Release
    );
    assert!(log_frame(0, Action::Brake));
    assert!(log_frame(4095, Action::Drive(32, 32)));
    assert!(!log_frame(4097, Action::Brake));
    assert!(log_frame(u64::MAX, Action::Release));
    assert!(log_frame(9001, Action::Pick));
}

#[test]
fn transient_camera_failures_brake_and_resume_on_first_good_frame() {
    let mut p = rig();
    let mut count = 0;
    let mut calls = 0;
    let mut brakes = 0;
    let targets = [ball(320., 0.008, 0.91)];
    p.step(frame(1, &targets, None, Travel::default()));
    fresh_capture(
        &mut count,
        || {
            calls += 1;
            if calls <= 15 {
                Err(io::Error::from_raw_os_error([4, 5, 11][calls % 3]))
            } else {
                Ok(())
            }
        },
        || {
            p.camera_braked();
            brakes += 1;
            Ok(())
        },
    )
    .unwrap();
    assert_eq!((count, calls, brakes), (15, 16, 15));
    assert!(p.estimate.is_none());
    assert_eq!(
        p.step(frame(5500, &targets, None, Travel::default())),
        Action::Drive(48, 48)
    );
}

#[test]
fn device_removal_propagates_and_failed_brake_does_not_abort_retry() {
    let mut count = 0;
    let mut calls = 0;
    let result = fresh_capture(
        &mut count,
        || {
            calls += 1;
            Err(io::Error::from_raw_os_error(19))
        },
        || Ok(()),
    );
    assert!(result.is_err());
    assert_eq!(calls, 1);

    let mut count = 0;
    let mut calls = 0;
    let result = fresh_capture(
        &mut count,
        || {
            calls += 1;
            if calls < 3 {
                Err(io::Error::from_raw_os_error(5))
            } else {
                Ok(())
            }
        },
        || ensure(false, "brake failed"),
    );
    assert!(result.is_ok());
    assert_eq!(calls, 3);
}
