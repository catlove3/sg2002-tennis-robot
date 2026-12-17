use court_predict::{
    course::{Course, Kind, Rule},
    encoder::Snapshot,
    geom::{angle, Point, Polar, Pose},
    sphere::Bounds,
    wheels::{RpmIntegrator, Wheels},
    Baseline, BoxScore, Chassis, Exposure, Fault, Landmark, Lens, Motion, Navigator, Sight, World,
};
use std::f64::consts::{FRAC_PI_2, PI};

fn baseline() -> Baseline {
    Baseline::measure([Point::new(-1.05, 0.), Point::new(1.05, 0.)]).unwrap()
}
fn ball_world() -> World {
    World::new(baseline(), Pose::default(), &[Point::new(1., 0.)]).unwrap()
}
const BALL: Landmark = Landmark::Ball(0);
fn tick(t: u64, n: i32) -> Snapshot {
    Snapshot {
        at_us: t,
        raw: [-n, n],
    }
}
fn ray(d: f64, a: f64) -> Sight {
    Sight::new(
        Kind::Ball,
        Polar {
            range: d,
            bearing: a,
        },
    )
}
fn close(x: f64, y: f64) {
    assert!((x - y).abs() < 1.0e-8, "{x} != {y}");
}

#[test]
fn rotated_bins_resection_and_metric_roundtrip() {
    let frame = Baseline::measure([Point::new(4., 2.), Point::new(4., 6.)]).unwrap();
    close(frame.angle, FRAC_PI_2);
    let q = Pose {
        p: Point::new(6., 3.),
        yaw: 0.7,
    };
    let mid = frame.to_field(q);
    close(mid.p.x, -1.);
    close(mid.p.y, -2.);
    close(frame.from_field(mid).yaw, q.yaw);
    close((frame.from_field(mid).p - q.p).norm(), 0.);
    let bins = frame.bins().map(|p| (p - mid.p).rotated(-mid.yaw));
    let (pose, residual) = frame.resect(bins).unwrap();
    close(residual, 0.);
    close((pose.p - mid.p).norm(), 0.);
    close(pose.yaw, mid.yaw);
    assert!(Baseline::measure([Point::default(); 2]).is_err());
}
#[test]
fn calibrate_distinct_wheels_and_signed_turns() {
    let c = Chassis::stock()
        .fit(
            &[([-1000, 1250], 0.1), ([3000, -3750], -0.3)],
            &[([900, 1125], 1.), ([-1800, -2250], -2.)],
        )
        .unwrap();
    close(c.track, 0.18);
    close(c.metres[0], -0.0001);
    close(c.metres[1], 0.00008);
    assert!(c.fit(&[], &[]).is_err());
}
#[test]
fn map_projects_four_original_ids_and_retires_the_right_one() {
    for field in [1, 2] {
        let course = Course::example(field, Rule::Split).unwrap();
        let mut w = World::from_course(&course).unwrap();
        close(w.pose().p.x, 0.);
        close(w.pose().p.y, -0.03);
        close(w.frame.bins()[0].x, -1.05);
        close(w.frame.bins()[1].x, 1.05);
        let visible = |w: &World| {
            Lens::default()
                .predict(w)
                .into_iter()
                .filter(|e| e.visible)
                .map(|b| b.id)
                .collect::<Vec<_>>()
        };
        assert_eq!(visible(&w), [3, 6, 7, 8]);
        w.remove(3).unwrap();
        assert_eq!(visible(&w), [6, 7, 8]);
        assert!(w.remove(3).is_err());
    }
}
#[test]
fn one_real_ball_two_boxes_only_one_identity() {
    let mut lens = Lens::default();
    let b = Bounds::from_center(276., 189., 36., 36.);
    lens.sensor.pitch = lens.pitch_sample(b).unwrap();
    let real = lens
        .ball(BoxScore {
            bounds: b,
            score: 0.79,
        })
        .unwrap()
        .unwrap();
    let ghost = lens
        .ball(BoxScore {
            bounds: Bounds::from_center(276., 228., 38., 36.),
            score: 0.95,
        })
        .unwrap()
        .unwrap();
    let mut w = World::new(baseline(), Pose::default(), &[]).unwrap();
    for k in 0..6 {
        let rays = if k % 2 == 0 {
            [ghost, real]
        } else {
            [real, ghost]
        };
        let z = w.observe(60_000 * k, &rays, Motion::default(), 0.).unwrap();
        assert_eq!(z.len(), 1);
        assert_eq!(z[0].ray, 1 - (k % 2) as usize);
        assert_eq!(z[0].target, BALL);
        assert_eq!(w.capacity(), 1);
        assert!(w.target(Landmark::Ball(1)).is_none());
    }
    w.remove(0).unwrap();
    assert!(w
        .observe(400000, &[real], Motion::default(), 0.)
        .unwrap()
        .is_empty());
}
#[test]
fn all_rays_associated_once_even_in_reverse_order() {
    let mut w = World::new(
        baseline(),
        Pose::default(),
        &[Point::new(0.8, 0.15), Point::new(0.7, -0.1)],
    )
    .unwrap();
    let a = Sight::new(Kind::Ball, w.target(BALL).unwrap().relative);
    let b = Sight::new(Kind::Ball, w.target(Landmark::Ball(1)).unwrap().relative);
    let f = w.observe(0, &[b, a, b], Motion::default(), 0.).unwrap();
    assert_eq!(f.len(), 2);
    assert!(f.iter().any(|f| f.ray == 1 && f.target == BALL));
}
#[test]
fn partial_field_and_camera_mount() {
    let mut lens = Lens::default();
    lens.sensor.pitch = 0.07;
    lens.mount.forward = 0.048;
    lens.mount.left = 0.012;
    lens.mount.yaw = 0.08;
    let p = Polar {
        range: 0.76,
        bearing: 0.18,
    };
    let bounds = lens.project(p).unwrap();
    let z = lens
        .ball(BoxScore { bounds, score: 0.9 })
        .unwrap()
        .unwrap()
        .z;
    close(z.range, p.range);
    close(z.bearing, p.bearing);
    assert!(lens.bin(0., 64.).unwrap().is_none());
    assert!(lens
        .project(Polar {
            range: 0.7,
            bearing: PI
        })
        .is_none());
}
#[test]
fn camera_sees_one_bin_then_the_other_to_correct_pose() {
    let actual = Pose {
        p: Point::new(0.018, -1.1),
        yaw: 1.55,
    };
    let mut w = World::new(
        baseline(),
        Pose {
            p: Point::new(0., -1.11),
            yaw: 1.59,
        },
        &[],
    )
    .unwrap();
    for i in 0..8 {
        let b = i % 2;
        let z = Sight::new(Kind::Bin, actual.predict(w.frame.bins()[b]));
        let f = w
            .observe(i as u64 * 60000, &[z], Motion::default(), 0.)
            .unwrap();
        assert_eq!(f[0].target, Landmark::Bin(b));
    }
    assert!((w.pose().p - actual.p).norm() < 0.015);
    assert!(angle(w.pose().yaw - actual.yaw).abs() < 0.015);
}
#[test]
fn yaw_wrap_and_invalid_observations() {
    let mut w = ball_world();
    w.drive(0., PI - 0.001, Point::default(), [0.; 2]).unwrap();
    let good = w
        .observe(1, &[ray(1., PI - 0.001)], Default::default(), 0.)
        .unwrap();
    assert_eq!(good.len(), 1);
    let before = w.pose();
    assert!(w
        .observe(2, &[ray(f64::NAN, 0.)], Default::default(), 0.)
        .is_err());
    assert!(w
        .observe(2, &[ray(9., 0.)], Default::default(), 0.)
        .unwrap()
        .is_empty());
    assert_eq!(w.pose(), before);
}
#[test]
fn rate_filter_reversal_wrap_and_acceleration() {
    let c = Chassis::stock();
    let mut w = Wheels::new(
        c,
        Default::default(),
        Snapshot {
            at_us: 0,
            raw: [i32::MIN, i32::MAX],
        },
    )
    .unwrap();
    for i in 1..=40 {
        let n = i * (i + 1) / 2;
        w.observe(Snapshot {
            at_us: i as u64 * 10_000,
            raw: [i32::MIN.wrapping_sub(n), i32::MAX.wrapping_add(n)],
        })
        .unwrap();
    }
    let m = w.at(400000).unwrap();
    assert!(m.v > 0.15 && m.a > 0.);
    close(m.omega, 0.);
    close(m.alpha, 0.);
    let x = w.last();
    assert!(w.observe(tick(390000, 123)).is_err());
    assert_eq!(w.last(), x);
    assert!(w.observe(tick(400000, 0)).is_err());
    assert_eq!(w.observe(x).unwrap(), [0., 0.]);
    assert!(w.at(480000).unwrap().speed_sigma[0] > m.speed_sigma[0]);
}
#[test]
fn rpm_sign_and_yaw_derivatives() {
    let c = Chassis::stock();
    let mut r = RpmIntegrator::new(c).unwrap();
    let mut w = Wheels::new(c, Default::default(), r.sample(0, [-60, 60]).unwrap()).unwrap();
    w.observe(r.sample(100000, [-60, 60]).unwrap()).unwrap();
    let m = w.at(100000).unwrap();
    close(m.v, 0.);
    close(m.rpm[0], -60.);
    close(m.rpm[1], 60.);
    assert!(m.omega > 0.);
    w.observe(r.sample(120000, [-100, 100]).unwrap()).unwrap();
    assert!(w.at(120000).unwrap().alpha > 0.);
}
fn prepared() -> Navigator {
    let mut nav = Navigator::new(
        ball_world(),
        Chassis::stock(),
        Default::default(),
        tick(0, 0),
        200000,
    )
    .unwrap();
    for i in 1..=10 {
        nav.wheel(tick(i * 10000, i as i32 * 60)).unwrap();
    }
    nav
}
fn exposure(at: u64, ready: u64) -> Exposure {
    let d = 1. - at as f64 * 0.006 * Chassis::stock().metres[1];
    Exposure {
        at_us: at,
        ready_us: ready,
        sigma_s: 0.001,
        rays: vec![ray(d, 0.)],
    }
}
#[test]
fn delayed_out_of_order_frames_replay_at_exposure_without_future_leakage() {
    let mut a = prepared();
    let mut b = prepared();
    let earlier = exposure(25000, 90000);
    let later = exposure(60000, 100000);
    a.camera(earlier.clone()).unwrap();
    a.camera(later.clone()).unwrap();
    b.camera(later.clone()).unwrap();
    b.camera(earlier.clone()).unwrap();
    assert_eq!(b.camera(earlier), Err(Fault::BadFrame));
    let x = a.forecast(150000).unwrap();
    let y = b.forecast(150000).unwrap();
    assert_eq!(x.world.pose(), y.world.pose());
    close(x.world.pose().p.x, 900. * Chassis::stock().metres[1]);
    assert_eq!(y.camera_age_us, Some(90000));
    let now = a.forecast(100000).unwrap();
    assert!(now.world.pose().p.x < x.world.pose().p.x);
    assert_eq!(now.world.target(BALL).unwrap().last_seen_us, Some(60000));
    assert!(a.forecast(99999).is_err());
}
#[test]
fn predict_through_misses_then_confirm_pickup() {
    let mut nav = prepared();
    nav.camera(exposure(15000, 90000)).unwrap();
    nav.camera(Exposure {
        at_us: 60000,
        ready_us: 100000,
        rays: vec![],
        sigma_s: 0.,
    })
    .unwrap();
    let f = nav.forecast(120000).unwrap();
    assert!(f.fixes.is_empty());
    assert_eq!(f.world.target(BALL).unwrap().last_seen_us, Some(15000));
    nav.picked(0).unwrap();
    assert!(nav.forecast(120000).unwrap().world.target(BALL).is_none());
    assert!(nav.camera(exposure(50000, 140000)).is_err());
}
#[test]
fn motion_time_uncertainty_reduces_weight() {
    let mut a = ball_world();
    let mut b = a.clone();
    let moving = Motion {
        v: 0.3,
        omega: 0.9,
        ..Default::default()
    };
    a.observe(1, &[ray(1.02, 0.04)], moving, 0.).unwrap();
    b.observe(1, &[ray(1.02, 0.04)], moving, 0.09).unwrap();
    assert!(a.pose().yaw.abs() > b.pose().yaw.abs());
}
#[test]
fn rolling_ball_survives_occlusion_and_friction_lowers_velocity() {
    let mut w = ball_world();
    for i in 0..8 {
        let mut z = ray(1., i as f64 * 0.005);
        z.range_sigma = 0.01;
        w.observe(50000 * i, &[z], Default::default(), 0.).unwrap();
    }
    let a = w.target(BALL).unwrap();
    w.advance_balls(500000).unwrap();
    let b = w.target(BALL).unwrap();
    assert!(a.velocity.y > 0. && b.p.y > a.p.y && b.velocity.y < a.velocity.y);
    assert_eq!(a.last_seen_us, b.last_seen_us);
}
#[test]
fn steady_drive_with_late_images_and_buffer_rollover() {
    let mut nav = prepared();
    for i in 11..=400 {
        nav.wheel(tick(i * 10000, i as i32 * 60)).unwrap();
        if i % 6 == 0 && i < 300 {
            nav.camera(exposure(i * 10000 - 55000, i * 10000)).unwrap();
        }
        let f = nav.forecast(i * 10000).unwrap();
        close(
            f.world.pose().p.x,
            i as f64 * 60. * Chassis::stock().metres[1],
        );
        assert!(f.world.sigma().iter().all(|x| x.is_finite() && *x > 0.));
    }
    assert_eq!(nav.camera(exposure(50000, 4100000)), Err(Fault::BadFrame));
}

#[test]
fn placed_course_is_a_prior_not_a_fixed_target() {
    let course = Course::example(1, Rule::Split).unwrap();
    let mut w = World::placed_course(&course).unwrap();
    let id = Landmark::Ball(3);
    let start = w.target(id).unwrap();
    assert!(!w.has_sighting(id));
    for k in 0..12 {
        let p = start.p + Point::new(k as f64 * 0.002, 0.);
        let z = Sight::new(Kind::Ball, w.pose().predict(p));
        let m = w.observe(k * 60_000, &[z], Motion::default(), 0.).unwrap();
        assert_eq!(m[0].target, id);
    }
    let after = w.target(id).unwrap();
    assert!(after.p.x > start.p.x && after.velocity.x > 0.);
    w.advance_balls(820000).unwrap();
    assert!(w.target(id).unwrap().p.x > after.p.x);
    assert_eq!(w.target(id).unwrap().last_seen_us, Some(660000));
}
