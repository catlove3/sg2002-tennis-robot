use super::*;
use crate::detector::Box2d;

fn ball(x: f32, size: f32) -> Detection {
    Detection {
        bbox: Box2d {
            x,
            y: 240.0,
            w: size,
            h: size,
        },
        score: 0.9,
        ..Detection::default()
    }
}

fn step(tracker: &mut BallTracker, ms: u64, detections: &[Detection]) -> Option<Estimate> {
    tracker.observe(Duration::from_millis(ms), 640, 480, detections)
}

#[test]
fn association_rejects_a_larger_distant_distractor() {
    let mut t = BallTracker::default();
    step(&mut t, 0, &[ball(100.0, 40.0)]).unwrap();
    let ds = [ball(500.0, 100.0), ball(106.0, 42.0)];
    assert_eq!(largest(&ds, 640, 480), Some(0));
    let e = step(&mut t, 35, &ds).unwrap();
    assert_eq!(e.index, 1);
    assert!((100.0..106.0).contains(&e.cx));
}

#[test]
fn y_position_also_gates_ambiguous_candidates() {
    let mut t = BallTracker::default();
    let b = ball(310.0, 60.0);
    step(&mut t, 0, &[b]);
    let mut above = b;
    above.bbox.y = 65.0;
    assert!(step(&mut t, 45, &[above]).is_none());
    let e = step(&mut t, 80, &[b]).unwrap();
    assert_eq!(e.hits, 1);
}

#[test]
fn no_blind_actuation_and_finite_reacquisition() {
    let mut t = BallTracker::default();
    step(&mut t, 0, &[ball(100.0, 40.0)]);
    let other = [ball(510.0, 180.0)];
    assert!(step(&mut t, 40, &[]).is_none());
    assert!(step(&mut t, 80, &other).is_none());
    assert!(step(&mut t, 120, &other).is_none());
    let e = step(&mut t, 160, &other).unwrap();
    assert_eq!(e.hits, 1);
    assert_eq!(e.cx, 510.0);
}

#[test]
fn clock_and_geometry_changes_drop_history() {
    let mut t = BallTracker::default();
    let a = [ball(100.0, 60.0)];
    let b = [ball(500.0, 60.0)];
    step(&mut t, 0, &a);
    assert_eq!(step(&mut t, 400, &b).unwrap().cx, 500.0);
    assert_eq!(step(&mut t, 400, &a).unwrap().cx, 100.0);
    assert_eq!(step(&mut t, 1, &b).unwrap().cx, 500.0);
    let e = t.observe(Duration::from_millis(30), 800, 600, &a).unwrap();
    assert_eq!(e.hits, 1);
    assert_eq!(e.cx, 100.0);
    t.reset();
    assert!(step(&mut t, 40, &[]).is_none());
}

#[test]
fn reject_non_finite_negative_empty_or_offscreen() {
    let mut t = BallTracker::default();
    let mut bad = [
        ball(f32::INFINITY, 20.0),
        ball(40.0, f32::NAN),
        ball(50.0, 0.0),
        ball(99.0, -1.0),
        ball(10.0, 30.0),
        ball(100.0, 20.0),
    ];
    bad[5].score = f32::NAN;
    assert!(step(&mut t, 0, &bad).is_none());
    assert!(largest(&bad, 640, 480).is_none());
    assert!(t
        .observe(Duration::ZERO, 0, 0, &[ball(80.0, 50.0)])
        .is_none());
    let mut wrong = ball(100.0, 30.0);
    wrong.cls = 1;
    assert!(step(&mut t, 10, &[wrong]).is_none());
}

#[test]
fn variable_dt_estimates_velocity_without_frame_rate_assumption() {
    let mut t = BallTracker::default();
    let mut ms = 0;
    for i in 0..24 {
        ms += [23, 41, 66][i % 3];
        let seconds = ms as f32 * 0.001;
        let x = 180.0 + 160.0 * seconds;
        let depth = 6.0 - 2.0 * seconds;
        let size = (640.0f32 * 480.0).sqrt() / depth;
        let e = step(&mut t, ms, &[ball(x, size)]).unwrap();
        if i > 10 {
            assert!((e.vx_px_s - 160.0).abs() < 1.0);
            assert!((e.range_rate + 2.0).abs() < 0.05);
            assert!(e.approach_area(Duration::from_millis(40)) > e.area);
            assert!(e.approach_area(Duration::from_secs(4)) <= e.area * 1.30);
        }
    }
}

#[test]
fn covariance_stays_positive_semidefinite_for_long_sequences() {
    let mut axis = Axis::new(0.2, X_SIGMA, 0.8);
    for i in 1..100_000 {
        axis.predict([0.000_001, 0.02, 0.04, 0.12][i % 4], 2.25);
        axis.correct(0.25 + (i as f64 * 0.01).sin() * 0.2, X_SIGMA);
        assert!(axis.pp > 0.0 && axis.vv > 0.0 && axis.pp * axis.vv >= axis.pv * axis.pv);
        assert!(axis.pos.is_finite() && axis.vel.is_finite());
    }
}

#[test]
fn static_box_jitter_decreases_without_pinning_to_first_sample() {
    let mut t = BallTracker::default();
    let mut err = 0.0;
    for i in 0..160 {
        let noise = if i % 2 == 0 { 6.0 } else { -6.0 };
        let e = step(&mut t, i * 35, &[ball(300.0 + noise, 90.0 + noise * 0.5)]).unwrap();
        err += (e.cx - 300.0).abs();
    }
    assert!(err / 160.0 < 4.0);
}

#[test]
fn reacquire_after_a_gap_with_a_large_low_confidence_decoy() {
    // Reproduction of the target reset at sample 16400 in examples/endurance.
    let mut t = BallTracker::default();
    step(&mut t, 0, &[ball(252.0, 160.0)]).unwrap();
    for stamp in [40, 80, 120, 160] {
        assert!(step(&mut t, stamp, &[]).is_none());
    }
    let mut real = ball(320.0, 38.0);
    real.score = 0.93;
    let mut decoy = ball(478.0, 235.0);
    decoy.bbox.y = 142.0;
    decoy.score = 0.78;
    for (stamp, ds, target) in [(200, [real, decoy], 0), (240, [decoy, real], 1)] {
        let estimate = step(&mut t, stamp, &ds).unwrap();
        assert_eq!(estimate.index, target);
    }
}
