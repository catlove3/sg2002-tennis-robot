use super::*;

const W: usize = 320;
const H: usize = 240;

fn render(test: impl Fn(f32, f32) -> bool) -> CameraFrame {
    let mut pixels = vec![128; W * H * 2];
    for y in 0..H {
        for x in (0..W).step_by(2) {
            if test(x as f32 + 1., y as f32 + 0.5) {
                let i = (y * W + x) / 2;
                pixels[W * H + i] = 58;
                pixels[W * H * 3 / 2 + i] = 132;
            }
        }
    }
    CameraFrame {
        width: W as u16,
        height: H as u16,
        pixels,
    }
}

fn detection(x: f32, y: f32, diameter: f32) -> Detection {
    Detection {
        bbox: Box2d {
            x,
            y,
            w: diameter,
            h: diameter,
        },
        score: 0.95,
        ..Default::default()
    }
}

#[test]
fn recovers_known_center_and_radius_despite_seam_and_box_error() {
    for radius in [23., 40., 61., 87.] {
        for offset in [-0.10, 0.0, 0.10] {
            let (x, y) = (151.4, 119.6);
            let frame = render(|px, py| {
                (px - x).hypot(py - y) < radius && (py - y - (px - x) * 0.2).abs() > 1.
            });
            let d = detection(
                x + radius * offset,
                y - radius * offset * 0.5,
                2. * radius * (1. + offset),
            );
            let c = measure(&frame, &d).unwrap();
            assert!((x - c.x).hypot(y - c.y) < 1.5, "{c:?}");
            assert!((radius - c.radius).abs() < 1.5, "{c:?}");
            assert!(c.support >= 24);
            assert_eq!(c.bbox().w, c.bbox().h);
        }
    }
}

#[test]
fn no_fit_on_background_non_round_or_occluded_candidates() {
    let d = detection(160., 120., 110.);
    for frame in [
        render(|_, _| false),
        render(|_, _| true),
        render(|x, y| (x - 160.).abs() < 55. && (y - 120.).abs() < 55.),
        render(|x, y| (x - 160.).hypot(y - 120.) < 55. && x > 145.),
        render(|x, y| (x - 160.).hypot(y - 120.) < 35.),
        render(|x, y| (x - 160.).hypot((y - 120.) * 1.25) < 55.),
        render(|x, y| ((x as usize * 1237 + y as usize * 431) % 5) < 3),
    ] {
        assert!(measure(&frame, &d).is_none());
    }
}

#[test]
fn invalid_views_and_edge_cases_do_not_create_measurements() {
    let mut frame = render(|x, y| (x - 160.).hypot(y - 120.) < 60.);
    let d = detection(160., 120., 120.);
    assert!(measure(&frame, &d).is_some());
    for bad in [
        Detection { cls: 1, ..d },
        Detection { batch_idx: 1, ..d },
        Detection {
            score: f32::NAN,
            ..d
        },
        detection(160., 180., 120.),
        detection(60., 120., 120.),
        detection(160., 120., 30.),
        detection(160., 120., f32::INFINITY),
    ] {
        assert!(measure(&frame, &bad).is_none());
    }
    frame.pixels.pop();
    assert!(measure(&frame, &d).is_none());
    frame.width = 319;
    frame.pixels.resize(319 * 240 * 2, 128);
    assert!(measure(&frame, &d).is_none());
}

#[test]
fn calibrated_area_keeps_observed_center_and_refuses_saturation_or_disagreement() {
    let mut frame = render(|x, y| (x - 160.).hypot(y - 120.) < 60.);
    let d = detection(162., 119., 124.);
    let c = measure(&frame, &d).unwrap();
    let a = c.calibrated(&frame, d, 1.04).unwrap();
    assert_eq!((a.bbox.x, a.bbox.y, a.score), (d.bbox.x, d.bbox.y, d.score));
    assert!((a.bbox.w * a.bbox.h / (4. * c.radius * c.radius) - 1.04).abs() < 1e-5);
    for k in [0.8, 1.25, f32::NAN, -1.] {
        assert!(c.calibrated(&frame, d, k).is_none());
    }
    frame.pixels[..W * H].fill(248);
    let glare = measure(&frame, &d).unwrap();
    assert_eq!(glare.saturated, 32);
    assert!(glare.calibrated(&frame, d, 1.04).is_none());
}
