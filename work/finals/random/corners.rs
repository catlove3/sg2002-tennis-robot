#[test]
fn random_corner_pairs() {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    let center = Point::new(1.2, 1.2);
    let mut complete = [0; 2];
    let mut balls = [0; 2];
    let mut seconds = [0.0; 2];
    for car in 0..4 {
        for bucket in 0..4 {
            let axis = car as f64 * FRAC_PI_2;
            let bin = center + Point::polar(1.0_f64.hypot(1.0), FRAC_PI_4 + bucket as f64 * FRAC_PI_2);
            let corner = center + Point::polar(0.96_f64.hypot(0.96), FRAC_PI_4 + axis);
            // If both use the same corner, place the axle beside the bucket.
            let p = if bucket == car { corner - Point::polar(0.40, axis) } else { corner };
            for k in 0..4 {
                let seed = 12300 + 16 * car + 4 * bucket + k;
                let yaw = axis + [-180.0_f64, -135.0, -90.0, -118.0][k as usize].to_radians();
                let start = Pose { p, yaw };
                let mut text = format!(
                    "frame = arena\nstart = {:.0}, {:.0}\nstart_yaw = {:.1}\nbin = {:.0}, {:.0}\norder_weight = 0\n",
                    p.x * 1000., 2400. - p.y * 1000., 90. - yaw.to_degrees(),
                    bin.x * 1000., 2400. - bin.y * 1000.
                );
                let scene = SimWorld::new_random_with_start(seed, 10, start, bin, None, 0., 584., 0.);
                for (ball, _) in &scene.balls {
                    text.push_str(&format!("ball = {:.0}, {:.0}\n", ball.x * 1000., 2400. - ball.y * 1000.));
                }
                let photo = PriorPlan::parse(&text);
                assert!(photo.warnings.is_empty());
                assert_eq!(photo.balls.len(), 10);
                for (mode, plan) in [None, Some(&photo)].into_iter().enumerate() {
                    let slip = [-0.03, 0.0, 0.03, 0.04][k as usize];
                    let (n, elapsed, diag) = run_sim_episode(seed, start, bin, None, slip, 584., 0.05, k == 3, plan);
                    balls[mode] += n;
                    seconds[mode] += elapsed;
                    complete[mode] += usize::from(n == 10);
                    if n != 10 {
                        println!("seed={seed} car={car} bucket={bucket} photo={mode} n={n} {diag}");
                    }
                }
            }
        }
    }
    println!("blind/photo complete={complete:?}/64 balls={balls:?}/640 mean_s={:?}", seconds.map(|s| s / 64.0));
}
