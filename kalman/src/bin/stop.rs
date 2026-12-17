//! Paired straight-line braking study. All algorithms see exactly the same
//! approach until their own brake command. Time ends at 99% wheel decay.
//! No simulated grip or deposit is inferred from stopping at the view point.
use court_predict::{
    encoder::Snapshot,
    geom::{Point, Polar, Pose},
    sphere::Bounds,
    Baseline, BoxScore, Chassis, Exposure, Landmark, Lens, Navigator, World,
};
use std::thread;

const VIEW: f64 = 0.42;
const COUNT: usize = 32768;
struct Noise(u64);
impl Noise {
    fn signed(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1_u64 << 52) as f64 - 1.
    }
    fn jitter(&mut self) -> f64 {
        self.signed() + self.signed() + self.signed()
    }
}
#[derive(Clone, Copy, Default)]
struct ResultRow {
    done: bool,
    t: f64,
    mm: f64,
}
fn approach(seed: u64, command: f64) -> [ResultRow; 3] {
    let mut rng = Noise(seed);
    let start = 1.105 + 0.012 * rng.signed();
    let speed = command * (1. + 0.03 * rng.signed());
    let rise = 0.08 + 0.035 * rng.signed();
    let slip = 1. + 0.024 * rng.signed();
    let brake = 0.08 + 0.025 * rng.signed();
    let wire = 0.008 + 0.005 * rng.signed();
    let shaft = |t: f64| speed * (t + rise * (-t / rise).exp_m1());
    let truth = |t: f64| start - shaft(t) * slip;
    let cal = Chassis::stock();
    let frame = Baseline::measure([Point::new(-1.05, 0.), Point::new(1.05, 0.)]).unwrap();
    let world = World::new(
        frame,
        Pose {
            p: Point::new(0., -0.03),
            yaw: std::f64::consts::FRAC_PI_2 * -1.,
        },
        &[Point::new(0., -1.135)],
    )
    .unwrap();
    let sample = |i: u64| Snapshot {
        at_us: i * 10000,
        raw: cal
            .metres
            .map(|m| (shaft(i as f64 * 0.01) / m).round() as i32),
    };
    let mut nav = Navigator::new(world, cal, Default::default(), sample(0), 180_000).unwrap();
    let mut lens = Lens::default();
    lens.sensor.pitch = 0.0397434;
    lens.pixel_sigma = 1.4;
    let mut sensor = lens;
    sensor.sensor.lens.fx *= 1. + 0.008 * rng.signed();
    sensor.sensor.fy = sensor.sensor.lens.fx;
    sensor.sensor.pitch += 0.002 * rng.signed();
    let mut result = [ResultRow::default(); 3];
    let mut capture = 1_u64;
    let mut ready = capture + 5;
    let mut last = None;
    for i in 1..=450 {
        let tick = sample(i);
        nav.wheel(tick).unwrap();
        let now = i as f64 * 0.01;
        if i == ready {
            let t = capture as f64 * 0.01;
            let mut rays = vec![];
            if rng.signed() > -0.86 {
                if let Some(b) = sensor.project(Polar {
                    range: truth(t),
                    bearing: 0.,
                }) {
                    let x = (b.left + b.right) * 0.5 + rng.jitter();
                    let y = (b.top + b.bottom) * 0.5 + rng.jitter();
                    let w = b.right - b.left + 1.45 * rng.jitter();
                    let h = b.bottom - b.top + 1.45 * rng.jitter();
                    if w > 5. && h > 5. && y + h / 2. < 360. && x > w / 2. && x + w / 2. < 640. {
                        if let Some(z) = lens
                            .ball(BoxScore {
                                bounds: Bounds::from_center(x, y, w, h),
                                score: 0.86,
                            })
                            .unwrap()
                        {
                            last = Some((t, z.z.range));
                            rays.push(z);
                        }
                    }
                }
            }
            nav.camera(Exposure {
                at_us: sample(capture).at_us,
                ready_us: tick.at_us,
                sigma_s: 0.,
                rays,
            })
            .unwrap();
            capture = ready + 1;
            ready = capture + 5 + u64::from(rng.signed() > 0.65);
        }
        let Some((at, d)) = last else { continue };
        let est = nav.forecast(tick.at_us).unwrap();
        let v = est.motion.v;
        let fused = est.world.target(Landmark::Ball(0)).unwrap().relative.range;
        let ranges = [d, d - v * (now - at), fused];
        // The same nominal brake response, serial delay and half poll for all.
        for (row, range) in result.iter_mut().zip(ranges) {
            if !row.done && range - v * (0.080 + 0.008 + 0.005) <= VIEW {
                let t = now + wire;
                let coast = speed * (1. - (-t / rise).exp()) * brake * slip;
                row.done = true;
                row.t = t + brake * 100_f64.ln();
                row.mm = (truth(t) - coast - VIEW) * 1000.;
            }
        }
        if result.iter().all(|r| r.done) || truth(now) < 0.25 {
            break;
        }
    }
    result
}
fn main() {
    let cpus = std::env::var("SLURM_CPUS_PER_TASK")
        .unwrap_or("1".into())
        .parse::<usize>()
        .unwrap();
    println!(
        "target_m_s,estimate,attempts,braked,within10,within15,overshoot15,mae_mm,p90_mm,mean_s"
    );
    for v in [0.24, 0.30] {
        let mut rows = vec![];
        thread::scope(|s| {
            let jobs: Vec<_> = (0..cpus)
                .map(|i| {
                    s.spawn(move || {
                        (i..COUNT)
                            .step_by(cpus)
                            .map(|j| approach(0x5c2221200 + j as u64, v))
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            for j in jobs {
                rows.extend(j.join().unwrap());
            }
        });
        for (i, name) in ["raw", "linear", "ekf"].iter().enumerate() {
            let mut ok: Vec<_> = rows.iter().map(|r| r[i]).filter(|r| r.done).collect();
            ok.sort_by(|a, b| a.mm.abs().total_cmp(&b.mm.abs()));
            let n = ok.len() as f64;
            let count = |x: f64| ok.iter().filter(|r| r.mm.abs() <= x).count();
            println!(
                "{v},{name},{COUNT},{},{},{},{},{:.4},{:.4},{:.5}",
                ok.len(),
                count(10.),
                count(15.),
                ok.iter().filter(|r| r.mm < -15.).count(),
                ok.iter().map(|r| r.mm.abs()).sum::<f64>() / n,
                ok[(n * 0.9).ceil() as usize - 1].mm.abs(),
                ok.iter().map(|r| r.t).sum::<f64>() / n
            );
        }
    }
}
