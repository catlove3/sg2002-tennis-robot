//! Forward-only single-ball simulation. Each scene uses one movable ball.
//! Referee coordinates are used only to synthesize sensors and score predictions.
use court_predict::{
    encoder::Snapshot,
    geom::{angle, Point, Pose},
    sphere::Bounds,
    wheels::RpmIntegrator,
    Baseline, BoxScore, Chassis, Exposure, Landmark, Lens, Navigator, World,
};
use std::f64::consts::FRAC_PI_2;
use std::thread;

struct Random(u64);
impl Random {
    fn u(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
    }
    fn signed(&mut self) -> f64 {
        self.u() * 2. - 1.
    }
    fn noise(&mut self) -> f64 {
        self.signed() + self.signed() + self.signed()
    }
}
const NAMES: [&str; 8] = [
    "straight",
    "turn",
    "coast",
    "skips",
    "rolling",
    "drift",
    "lookalike",
    "compound",
];
const TICKS: usize = 284;
const STEP: f64 = 0.01;
const ID: Landmark = Landmark::Ball(0);

#[derive(Default, Clone, Copy)]
struct Truth {
    car: Pose,
    ball: Point,
    ticks: [i32; 2],
    speed: [f64; 2],
}

#[derive(Default, Clone)]
struct Score {
    n: u64,
    attempts: u64,
    real: u64,
    distractors: u64,
    accepted: u64,
    wrong: u64,
    samples: u64,
    hold: f64,
    e: f64,
    cv: f64,
    coast: f64,
    current: f64,
    car: f64,
    yaw: f64,
    omega: f64,
    speed: f64,
    within: u64,
    hold_within: u64,
    worse: u64,
    future_hist: Vec<u64>,
}
impl Score {
    fn new() -> Self {
        Self {
            future_hist: vec![0; 501],
            ..Self::default()
        }
    }
    fn merge(&mut self, o: &Self) {
        macro_rules! add{($($k:ident),*)=>{$(self.$k+=o.$k;)*}}
        add!(
            n,
            attempts,
            real,
            distractors,
            accepted,
            wrong,
            samples,
            hold,
            cv,
            coast,
            e,
            current,
            car,
            yaw,
            omega,
            speed,
            within,
            hold_within,
            worse
        );
        for (i, &v) in o.future_hist.iter().enumerate() {
            self.future_hist[i] += v;
        }
    }
    fn show(&self, name: &str) {
        let n = self.samples as f64;
        let mut q = 0;
        let p90 = self
            .future_hist
            .iter()
            .position(|v| {
                q += *v;
                q * 10 >= self.samples * 9
            })
            .unwrap();
        let avg = |v: f64| 1000. * v / n;
        println!(
            "{name},{},{},{},{},{},{},{},{:.4},{:.4},{:.4},{p90},{:.4},{:.4},{:.4},{:.4},{},{},{},{:.4},{:.4}",
            self.n,
            self.attempts,
            self.real,
            self.distractors,
            self.accepted,
            self.wrong,
            self.samples,
            avg(self.hold),
            avg(self.e),
            avg(self.current),
            avg(self.car),
            avg(self.yaw),
            avg(self.speed),
            avg(self.omega),
            self.hold_within,
            self.within,
            self.worse,avg(self.cv),avg(self.coast)
        );
    }
}
fn advance(v: f64, target: f64, tau: f64) -> f64 {
    target + (v - target) * (-STEP / tau).exp()
}

#[derive(Clone, Copy, PartialEq)]
enum Feed {
    Counts10,
    Counts50,
    Rpm50,
    Unknown50,
}

fn trial(group: usize, seed: u64, feed: Feed, s: &mut Score) {
    s.n += 1;
    let mut rng = Random(seed);
    let cal = Chassis::stock();
    let frame = Baseline::measure([Point::new(-1.05, 0.), Point::new(1.05, 0.)]).unwrap();
    let start = Pose {
        p: Point::new(0., -0.03),
        yaw: -FRAC_PI_2,
    };
    let prior = start.p + Point::polar(1.105, start.yaw);
    let priors = [prior];
    let world = World::new(
        frame,
        start,
        if feed == Feed::Unknown50 {
            &[]
        } else {
            &priors
        },
    )
    .unwrap();
    let mut lens = Lens::default();
    lens.sensor.pitch = 0.039;
    lens.pixel_sigma = 1.4;
    let mut sensor = lens;
    let strength = if group == 5 || group == 7 { 4. } else { 1. };
    sensor.sensor.pitch += 0.0015 * strength * rng.signed();
    sensor.sensor.lens.fx *= 1. + 0.005 * strength * rng.signed();
    sensor.sensor.fy = sensor.sensor.lens.fx;
    sensor.mount.yaw = 0.002 * strength * rng.signed();
    let mut car = Pose {
        p: start.p + Point::new(0.006 * rng.signed(), 0.004 * rng.signed()),
        yaw: start.yaw + 0.018 * rng.signed(),
    };
    let mut ball =
        car.p + Point::polar(1.105 + 0.014 * rng.signed(), car.yaw + 0.008 * rng.signed());
    let push = Point::new(0.21 * rng.signed(), 0.16 * rng.signed());
    let wheel_gain = 1. + 0.011 * strength * rng.signed();
    let drift = 0.0018 * strength * rng.signed();
    let track = cal.track * (1. + 0.008 * strength * rng.signed());
    let cruise = 0.285 + 0.035 * rng.signed();
    let tau = 0.075 + 0.035 * rng.signed();
    let phase = 0.5 * rng.signed();
    let dir = if rng.u() > 0.5 { 1. } else { -1. };
    let mut travel = [0.; 2];
    let mut speed = [0.; 2];
    let mut path = [Truth::default(); TICKS];
    path[0] = Truth {
        car,
        ball,
        ..Truth::default()
    };
    for (i, truth) in path.iter_mut().enumerate().skip(1) {
        let t = i as f64 * STEP;
        let mut v = cruise;
        let mut omega = 0.;
        if group == 1 || group == 3 || group >= 5 {
            omega = dir * (4.8 * t + phase).cos() * 0.43;
        }
        if group == 2 {
            v = if (0.85..1.2).contains(&t) || t > 2.25 {
                0.
            } else {
                cruise
            };
            omega = if (1.25..1.48).contains(&t) {
                dir * 0.75
            } else if (1.48..1.71).contains(&t) {
                -dir * 0.75
            } else {
                0.
            };
        }
        let goals = [v - 0.5 * track * omega, v + 0.5 * track * omega];
        for j in 0..2 {
            speed[j] = advance(speed[j], goals[j], tau);
            travel[j] += speed[j] * STEP;
        }
        let l = speed[0] * STEP * (wheel_gain - drift);
        let r = speed[1] * STEP * (wheel_gain + drift);
        car = car.arc((l + r) * 0.5, (r - l) / track);
        if (group == 4 || group == 7) && t > 0.9 {
            ball = ball + push * (STEP * (-(t - 0.9) / 0.5).exp());
        }
        let ticks = std::array::from_fn(|j| (travel[j] / cal.metres[j]).round() as i32);
        *truth = Truth {
            car,
            ball,
            ticks,
            speed,
        };
    }
    let tick = |i: usize| Snapshot {
        at_us: i as u64 * 10000,
        raw: path[i].ticks,
    };
    let mut nav = Navigator::new(world, cal, Default::default(), tick(0), 240_000).unwrap();
    let mut rpm = RpmIntegrator::new(cal).unwrap();
    rpm.sample(0, [0, 0]).unwrap();
    let mut old = None;
    let mut prev = None;
    let mut start_tick = 1;
    let mut image_tick = 3;
    while image_tick < 255 {
        s.attempts += 1;
        let mut delay = 5 + (rng.u() < 0.2) as usize;
        if (group == 3 || group == 7) && rng.u() < 0.24 {
            delay = 10 + (7. * rng.u()).round() as usize;
        }
        let ready = image_tick + delay;
        let future = ready + 5;
        for i in start_tick..=ready {
            if feed == Feed::Counts10 || i % 5 == 0 {
                let wheel = if feed == Feed::Rpm50 {
                    let speed = std::array::from_fn(|j| {
                        (path[i].speed[j] * 60. / (cal.metres[j].abs() * cal.counts_per_turn[j]))
                            .round() as i16
                    });
                    rpm.sample(tick(i).at_us, speed).unwrap()
                } else {
                    tick(i)
                };
                nav.wheel(wheel).unwrap();
            }
        }
        start_tick = ready + 1;
        let exposure = path[image_tick];
        let mut rays = vec![];
        let mut correct = None;
        let hidden = rng.u() < if group == 3 || group == 7 { 0.28 } else { 0.04 };
        if let Some(b) = sensor.project(exposure.car.predict(exposure.ball)) {
            let x = 0.5 * (b.left + b.right) + rng.noise();
            let y = 0.5 * (b.top + b.bottom) + rng.noise();
            let w = b.right - b.left + 1.45 * rng.noise();
            let h = b.bottom - b.top + 1.45 * rng.noise();
            let mut boxes = vec![];
            if !hidden {
                boxes.push((
                    true,
                    BoxScore {
                        bounds: Bounds::from_center(x, y, w, h),
                        score: 0.79 + 0.18 * rng.u(),
                    },
                ));
            }
            if group >= 6 && rng.u() < 0.35 {
                // A plausible false positive, projected at floor height like
                // the real ball. No target labels enter the estimator.
                let scale = 1. + 0.12 * rng.signed();
                let cx = x + rng.signed() * 17.;
                let cy = y + 1.08 * w * (scale - 1.) + rng.noise();
                boxes.push((
                    false,
                    BoxScore {
                        bounds: Bounds::from_center(cx, cy, w * scale, h * scale),
                        score: 0.65 + 0.34 * rng.u(),
                    },
                ));
            }
            if rng.u() < 0.16 {
                let score = 0.55 + 0.4 * rng.u();
                boxes.push((
                    false,
                    BoxScore {
                        bounds: Bounds::from_center(x, y + 38. + rng.noise(), w + 2., h),
                        score,
                    },
                ));
            }
            if rng.u() < 0.5 {
                boxes.reverse();
            }
            for (real, mut candidate) in boxes {
                let b = &mut candidate.bounds;
                b.left = b.left.max(0.);
                b.right = b.right.min(640.);
                b.top = b.top.max(0.);
                b.bottom = b.bottom.min(360.);
                if b.left >= b.right || b.top >= b.bottom {
                    continue;
                }
                if let Some(ray) = lens.ball(candidate).unwrap() {
                    if real {
                        s.real += 1;
                        correct = Some(rays.len());
                    } else {
                        s.distractors += 1;
                    }
                    rays.push(ray);
                }
            }
        }
        let offset = if group == 7 {
            (15000. * rng.signed()) as i64
        } else {
            0
        };
        let stamp = tick(image_tick).at_us.checked_add_signed(offset).unwrap();
        nav.camera(Exposure {
            at_us: stamp,
            ready_us: tick(ready).at_us,
            sigma_s: if group == 7 { 0.00866 } else { 0. },
            rays: rays.clone(),
        })
        .unwrap();
        let forecast = nav.forecast(tick(future).at_us).unwrap();
        if let Some(fix) = forecast.fixes.iter().find(|f| f.target == ID) {
            s.accepted += 1;
            s.wrong += u64::from(Some(fix.ray) != correct);
            let z = rays[fix.ray].z;
            prev = old;
            old = Some((stamp, Point::polar(z.range, z.bearing)));
        }
        if let Some((last, hold)) = old {
            let target = forecast.world.target(ID).unwrap().relative;
            let truth = path[future];
            let reference = (truth.ball - truth.car.p).rotated(-truth.car.yaw);
            let held = (hold - reference).norm();
            let linear = prev.map_or(hold, |(t, p)| {
                hold + (hold - p) * ((tick(future).at_us - last) as f64 / (last - t) as f64)
            });
            s.cv += (linear - reference).norm();
            let error = (Point::polar(target.range, target.bearing) - reference).norm();
            let now = nav.forecast(tick(ready).at_us).unwrap();
            let current = now.world.target(ID).unwrap().relative;
            s.coast += (Point::polar(current.range, current.bearing) - reference).norm();
            let p = path[ready];
            let current = (Point::polar(current.range, current.bearing)
                - (p.ball - p.car.p).rotated(-p.car.yaw))
            .norm();
            let pose = forecast.world.pose();
            let [v, omega] = cal.twist(truth.speed);
            s.car += (pose.p - truth.car.p).norm();
            s.yaw += angle(pose.yaw - truth.car.yaw).abs();
            s.speed += (forecast.motion.v - v).abs();
            s.omega += (forecast.motion.omega - omega).abs();
            s.samples += 1;
            s.hold += held;
            s.e += error;
            s.current += current;
            s.hold_within += u64::from(held <= 0.020);
            s.within += u64::from(error <= 0.020);
            s.worse += u64::from(error > held);
            s.future_hist[((error * 1000.).ceil() as usize).min(500)] += 1;
        }
        image_tick = ready + 1;
    }
}
fn main() {
    let jobs = std::env::var("SLURM_CPUS_PER_TASK")
        .unwrap_or("1".into())
        .parse::<usize>()
        .unwrap();
    let trials = std::env::args().nth(1).unwrap().parse::<usize>().unwrap();
    let feed = match std::env::args().nth(3).as_deref() {
        None | Some("counts10") => Feed::Counts10,
        Some("counts50") => Feed::Counts50,
        Some("rpm50") => Feed::Rpm50,
        Some("unknown50") => Feed::Unknown50,
        _ => panic!("unknown wheel feed"),
    };
    println!("group,trials,frames,true_rays,decoys,updates,wrong,paired,hold_mm,predict_mm,now_mm,p90_mm,pose_mm,yaw_mrad,speed_mm_s,omega_mrad_s,hold_20mm,predict_20mm,worse,linear_mm,now_held_mm");
    for (group, name) in NAMES
        .iter()
        .enumerate()
        .skip(std::env::args().nth(2).map_or(0, |s| s.parse().unwrap()))
    {
        let mut total = Score::new();
        thread::scope(|scope| {
            let tasks: Vec<_> = (0..jobs)
                .map(|tid| {
                    scope.spawn(move || {
                        let mut part = Score::new();
                        for i in (tid..trials).step_by(jobs) {
                            trial(
                                group,
                                (group as u64) * 1000000000 + 20261215 + i as u64,
                                feed,
                                &mut part,
                            );
                        }
                        part
                    })
                })
                .collect();
            for job in tasks {
                total.merge(&job.join().unwrap());
            }
        });
        total.show(name);
    }
}
