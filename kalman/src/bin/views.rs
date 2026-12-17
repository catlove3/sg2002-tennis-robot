//! Independent visibility referee. Horizontal scanline intervals are computed
//! from the 3-D ray/sphere intersection discriminant at pixel centres. This
//! does not call the estimator's projection to generate the answers.
use court_predict::{
    course::{Course, Rule},
    geom::{Point, Pose},
    Baseline, Lens, World,
};
use std::f64::consts::PI;

struct Rng(u64);
impl Rng {
    fn s(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / ((1_u64 << 52) as f64) - 1.
    }
}

const R: f64 = 0.0335;
const N: u64 = 32768;
#[derive(Clone, Copy)]
struct Sphere {
    id: usize,
    x: f64,
    y: f64,
    z: f64,
    norm2: f64,
}
fn render(spheres: &mut [Sphere], f: f64) -> [Option<Point>; 10] {
    spheres.sort_by(|a, b| a.norm2.total_cmp(&b.norm2));
    let mut truth = [None; 10];
    // 640 binary pixels per scanline. Nearer disjoint balls mask farther ones.
    let mut blocked = [[0_u64; 10]; 360];
    for &Sphere { id, x, y, z, norm2 } in spheres.iter() {
        if z <= R {
            continue;
        }
        let q = norm2 - R * R;
        let den = z * z - R * R;
        let a = q - x * x;
        let mean = Point::new(320. + f * x * z / den, 180. + f * y * z / den);
        let half = f * R * a.sqrt() / den;
        let lo = (mean.y - half - 0.5).ceil().clamp(0., 360.) as usize;
        let hi = (mean.y + half + 0.5).floor().clamp(0., 360.) as usize;
        for j in lo..hi {
            let v = (j as f64 + 0.5 - 180.) / f;
            let b = z + y * v;
            let d = q * (b * b - a * (1. + v * v));
            if d < 0. {
                continue;
            }
            let mid = 320. + f * x * b / a;
            let spread = f * d.sqrt() / a;
            let start = (mid - spread - 0.5).ceil().clamp(0., 640.) as usize;
            let end = (mid + spread + 0.5).floor().clamp(0., 640.) as usize;
            for k in start / 64..end.div_ceil(64) {
                let bits = (!0u64 << start.saturating_sub(k * 64))
                    & (!0u64 >> ((k + 1) * 64).saturating_sub(end));
                if blocked[j][k] & bits != bits {
                    truth[id] = Some(mean);
                }
                blocked[j][k] |= bits;
            }
        }
    }
    truth
}

fn run(field: u8, group: usize) {
    let c = Course::example(field, Rule::Split).unwrap();
    let frame = Baseline::measure(*c.bins()).unwrap();
    let priors = c.balls().map(|p| frame.centred(p));
    let mut rng = Rng(0xBB4560A0 + field as u64);
    let lens = Lens::default();
    let mut count = 0;
    let mut exact = 0;
    let mut nonempty = 0;
    let mut active_exact = 0;
    let mut tp = 0;
    let mut fp = 0;
    let mut missed = 0;
    let mut err = 0.;
    let mut deviations = vec![];
    for _ in 0..N {
        let scale = [0., 1., 3.][group];
        let pose = Pose {
            p: Point::new(1.0 * rng.s(), -1.05 + 0.94 * rng.s()),
            yaw: PI * rng.s(),
        };
        let car = Pose {
            p: pose.p + Point::new(rng.s(), rng.s()) * (0.010 * scale),
            yaw: pose.yaw + rng.s() * 0.018 * scale,
        };
        let focal = lens.sensor.lens.fx * (1. + 0.005 * scale * rng.s());
        let (sn, cs) = (0.002 * scale * rng.s()).sin_cos();
        let mut w = World::new(frame, pose, &priors).unwrap();
        let mut balls = vec![];
        let removed = (rng.s() + 1.) * 0.425;
        for (i, &p) in priors.iter().enumerate() {
            let real = p + Point::new(rng.s(), rng.s()) * (0.012 * scale);
            if rng.s() + 1. < removed * 2. || (p - pose.p).norm() < 0.19 {
                w.remove(i).unwrap();
                continue;
            }
            let local = (real - car.p).rotated(-car.yaw);
            let x = -local.y;
            let h = 0.106 - R;
            let y = cs * h - sn * local.x;
            let z = sn * h + cs * local.x;
            balls.push(Sphere {
                id: i,
                x,
                y,
                z,
                norm2: x * x + y * y + z * z,
            });
        }
        let predicted = lens.predict(&w);
        let truth = render(&mut balls, focal);
        let mut delta = 0_i32;
        let mut same = true;
        let any = truth.iter().any(Option::is_some);
        for (id, point) in truth.iter().enumerate() {
            let expected = predicted.iter().find(|p| p.visible && p.id == id);
            match (point, expected) {
                (Some(p), Some(e)) => {
                    tp += 1;
                    let d = (*p - e.centre).norm();
                    err += d;
                    deviations.push(d);
                }
                (Some(_), None) => {
                    missed += 1;
                    delta -= 1;
                    same = false;
                }
                (None, Some(_)) => {
                    fp += 1;
                    delta += 1;
                    same = false;
                }
                _ => {}
            }
        }
        count += u64::from(delta == 0);
        exact += u64::from(same);
        nonempty += u64::from(any);
        active_exact += u64::from(any && same);
    }
    deviations.sort_by(f64::total_cmp);
    let p90 = deviations[9 * deviations.len() / 10];
    let group = ["geometry", "normal", "stress"][group];
    println!("{field},{group},{N},{count},{exact},{nonempty},{active_exact},{tp},{fp},{missed},{:.5},{p90:.5}",err/tp as f64);
}

fn main() {
    println!("field,group,scenes,same_count,same_ids,nonempty,nonempty_same_ids,common,false_visible,missed,centre_mae_px,centre_p90_px");
    for field in [1, 2] {
        for group in 0..3 {
            run(field, group);
        }
    }
}
