//! Synthetic *first approach*, with paired seeds. Not a timing prediction.
//! Units: metres, seconds, radians. Every physical parameter below is an
//! assumption. The live controller, deadzone map and tracker are reused.
//! Usage: cargo run --release --example approach_lab -- akars.example.toml 256

use akars::config;
use akars::detector::{Box2d, Detection};
use akars::motor::{wheel_pwm, Motion};
use akars::robot::replay::{Approach, Outcome};
use akars::tracking::TrackingMode;
use std::error::Error;
use std::io::{self, Write};
use std::path::Path;
use std::time::Duration;

#[path = "support/brake_study.rs"]
mod brake_study;
#[path = "support/cadence.rs"]
mod cadence;

const W: i32 = 640;
const H: i32 = 480;
const BALL_M: f64 = 0.067;
const AXLE_M: f64 = 0.16;

struct Rng(u64);

impl Rng {
    fn sample(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / ((1u64 << 53) as f64)
    }
    fn range(&mut self, min: f64, max: f64) -> f64 {
        min + (max - min) * self.sample()
    }
    fn noise(&mut self) -> f64 {
        // Zero mean, unit variance, bounded to +/-3.47.
        3.0f64.sqrt() * (self.sample() + self.sample() + self.sample() + self.sample() - 2.0)
    }
}

#[derive(Clone, Copy)]
struct Plant {
    x: f64, // stationary ball in current body frame, positive to the right
    z: f64,
    left: f64,
    right: f64,
    fx: f64,
    gain: f64,
    drift: f64,
    motor_tau: f64,
    brake_tau: f64,
    sensor: f64,
    turn_eff: f64,
}

impl Plant {
    fn new(rng: &mut Rng, case: &str) -> Self {
        let straight = matches!(
            case,
            "clean" | "noise" | "late" | "loaded" | "burst" | "slow_camera"
        );
        Self {
            x: if straight {
                0.0
            } else {
                rng.range(-0.040, 0.040)
            },
            // Initial ball centre is 1 m from the front edge. The optical
            // centre is assumed 11.5 cm farther back and on the axle.
            z: 1.115,
            left: 0.0,
            right: 0.0,
            fx: rng.range(535.0, 605.0),
            gain: rng.range(0.0085, 0.013),
            drift: if straight {
                0.0
            } else {
                rng.range(-0.018, 0.018)
            },
            motor_tau: rng.range(0.050, 0.125),
            brake_tau: rng.range(0.022, 0.080),
            sensor: rng.range(0.006, 0.020),
            turn_eff: rng.range(0.48, 0.85),
        }
    }

    fn advance(&mut self, action: Motion, dt: f64) {
        let cfg = config::get().motor;
        let forward = |u| {
            let pwm = f64::from(wheel_pwm(u, cfg.min_speed, cfg.speed_scale));
            // Static friction below 7 signed PWM points is hypothetical.
            pwm.signum() * (pwm.abs() - 7.0).max(0.0) * self.gain
        };
        let (left, right, tau) = match action {
            Motion::Brake => (0.0, 0.0, self.brake_tau),
            Motion::Standby => (0.0, 0.0, self.motor_tau * 1.5),
            Motion::Drive(l, r) => (
                forward(l) * (1.0 + self.drift),
                forward(r) * (1.0 - self.drift),
                self.motor_tau,
            ),
        };
        let dl = travel(&mut self.left, left, tau, dt);
        let dr = travel(&mut self.right, right, tau, dt);
        let distance = (dl + dr) * 0.5;
        let yaw = self.turn_eff * (dl - dr) / AXLE_M;
        // Integrate a differential-drive arc, then express the stationary
        // target in the new camera frame. Straight limit avoids cancellation.
        let (sin, cos) = yaw.sin_cos();
        let (dx, dz) = if yaw.abs() < 1e-7 {
            (distance * yaw * 0.5, distance)
        } else {
            (distance * (1.0 - cos) / yaw, distance * sin / yaw)
        };
        let (x, z) = (self.x - dx, self.z - dz);
        self.x = cos * x - sin * z;
        self.z = sin * x + cos * z;
    }

    fn area(&self) -> f64 {
        (self.fx * BALL_M / self.z).powi(2) / f64::from(W * H)
    }

    fn observation(&self, rng: &mut Rng, case: &str) -> (Vec<Detection>, f64) {
        let noise = if case == "clean" { 0.0 } else { 1.0 };
        let size = self.fx * BALL_M / self.z;
        let diameter = size * (1.0 + noise * 0.014 * rng.noise()) + noise * rng.noise();
        let x = 320.0 + self.fx * self.x / self.z + noise * rng.noise() * 4.5;
        let y = 213.0 + self.fx * 0.018 / self.z + noise * rng.noise() * 2.5;
        let left = (x - diameter * 0.5).max(0.0);
        let right = (x + diameter * 0.5).min(640.0);
        let top = (y - diameter * 0.5).max(0.0);
        let bottom = (y + diameter * 0.5).min(480.0);
        let mut ds = Vec::with_capacity(2);
        let hidden = case == "clutter" && rng.sample() < 0.04;
        if right > left && bottom > top && !hidden {
            ds.push(Detection {
                bbox: Box2d {
                    x: ((left + right) / 2.0) as f32,
                    y: ((top + bottom) / 2.0) as f32,
                    w: (right - left) as f32,
                    h: (bottom - top) as f32,
                },
                score: 0.91,
                ..Default::default()
            });
        }
        if case == "clutter" && rng.sample() < 0.07 {
            ds.push(Detection {
                bbox: Box2d {
                    x: 493.0,
                    y: 151.0,
                    w: 200.0,
                    h: 200.0,
                },
                score: 0.72,
                ..Default::default()
            });
        }
        (ds, size)
    }
}

fn travel(speed: &mut f64, target: f64, tau: f64, dt: f64) -> f64 {
    let prev = *speed;
    *speed = target + (prev - target) * (-dt / tau).exp();
    target * dt + (prev - *speed) * tau
}

fn trial(
    out: &mut impl Write,
    case: &str,
    seed: u64,
    mode: TrackingMode,
    lead_ms: u64,
    rig: Option<u64>,
    scheme: Option<(&str, cadence::Rule, u64)>,
) -> io::Result<()> {
    let mut rng = Rng(seed);
    let mut p = Plant::new(&mut rng, case);
    if let Some(key) = rig {
        brake_study::rig(&mut p, key);
    }
    let mut policy = Approach::new(mode).with_brake_lead(Duration::from_millis(lead_ms));
    let mut timer = scheme.map(|(_, rule, nominal)| cadence::Cadence::new(rule, nominal));
    let mut action = Motion::Standby;
    let mut t = 0.0;
    let mut brakes = 0u32;
    let mut turns = 0u32;
    let mut frames = 0u32;
    let mut stopped_at = None;
    let mut result = "timeout";
    while t < 12.0 {
        if p.z <= 0.110 || p.z > 2.0 || p.x.abs() > 1.5 {
            result = "outside";
            break;
        }
        let delay = match case {
            "late" => rng.range(0.043, 0.077),
            "loaded" => rng.range(0.070, 0.110),
            "burst" if frames % 7 < 2 => rng.range(0.055, 0.090),
            _ => rng.range(0.009, 0.023),
        };
        let period = if case == "slow_camera" {
            rng.range(0.070, 0.095)
        } else {
            rng.range(0.032, 0.059)
        }
        .max(p.sensor + delay + 0.003);
        let (boxes, _) = p.observation(&mut rng, case);
        let stamp = Duration::from_secs_f64(t + p.sensor);
        let latency = Duration::from_secs_f64(delay);
        if let Some(timer) = &mut timer {
            policy = policy.with_brake_lead(timer.preview(lead_ms, stamp, latency));
        }
        let decision = policy.step(stamp, latency, W, H, &boxes);
        p.advance(action, p.sensor + delay);
        if matches!(decision.motion, Motion::Brake) && matches!(action, Motion::Drive(_, _)) {
            brakes += 1;
            if p.area() >= 0.14 && stopped_at.is_none() {
                stopped_at = Some(p.z);
            }
        }
        if matches!(decision.motion, Motion::Drive(l, r) if l != r) {
            turns += 1;
        }
        action = decision.motion;
        frames += 1;
        if decision.outcome != Outcome::Approach {
            result = match decision.outcome {
                Outcome::RequestGrab => "grab",
                Outcome::RequestBackoff => "backoff",
                _ => "stale",
            };
            t += p.sensor + delay;
            break;
        }
        p.advance(action, period - p.sensor - delay);
        t += period;
    }
    let cfg = config::get();
    let area = p.area();
    let err = p.fx * p.x / p.z;
    let margin = f64::from(cfg.chassis.center_margin)
        * (1.0 + f64::from(cfg.chassis.margin_proximity_gain) * area)
        * f64::from(W)
        / f64::from(cfg.chassis.reference_frame_width);
    let centered = err.abs() <= margin;
    let band = area >= f64::from(cfg.grab.grab_area) && area < f64::from(cfg.grab.grab_area_max);
    let strict = (result == "grab" && centered && band) as u8;
    let mid_area = f64::from((cfg.grab.grab_area + cfg.grab.grab_area_max) * 0.5);
    let z_target = p.fx * BALL_M / (f64::from(W * H) * mid_area).sqrt();
    let label = scheme.map_or_else(|| format!("{mode:?}"), |(name, _, _)| name.to_owned());
    writeln!(out, "{case},{seed},{label},{lead_ms},{result},{strict},{t:.5},{frames},{area:.6},{err:.3},{:.3},{brakes},{turns},{:.3},{:.6},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5}",
        1000.0 * (p.z - z_target), p.fx, p.gain, p.drift, p.motor_tau, p.brake_tau,
        p.sensor, p.turn_eff, z_target, stopped_at.unwrap_or(0.0))
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let path = args.next().ok_or("expected config path")?;
    let count = args.next().ok_or("expected trials per scenario")?;
    if count == "samples" {
        let key = args.next().ok_or("expected simulated rig ID")?.parse()?;
        config::init(config::load_checked(Path::new(&path))?);
        if args.next().is_some() {
            return Err("too many arguments".into());
        }
        return Ok(brake_study::samples(
            io::BufWriter::new(io::stdout().lock()),
            key,
        )?);
    }
    let n: u64 = count.parse()?;
    let first: u64 = args.next().unwrap_or_else(|| "20261212".into()).parse()?;
    if !(1..=100_000).contains(&n) || first.checked_add(n).is_none() {
        return Err("invalid seed range".into());
    }
    let leads = args
        .next()
        .unwrap_or_else(|| "60,80,100,120,140".into())
        .split(',')
        .map(str::parse::<u64>)
        .collect::<Result<Vec<_>, _>>()?;
    if !leads.iter().all(|ms| (1..=180).contains(ms)) {
        return Err("lead out of bounds".into());
    }
    let rig = args.next().map(|s| s.parse::<u64>()).transpose()?;
    let nominal = args.next().map(|s| s.parse::<u64>()).transpose()?;
    if args.next().is_some() {
        return Err("too many arguments".into());
    }
    config::init(config::load_checked(Path::new(&path))?);
    let mut out = io::BufWriter::new(io::stdout().lock());
    writeln!(out, "case,seed,method,lead_ms,outcome,strict_band,time_s,frames,true_area,error_px,range_error_mm,brakes,turn_frames,fx,gain,drift,motor_tau,brake_tau,sensor_lag,turn_eff,target_m,first_brake_m")?;
    if let Some(us) = nominal {
        use cadence::Rule::*;
        if rig.is_none() || leads.len() != 1 || !(10_000..=150_000).contains(&us) {
            return Err("cadence benchmark expects one lead, rig and training period in us".into());
        }
        let ms = leads[0];
        for case in [
            "clean",
            "noise",
            "late",
            "drift",
            "clutter",
            "slow_camera",
            "loaded",
            "burst",
        ] {
            for seed in first..first + n {
                for (name, base, rule) in [
                    ("fixed80", 80, Fixed),
                    ("fixed100", 100, Fixed),
                    ("optical", ms, Fixed),
                    ("phase", ms, HalfPeriod),
                    ("floor", ms, DelayFloor),
                    ("both", ms, Combined),
                ] {
                    trial(
                        &mut out,
                        case,
                        seed,
                        TrackingMode::Kalman,
                        base,
                        rig,
                        Some((name, rule, us)),
                    )?;
                }
            }
        }
        return Ok(out.flush()?);
    }
    for case in ["clean", "noise", "late", "drift", "clutter"] {
        for seed in first..first + n {
            for mode in [TrackingMode::Off, TrackingMode::Kalman] {
                trial(&mut out, case, seed, mode, 0, rig, None)?;
            }
            for &lead in &leads {
                trial(&mut out, case, seed, TrackingMode::Kalman, lead, rig, None)?;
            }
        }
    }
    out.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_order_distance_matches_two_substeps() {
        let mut a = 0.31;
        let mut b = a;
        let d = travel(&mut a, 0.0, 0.063, 0.17);
        let split = travel(&mut b, 0.0, 0.063, 0.07) + travel(&mut b, 0.0, 0.063, 0.10);
        assert!((d - split).abs() < 1e-10);
        assert!((a - b).abs() < 1e-10);
    }

    #[test]
    fn positive_turn_moves_the_target_to_the_left_in_the_image() {
        let mut p = Plant::new(&mut Rng(1), "clean");
        p.advance(Motion::Drive(20, -20), 0.15);
        assert!(p.x < 0.0);
    }
}
