//! Map-free visual + dual-Kalman 10-ball race runner for SG2002 hardware
//! (universal single red bucket at any arena location, arbitrary robot start).
//!
//! Replaces static table-driven routes with live YOLO ball detection,
//! multi-region red-bucket segmentation, cumulative `GET_ENCODER` odometry,
//! self-adapting 2.4 m arena bounds, world-frame multi-ball + multi-hypothesis
//! single-red-bucket 2D Kalman tracking, controlled outbound chase, full-speed
//! straight-dash return, bucket-safe high-arm release, and optional Round-2
//! zero-recompile `/root/phase2-inbox/prior.toml` soft prior.
#[path = "hunt.rs"]
mod hunt;

use super::*;
use court_predict::geom::Point;
use hunt::{GRAB_REACH_M, DROP_REACH_M};
use hunt::{
    EncoderOdom, HuntAction, HuntController, Phase, PriorPlan, SensorFrame, TARGET_BALLS,
};
use tennis_route::course::Rule;

include!("release.rs");
const _: (&str, f64, fn(), Rule) = (CHART, RPM, install, RULE);

pub(super) fn preflight(t: Tune, cfg: Config) -> io::Result<()> {
    if cfg.motor.ppr == 0
        || cfg.motor.speed_scale <= 0
        || !(1..=100).contains(&t.far)
        || !(1..=100).contains(&t.carry)
        || !cfg.arm.angle_max.is_finite()
        || cfg.arm.pulse_max <= cfg.arm.pulse_min
    {
        return Err(io::Error::other("invalid hardware profile"));
    }
    Ok(())
}

fn angles(cfg: Config, raw: [i32; 3]) -> Option<[f32; 3]> {
    let a = cfg.arm;
    if raw.iter().any(|v| !(a.pulse_min..=a.pulse_max).contains(v)) {
        return None;
    }
    Some(raw.map(|v| (v - a.pulse_min) as f32 * a.angle_max / (a.pulse_max - a.pulse_min) as f32))
}

fn read_joints(car: &mut Car, cfg: Config) -> Option<[f32; 3]> {
    let arm = car.arm().ok()?;
    let mut raw = [0; 3];
    for (id, val) in raw.iter_mut().enumerate() {
        *val = arm.query_position(id as i32)?;
    }
    angles(cfg, raw)
}

// Flush userspace stdout buffer into /tmp/race.log (tmpfs) without stalling
// on SD card fsync or touching ext4 during an active race.
fn sync_race_log() {
    let _ = io::Write::flush(&mut io::stdout());
}

fn wait_arm(car: &Car, ms: u64) -> io::Result<()> {
    let start = Instant::now();
    sync_race_log();
    car.wait(ms.saturating_sub(start.elapsed().as_millis() as u64))
}

fn home_arm(car: &mut Car, cfg: Config, t: Tune, wait_ms: u64) -> io::Result<()> {
    let a = cfg.arm;
    let arm = car.arm()?;
    arm.set_angle(0, a.servo0_ready, t.lift_ms);
    arm.set_angle(1, a.servo1_ready, t.lift_ms);
    arm.set_angle(2, a.id2_angle_open, t.open_ms);
    car.wait(wait_ms)?;
    let target = [a.servo0_ready, a.servo1_ready, a.id2_angle_open];
    if let Some(actual) = read_joints(car, cfg) {
        println!("TEN_HOME target={target:?} actual={actual:?}");
    } else {
        println!("TEN_HOME target={target:?} actual=unreadable");
    }
    Ok(())
}

fn settle_wheels(car: &mut Car, odom: &mut EncoderOdom, start: Instant) -> io::Result<()> {
    car.brake()?;
    for _ in 0..6 {
        car.wait(20)?;
        if let Ok((_, counts)) = car.m.counts() {
            odom.observe(us(start), counts);
            if odom.stopped() {
                return Ok(());
            }
        }
    }
    Ok(())
}

fn execute_pick(
    car: &mut Car,
    odom: &mut EncoderOdom,
    cfg: Config,
    t: Tune,
    start: Instant,
) -> io::Result<bool> {
    settle_wheels(car, odom, start)?;
    let g = cfg.grab;
    let a = cfg.arm;
    let (l, r) = super::super::grab_turn_wheels(g.grab_turn_speed, g.grab_turn_direction);
    for _ in 0..g.grab_turn_count {
        car.pulse(l, r, g.grab_turn_ms, g.grab_turn_gap_ms)?;
    }
    settle_wheels(car, odom, start)?;
    println!(
        "REACH {} x={:.0} y={:.0} yaw={:.1}",
        us(start),
        odom.pose.p.x * 1000.0,
        odom.pose.p.y * 1000.0,
        odom.pose.yaw.to_degrees()
    );
    {
        let arm = car.arm()?;
        arm.set_angle(2, a.id2_angle_open, t.down_ms);
        arm.set_angle(0, a.servo0_grab, t.down_ms);
        arm.set_angle(1, a.servo1_grab, t.down_ms);
    }
    car.wait((t.down_ms + t.pad_ms) as u64)?;
    println!("CLOSE {}", us(start));
    car.arm()?.set_angle(2, a.id2_angle_close, t.close_ms);
    car.wait((t.close_ms + t.pad_ms) as u64)?;
    let closed = car.arm()?.query_position(2);
    println!("TEN_CLOSED {} pulse={closed:?}", us(start));
    println!("LIFT {}", us(start));
    {
        let arm = car.arm()?;
        arm.set_angle(0, a.servo0_lift, t.lift_ms);
        arm.set_angle(1, a.servo1_lift, t.lift_ms);
    }
    car.wait((t.lift_ms + t.pad_ms) as u64)?;
    // Retry ONLY when claw readback positively confirms empty jaw (`Missed`).
    // If UART readback is temporarily unreadable (`Unknown`), assume held and
    // proceed rather than throwing away a ball.
    let grip = crate::arm::verified_grip(car.arm()?.query_position(2), &a);
    println!("TEN_GRIP {} {grip:?}", us(start));
    sync_race_log();
    let held = !matches!(grip, crate::arm::GrabVerdict::Missed { .. });
    if !held {
        home_arm(car, cfg, t, (t.lift_ms.max(t.open_ms) + t.pad_ms) as u64)?;
    }
    if let Ok((_, counts)) = car.m.counts() {
        odom.sync_stationary(us(start), counts);
    }
    Ok(held)
}

fn execute_release(
    car: &mut Car,
    odom: &mut EncoderOdom,
    cfg: Config,
    t: Tune,
    start: Instant,
    deposited_after: u32,
) -> io::Result<()> {
    car.brake()?;
    car.wait(100)?;
    println!("OPEN {}", us(start));
    // Open the jaw high over the bucket, then lift shoulder servo0 ~14 deg
    // higher before backing out so the open claw can NEVER snag the bucket
    // rim or lift the front wheels off the floor.
    car.arm()?.set_angle(2, cfg.arm.id2_angle_open, t.open_ms);
    wait_arm(car, (t.open_ms + t.pad_ms) as u64)?;
    let clear_s0 = (cfg.arm.servo0_lift - 14.0).max(115.0);
    car.arm()?.set_angle(0, clear_s0, 260);
    wait_arm(car, 280)?;
    println!(
        "RELEASE_CYCLE {} ten={} verify_bottom_impact_in_video",
        us(start),
        deposited_after
    );
    if let Ok((_, counts)) = car.m.counts() {
        odom.sync_stationary(us(start), counts);
    }
    Ok(())
}

fn log_hunt_frame(index: u64, phase_changed: bool, action: HuntAction) -> bool {
    const FULL: u64 = 4096;
    phase_changed
        || index < FULL
        || !matches!(action, HuntAction::Drive(..) | HuntAction::Brake)
        || index.is_multiple_of(1u64 << (index.ilog2() - FULL.ilog2() + 5))
}

// Each trip stores the pickup, the drop, and the same drop after the
// odometry correction. The first drop anchors the next run's start frame.
#[derive(Default)]
struct RoundMap {
    trips: Vec<(Point, Point, Point)>,
}

impl RoundMap {
    fn encode(&self) -> String {
        use std::fmt::Write;
        let bin = self.trips[0].1;
        let mut prior = format!(
            "frame = robot\norder_weight = 0\nbin = {:.0}, {:.0}\n",
            bin.x * 1000.0, bin.y * 1000.0
        );
        let mut previous = bin;
        for &(pick, drop, corrected_drop) in &self.trips {
            // Estimate drift at pickup halfway between consecutive bucket visits.
            let ball = pick + bin - (previous + drop) * 0.5;
            writeln!(prior, "ball = {:.0}, {:.0}", ball.x * 1000.0, ball.y * 1000.0).unwrap();
            previous = corrected_drop;
        }
        format!("{prior:<512}")
    }

    fn save(&self, path: &Path) -> io::Result<()> {
        use std::io::Write;
        let mut file = fs::OpenOptions::new().write(true).open(path)?;
        file.write_all(self.encode().as_bytes())?;
        file.sync_all()?;
        drop(file);
        unsafe { libc::sync() };
        Ok(())
    }
}

fn load_runtime_prior() -> Option<PriorPlan> {
    let path = Path::new(BASE).join("prior.toml");
    let text = match fs::read_to_string(&path) {
        Ok(s) => s,
        Err(_) => {
            println!("TEN_PRIOR none");
            return None;
        }
    };
    let plan = PriorPlan::parse(&text);
    for w in &plan.warnings {
        println!("TEN_PRIOR_WARN {w}");
    }
    if plan.is_empty() {
        println!("TEN_PRIOR empty");
        return None;
    }
    println!(
        "TEN_PRIOR balls={} bin={:?} exact_arena={} order_m={:.2}",
        plan.balls.len(),
        plan.bin,
        plan.exact_arena.is_some(),
        plan.order_bonus_m.unwrap_or(0.65)
    );
    Some(plan)
}

pub(super) fn race(t: Tune, cfg: Config, start: Instant) -> io::Result<()> {
    println!(
        "TEN_START field={FIELD} mode=visual-kalman-single-red balls={TARGET_BALLS} bins=single-red"
    );
    sync_race_log();
    preflight(t, cfg)?;
    // Verify TPU device exists before spawning UART/arm bring-up so QEMU or
    // offline checks exit cleanly without touching chassis actuators.
    ensure(
        Path::new("/dev/cvi-tpu0").try_exists()?,
        "missing /dev/cvi-tpu0",
    )?;
    // Proven sequential bring-up on SG2002: open TPU + USB camera first, then
    // open motor/arm UARTs and home the arm so the 350 ms motor watchdog never
    // races against CPU-heavy model loading or USB enumeration.
    let mut vision = Vision::open(t, start)?;
    let mut car = Car::open(t, cfg, start, true)?;
    let home_wait_ms = (t.lift_ms.max(t.open_ms) + t.pad_ms) as u64;
    home_arm(&mut car, cfg, t, home_wait_ms)?;
    println!("TRIAL_CLOCK unlimited");

    let mut round = RoundMap::default();
    let run_result = (|| -> io::Result<(u32, u64)> {
        let mut odom = EncoderOdom::new(t, cfg.motor.ppr);
        if let Ok((_, counts)) = car.m.counts() {
            odom.observe(us(start), counts);
        }
        let mut ctrl = HuntController::new(t, cfg, TARGET_BALLS);
        if let Some(prior) = load_runtime_prior() {
            ctrl.apply_prior(&prior);
        }
        let mut last_phase = ctrl.phase;
        let mut pick = Point::default();
        let mut index = 0u64;

        loop {
            car.check()?;
            let skip_yolo = ctrl.skip_yolo_for_close_bin();
            let image = vision.next(skip_yolo, !skip_yolo, || {
                car.brake()?;
                ctrl.on_camera_braked();
                Ok(())
            })?;
            let now = us(start);
            let counts = car.m.counts();
            let encoder_valid = counts.is_ok();
            let (ds, dyaw) = match counts {
                Ok((_, counts)) => odom.observe(now, counts),
                Err(_) => (0.0, 0.0),
            };
            let frame = SensorFrame {
                stamp_us: image.stamp,
                now_us: now,
                w: image.w,
                h: image.h,
                balls: &image.boxes,
                red_regions: &vision.red_regions,
                encoder_valid,
                pose: odom.pose,
                speed: odom.speed,
                omega: odom.omega,
                step_ds: ds,
                step_dyaw: dyaw,
            };
            let prev_bin_conf = ctrl.bins.confirmed_pos().is_some();
            let prev_bin_anch = ctrl.bins.is_anchored();
            let action = ctrl.step(&frame);
            if let Some(p) = ctrl.bins.confirmed_pos() {
                if !prev_bin_conf || (!prev_bin_anch && ctrl.bins.is_anchored()) {
                    println!(
                        "TEN_BIN_LOCK {now} anchored={} forward_mm={:.0} left_mm={:.0}",
                        ctrl.bins.is_anchored(),
                        p.x * 1000.0,
                        p.y * 1000.0
                    );
                }
            }

            let phase_changed = ctrl.phase != last_phase;
            if phase_changed {
                if last_phase == Phase::PostDropBackoff && ctrl.phase == Phase::PostDropTurn {
                    // Always fold arm back to ready after backing clear of the bucket rim.
                    settle_wheels(&mut car, &mut odom, start)?;
                    home_arm(&mut car, cfg, t, (t.lift_ms + t.pad_ms) as u64)?;
                    if let Ok((_, counts)) = car.m.counts() {
                        odom.sync_stationary(us(start), counts);
                    }
                }
                let bp = ctrl.active_bin_goal().unwrap_or_default();
                let bin_conf = ctrl.bins.confirmed_pos().is_some();
                println!(
                    "TEN_PHASE {} {:?}->{:?} dep={}/{} map={}({}c) bin=({:.2},{:.2},conf={},anch={})",
                    now,
                    last_phase,
                    ctrl.phase,
                    ctrl.deposited,
                    TARGET_BALLS,
                    ctrl.balls.active_count(),
                    ctrl.balls.confirmed_count(),
                    bp.x,
                    bp.y,
                    bin_conf,
                    ctrl.bins.is_anchored()
                );
                last_phase = ctrl.phase;
            }
            if index == 4096 {
                println!("TRACE_SAMPLED {} routine_frames_only", now);
            }
            if log_hunt_frame(index, phase_changed, action) {
                let (cx, a) = ctrl.active_red().map_or((-1, 0.0), |r| (r.cx, r.area_ratio));
                let bin_tag = if ctrl.bins.is_anchored() {
                    'A'
                } else if ctrl.bins.confirmed_pos().is_some() {
                    'C'
                } else if ctrl.active_bin_goal().is_some() {
                    'P'
                } else {
                    '?'
                };
                println!(
                    "H {} {:?} {}/{} n={} map={} bin={bin_tag} red=({},{:.3}) pose=({:.0},{:.0},{:.1}) v={:.2} w={:.2} {:?}",
                    now,
                    ctrl.phase,
                    ctrl.deposited,
                    TARGET_BALLS,
                    image.boxes.len(),
                    ctrl.balls.active_count(),
                    cx,
                    a,
                    odom.pose.p.x * 1000.0,
                    odom.pose.p.y * 1000.0,
                    odom.pose.yaw.to_degrees(),
                    odom.speed,
                    odom.omega,
                    action
                );
            }
            index += 1;
            car.check()?;

            match action {
                HuntAction::Drive(l, r) => {
                    let scale = ctrl.drive_scale(l, r, odom.pose);
                    car.m.drive_scaled(l, r, scale);
                }
                HuntAction::Brake => car.brake()?,
                HuntAction::Pick => {
                    let held = execute_pick(&mut car, &mut odom, cfg, t, start)?;
                    ctrl.after_pick(odom.pose, us(start), held);
                    if held {
                        pick = odom.pose.p + Point::polar(GRAB_REACH_M, odom.pose.yaw);
                        if let Some(dest) = ctrl.active_bin_goal() {
                            println!(
                                "TEN_ROUTE {} range_mm={:.0} confirmed={} anchored={}",
                                us(start),
                                (dest - odom.pose.p).norm() * 1000.0,
                                ctrl.bins.confirmed_pos().is_some(),
                                ctrl.bins.is_anchored()
                            );
                        } else {
                            println!("TEN_ROUTE {} scan_360=true", us(start));
                        }
                    }
                    last_phase = ctrl.phase;
                }
                HuntAction::Release => {
                    let next_dep = ctrl.deposited + 1;
                    execute_release(&mut car, &mut odom, cfg, t, start, next_dep)?;
                    let drop = odom.pose.p + Point::polar(DROP_REACH_M, odom.pose.yaw);
                    let shift = ctrl.after_release(odom.pose, us(start));
                    odom.correct_position(shift);
                    round.trips.push((pick, drop, drop + shift));
                    last_phase = ctrl.phase;
                    if ctrl.phase == Phase::Complete {
                        return Ok((ctrl.deposited, index));
                    }
                }
                HuntAction::Done => return Ok((ctrl.deposited, index)),
            }
        }
    })();

    car.stop();
    let (deposited, frames) = run_result?;
    round.save(&Path::new(BASE).join("prior.toml"))?;
    println!("TEN_SAVED balls={}", round.trips.len());
    println!(
        "TEN_DONE {} actions={} deposited={}/{} frames={}",
        us(start),
        deposited,
        deposited,
        TARGET_BALLS,
        frames
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn next_boot_reads_the_last_round_in_robot_coordinates() {
        let mut round = RoundMap::default();
        for i in 0..10 {
            let drop = Point::new(0.0, 1.0 + 0.02 * i as f64);
            round.trips.push((Point::new(0.5 + 0.1 * i as f64, 0.0), drop, drop));
        }
        let bytes = round.encode();
        assert_eq!(bytes.len(), 512);
        let plan = PriorPlan::parse(&bytes);
        assert!(plan.warnings.is_empty());
        assert_eq!(plan.balls.len(), 10);
        assert_eq!(plan.order_bonus_m, Some(0.0));
        assert!((plan.bin.unwrap().y - 1.0).abs() < 1e-6);
        assert!((plan.balls[0].pos.x - 0.5).abs() < 1e-6);
        assert!((plan.balls[1].pos.y + 0.01).abs() < 1e-6);
    }

    #[test]
    fn visual_kalman_preflight_accepts_valid_profile() {
        let t = Tune::parse(include_str!("../../../params.toml")).unwrap();
        let cfg = t.apply(Config::default());
        assert!(preflight(t, cfg).is_ok());
    }
}
