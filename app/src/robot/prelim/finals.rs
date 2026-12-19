//! Map-free visual + dual-Kalman 10-ball race runner for SG2002 hardware.
//!
//! Replaces the static table-driven route (`33133.csv`) with live YOLO ball
//! detection, red-bucket segmentation, cumulative `GET_ENCODER` odometry, a
//! multi-ball map with a fixed observed bucket, and image-space Kalman
//! visual servoing (`hunt.rs`). Compatible with `race.toml`, `pilot.toml`,
//! `pit.py`, and `--check` / `--probe` / `--look` / `--once-race`.
#[path = "hunt.rs"]
mod hunt;

use super::*;
use hunt::{EncoderOdom, HuntAction, HuntController, Phase, SensorFrame, TARGET_BALLS};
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

// The launcher redirects stdout to race.log. StarryOS writes a cached
// file and its ext4 metadata on fsync. No file is reopened or truncated.
fn sync_race_log() {
    // SAFETY: fsync uses an integer descriptor and borrows no Rust memory.
    unsafe {
        libc::fsync(libc::STDOUT_FILENO);
    }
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

fn wait_for_stop(car: &mut Car, odom: &mut EncoderOdom, start: Instant) -> io::Result<()> {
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
    wait_for_stop(car, odom, start)?;
    let g = cfg.grab;
    let a = cfg.arm;
    let (l, r) = super::super::grab_turn_wheels(g.grab_turn_speed, g.grab_turn_direction);
    for _ in 0..g.grab_turn_count {
        car.pulse(l, r, g.grab_turn_ms, g.grab_turn_gap_ms)?;
    }
    wait_for_stop(car, odom, start)?;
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
    let grip = crate::arm::verified_grip(car.arm()?.query_position(2), &a);
    println!("TEN_GRIP {} {grip:?}", us(start));
    sync_race_log();
    let held = matches!(grip, crate::arm::GrabVerdict::Held { .. });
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
    println!("OPEN {}", us(start));
    // Only open the jaw while over the bucket: keep servo0/servo1 raised at the
    // lift pose so bending toward servo1_ready never sweeps into the bucket rim.
    car.arm()?.set_angle(2, cfg.arm.id2_angle_open, t.open_ms);
    wait_arm(car, (t.open_ms + t.pad_ms) as u64)?;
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

pub(super) fn race(t: Tune, cfg: Config, start: Instant) -> io::Result<()> {
    println!("TEN_START field={FIELD} mode=visual-kalman balls={TARGET_BALLS} bin=start-right");
    sync_race_log();
    preflight(t, cfg)?;
    let mut vision = Vision::open(t, start)?;
    let mut car = Car::open(t, cfg, start, true)?;
    println!("TRIAL_CLOCK unlimited");

    let run_result = (|| -> io::Result<(u32, u64)> {
        home_arm(
            &mut car,
            cfg,
            t,
            (t.lift_ms.max(t.open_ms) + t.pad_ms) as u64,
        )?;
        let mut odom = EncoderOdom::new(t, cfg.motor.ppr);
        if let Ok((_, counts)) = car.m.counts() {
            odom.observe(us(start), counts);
        }
        let mut ctrl = HuntController::new(t, cfg, TARGET_BALLS);
        let mut last_phase = ctrl.phase;
        let mut last_drop_pos: Option<court_predict::geom::Point> = None;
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
            let (ds, dyaw) = match car.m.counts() {
                Ok((_, counts)) => odom.observe(now, counts),
                Err(_) => (0.0, 0.0),
            };
            let mut frame = SensorFrame {
                stamp_us: image.stamp,
                now_us: now,
                w: image.w,
                h: image.h,
                balls: &image.boxes,
                red_regions: &vision.red_regions,
                pose: odom.pose,
                speed: odom.speed,
                omega: odom.omega,
                step_ds: ds,
                step_dyaw: dyaw,
            };
            let was_confirmed = ctrl.bin.confirmed;
            let previous_via = ctrl.via;
            let action = ctrl.step(&mut frame);
            // Send the brake before writing a frame or phase change to the card.
            if matches!(
                action,
                HuntAction::Brake | HuntAction::Pick | HuntAction::Release
            ) {
                car.brake()?;
            }
            if let Some(wp) = ctrl.via.filter(|_| previous_via.is_none()) {
                println!(
                    "TEN_VIA {now} x_mm={:.0} y_mm={:.0}",
                    wp.x * 1000.0,
                    wp.y * 1000.0
                );
            }
            odom.pose = frame.pose;
            if !was_confirmed && ctrl.bin.confirmed {
                println!(
                    "TEN_BIN_LOCK {} forward_mm={:.0} left_mm={:.0}",
                    now,
                    ctrl.bin.pos.x * 1000.0,
                    ctrl.bin.pos.y * 1000.0
                );
            }
            let phase_changed = ctrl.phase != last_phase;
            if phase_changed {
                if last_phase == Phase::PostDropBackoff && ctrl.phase == Phase::PostDropTurn {
                    // Fold arm back to ready ONLY after backing clear of the bucket rim.
                    if last_drop_pos
                        .take()
                        .is_some_and(|dp| (odom.pose.p - dp).norm() >= 0.10)
                    {
                        wait_for_stop(&mut car, &mut odom, start)?;
                        home_arm(&mut car, cfg, t, (t.lift_ms + t.pad_ms) as u64)?;
                        if let Ok((_, counts)) = car.m.counts() {
                            odom.sync_stationary(us(start), counts);
                        }
                    }
                }
                println!(
                    "TEN_PHASE {} {:?}->{:?} dep={}/{} map={}({}c) bin=({:.2},{:.2},conf={})",
                    now,
                    last_phase,
                    ctrl.phase,
                    ctrl.deposited,
                    TARGET_BALLS,
                    ctrl.balls.active_count(),
                    ctrl.balls.confirmed_count(),
                    ctrl.bin.pos.x,
                    ctrl.bin.pos.y,
                    ctrl.bin.confirmed
                );
                last_phase = ctrl.phase;
            }
            if index == 4096 {
                println!("TRACE_SAMPLED {} routine_frames_only", now);
            }
            if log_hunt_frame(index, phase_changed, action) {
                let (cx, a) = ctrl.bin.visible.map_or((-1, 0.0), |r| (r.cx, r.area_ratio));
                println!(
                    "H {} {:?} {}/{} n={} map={} red=({},{:.3}) pose=({:.0},{:.0},{:.1}) v={:.2} w={:.2} {:?}",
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
                if ctrl.phase == Phase::ChaseBall
                    && (image.boxes.len() > 1 || action == HuntAction::Pick)
                {
                    if let Some(e) = ctrl.estimate {
                        println!("TEN_AIM {now} cx={:.0} area={:.3}", e.cx, e.area);
                    }
                }
            }
            index += 1;
            car.check()?;

            match action {
                HuntAction::Drive(l, r) => car.m.drive_scaled(l, r, ctrl.drive_scale(l, r)),
                HuntAction::Brake => {}
                HuntAction::Pick => {
                    let held = execute_pick(&mut car, &mut odom, cfg, t, start)?;
                    ctrl.after_pick(odom.pose, us(start), held);
                    last_phase = ctrl.phase;
                }
                HuntAction::Release => {
                    let next_dep = ctrl.deposited + 1;
                    execute_release(&mut car, &mut odom, cfg, t, start, next_dep)?;
                    let shift = ctrl.after_release(odom.pose, us(start));
                    odom.correct_position(shift);
                    last_drop_pos = Some(odom.pose.p);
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
    fn visual_kalman_preflight_accepts_valid_profile() {
        let t = Tune::parse(include_str!("../../../params.toml")).unwrap();
        let cfg = t.apply(Config::default());
        assert!(preflight(t, cfg).is_ok());
    }
}
