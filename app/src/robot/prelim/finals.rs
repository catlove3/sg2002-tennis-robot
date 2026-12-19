//! Map-free visual + dual-Kalman 10-ball race runner for SG2002 hardware.
//!
//! Replaces the static table-driven route (`33133.csv`) with live YOLO ball
//! detection, red bucket and brown carton segmentation, wheel odometry, a
//! multi-ball map with two fixed landmarks, and image-space Kalman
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
    car.brake()?;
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

// One I422 chroma sample per 4 x 2 pixels. On the supplied carton photo
// the flaps are around (U,V)=(108,138), the dark side (116,135) and
// the beige floor (121,130). Red and yellow fall outside this hue band.
fn scan_carton(
    pixels: &[u8],
    grid: &mut [u8],
    w: i32,
    h: i32,
    regions: &mut Vec<bucket::BucketResult>,
) {
    let width = w as usize;
    let n = (w * h) as usize;
    let (y, uv) = pixels.split_at(n);
    let (u, v) = uv.split_at(n / 2);
    let mask = &mut grid[..n / 8];
    for (row, line) in mask.chunks_exact_mut(width / 4).enumerate() {
        for (col, sample) in line.iter_mut().enumerate() {
            let i = row * width + col * 2;
            let du = 128 - i32::from(u[i]);
            let dv = i32::from(v[i]) - 128;
            *sample = u8::from(
                (32..=204).contains(&y[i * 2])
                    && dv >= 5
                    && du >= dv
                    && du * 2 <= dv * 7
                    && du + dv >= 16,
            );
        }
    }
    bucket::red_components(mask, w / 2, h / 2, w * h / 400, regions);
    regions.retain_mut(|r| {
        r.x *= 2;
        r.y *= 2;
        r.cx *= 2;
        r.cy *= 2;
        r.w *= 2;
        r.h *= 2;
        let fill = r.area_ratio * (w * h) as f32 / (r.w * r.h) as f32;
        fill >= 0.46 && r.w * 2 >= r.h && r.w <= 4 * r.h && r.y + r.h > h / 2
    });
}

pub(super) fn race(t: Tune, cfg: Config, start: Instant) -> io::Result<()> {
    println!("TEN_START field={FIELD} mode=visual-kalman balls={TARGET_BALLS} bin=start-right-red,start-left-carton");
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
        let mut ctrl = HuntController::new(t, cfg, TARGET_BALLS).with_carton();
        let mut carton_regions = Vec::new();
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
            scan_carton(
                &vision.frame.pixels,
                &mut vision.grid,
                image.w,
                image.h,
                &mut carton_regions,
            );
            let now = us(start);
            let counts = car.m.counts();
            let encoder_valid = counts.is_ok();
            let (ds, dyaw) = match counts {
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
                carton_regions: &carton_regions,
                encoder_valid,
                pose: odom.pose,
                speed: odom.speed,
                omega: odom.omega,
                step_ds: ds,
                step_dyaw: dyaw,
            };
            let previous_bins = [Some(ctrl.bin), ctrl.other];
            let previous_via = ctrl.via;
            let action = ctrl.step(&mut frame);
            if let Some(wp) = ctrl.via.filter(|_| previous_via.is_none()) {
                println!(
                    "TEN_VIA {now} x_mm={:.0} y_mm={:.0}",
                    wp.x * 1000.0,
                    wp.y * 1000.0
                );
            }
            odom.pose = frame.pose;
            for (before, after) in previous_bins.into_iter().zip([Some(ctrl.bin), ctrl.other]) {
                if let (Some(prev), Some(bin)) = (before, after) {
                    if !prev.confirmed && bin.confirmed {
                        println!(
                            "TEN_BIN_LOCK {now} forward_mm={:.0} left_mm={:.0} target={:?}",
                            bin.pos.x * 1000.0,
                            bin.pos.y * 1000.0,
                            bin.kind
                        );
                    }
                }
            }
            let phase_changed = ctrl.phase != last_phase;
            if phase_changed {
                if last_phase == Phase::PostDropBackoff && ctrl.phase == Phase::PostDropTurn {
                    // Fold arm back to ready ONLY after backing clear of the bucket rim.
                    if last_drop_pos
                        .take()
                        .is_some_and(|dp| (odom.pose.p - dp).norm() >= 0.10)
                    {
                        settle_wheels(&mut car, &mut odom, start)?;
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
                let visible = |kind| {
                    [Some(ctrl.bin), ctrl.other]
                        .into_iter()
                        .flatten()
                        .find(|b| b.kind == kind)
                        .and_then(|b| b.visible)
                };
                let (cx, a) =
                    visible(hunt::Target::Red).map_or((-1, 0.0), |r| (r.cx, r.area_ratio));
                if let Some(b) = visible(hunt::Target::Carton) {
                    println!("TEN_BOX {now} cx={} bottom={}", b.cx, b.y + b.h);
                }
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
                HuntAction::Brake => car.brake()?,
                HuntAction::Pick => {
                    let held = execute_pick(&mut car, &mut odom, cfg, t, start)?;
                    ctrl.after_pick(odom.pose, us(start), held);
                    if held {
                        let dest = ctrl.destination();
                        println!(
                            "TEN_ROUTE {} target={:?} range_mm={:.0} confirmed={}",
                            us(start),
                            ctrl.bin.kind,
                            (dest - odom.pose.p).norm() * 1000.0,
                            ctrl.bin.confirmed
                        );
                    }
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
    fn carton_samples_exclude_floor_chair_red_and_ball() {
        let n = 640 * 360;
        let mut image = vec![0u8; 2 * n];
        let mut grid = vec![0u8; n / 2];
        let mut regions = Vec::new();
        for (y, u, v, matched) in [
            (118, 108, 138, true),
            (58, 116, 135, true),
            (176, 121, 130, false),
            (201, 118, 128, false),
            (76, 85, 255, false),
            (214, 34, 126, false),
        ] {
            image[..n].fill(y);
            image[n..n + n / 2].fill(u);
            image[n + n / 2..].fill(v);
            scan_carton(&image, &mut grid, 640, 360, &mut regions);
            assert_eq!(!regions.is_empty(), matched);
        }
    }

    #[test]
    fn visual_kalman_preflight_accepts_valid_profile() {
        let t = Tune::parse(include_str!("../../../params.toml")).unwrap();
        let cfg = t.apply(Config::default());
        assert!(preflight(t, cfg).is_ok());
    }
}
