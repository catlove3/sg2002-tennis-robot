//! Dedicated one-metre qualifier. Fixed hardware paths from the supplied card.
//! Paired Wi-Fi can start one run, select boot mode or inspect the hardware.
mod plan;
mod finals;
mod boot_time;
mod settings;
#[cfg(test)]
mod tests;

use super::{install_signal_handlers, interruptible_wait, stop_requested};
use crate::{
    arm::Arm,
    bucket::{self, BucketResult},
    camera::{CameraFrame, UsbCamera},
    config::{self, Config},
    detector::Detection,
    motor::{wheel_pwm, ChassisProbe, Motor, MotorConfig},
    tpu::{InferTiming, InferenceConfig, YoloModel},
};
use plan::{Action, Odom, Plan, Travel, View};
use settings::Tune;
use std::{
    fs, io,
    path::Path,
    thread,
    time::{Duration, Instant},
};

const BASE: &str = "/root/phase2-inbox/";
const DRIVE: &str = "/dev/ttyS1";
const ARM: &str = "/dev/ttyS2";
const CAMERA: &str = "/dev/cvi-usb-camera0";

fn ensure(ok: bool, what: &'static str) -> io::Result<()> {
    if ok {
        Ok(())
    } else {
        Err(io::Error::other(what))
    }
}
fn us(start: Instant) -> u64 {
    start.elapsed().as_micros() as u64
}

pub fn entry() -> io::Result<()> {
    let start = Instant::now();
    let args: Vec<_> = std::env::args().skip(1).collect();
    let [flag] = args.as_slice() else {
        return Err(io::Error::other("expected one mode"));
    };
    let flag = flag.as_str();
    let base = Path::new(BASE);
    let path = if flag == "--check-stage" {
        "race.stage"
    } else {
        "race.toml"
    };
    let t = Tune::parse(&fs::read_to_string(base.join(path))?)?;
    let cfg = t.apply(config::load_checked(&base.join("pilot.toml")).map_err(io::Error::other)?);
    config::init(cfg);
    install_signal_handlers();
    match flag {
        "--check" | "--check-stage" => {
            fs::metadata(t.file())?;
            finals::preflight(t, cfg)?;
            println!(
                "R09_CONFIG model={} speed={} pickup={} bin={} turn={:?} count={} ten field={} rule={:?}",
                t.model,
                t.far,
                t.grab_milli,
                t.deposit_milli,
                cfg.grab.grab_turn_direction,
                cfg.grab.grab_turn_count, finals::FIELD, finals::RULE
            );
            Ok(())
        }
        "--probe" => {
            boot_time::report();
            let status = ChassisProbe::open(DRIVE)?.status()?;
            println!(
                "R09_BASE state={} rpm={:?} idle={}",
                status.state,
                status.rpm,
                status.idle()
            );
            let mut arm = Arm::open(ARM, 115200)?;
            let pulses = [0, 1, 2].map(|id| arm.query_position(id));
            println!("R09_ARM {pulses:?}");
            if pulses == [None; 3] {
                println!("NO_PRAD arm motion unverified");
            }
            Ok(())
        }
        "--look" => {
            let mut vision = Vision::open(t, start)?;
            let mut plan = Plan::new(t, cfg);
            for _ in 0..16 {
                let image = vision.next(false, true, || {
                    plan.camera_braked();
                    Ok(())
                })?;
                let v = image.view(us(start), Travel::default());
                let suggestion = plan.step(v);
                image.log(&plan, v, suggestion);
            }
            println!("R09_LOOK_DONE no_uart");
            Ok(())
        }
        "--once-race" => finals::race(t, cfg, start),
        "--once-approach" => {
            let mut vision = Vision::open(t, start)?;
            let race = false;
            let mut car = Car::open(t, cfg, start, race)?;
            println!("TRIAL_CLOCK unlimited");
            let result = run(&mut vision, &mut car, t, cfg, start, race);
            car.stop();
            result
        }
        _ => Err(io::Error::other("unsupported mode")),
    }
}

struct Vision {
    camera: UsbCamera,
    model: YoloModel,
    frame: CameraFrame,
    grid: Vec<u8>,
    red_regions: Vec<BucketResult>,
    t: Tune,
    start: Instant,
    dropped: u64,
}

// Wait stationary for a fresh frame on transient UVC errors. A real
// disconnect, failed brake or interrupt still ends the hardware operation.
fn fresh_capture(
    dropped: &mut u64,
    mut read: impl FnMut() -> io::Result<()>,
    mut brake: impl FnMut() -> io::Result<()>,
) -> io::Result<()> {
    let before = *dropped;
    let mut consecutive = 0u32;
    loop {
        match read() {
            Ok(()) => {
                if *dropped != before {
                    println!(
                        "CAPTURE_RECOVERED retries={} total={dropped}",
                        *dropped - before
                    );
                }
                return Ok(());
            }
            Err(e) => {
                let _ = brake();
                *dropped += 1;
                consecutive += 1;
                if (*dropped - before).is_power_of_two() {
                    println!("CAPTURE_BRAKE total={dropped} {e}");
                }
                if e.raw_os_error() == Some(19) || consecutive >= 50 {
                    return Err(e);
                }
                interruptible_wait(12);
                ensure(!stop_requested(), "interrupted during capture retry")?;
            }
        }
    }
}
struct Image {
    w: i32,
    h: i32,
    begin: u64,
    stamp: u64,
    timing: InferTiming,
    red_us: u64,
    boxes: Vec<Detection>,
    red: Option<BucketResult>,
}
impl Image {
    fn view(&self, now: u64, car: Travel) -> View<'_> {
        View {
            stamp: self.stamp,
            now,
            w: self.w,
            h: self.h,
            balls: &self.boxes,
            red: self.red,
            car,
        }
    }
    fn log(&self, plan: &Plan, v: View<'_>, action: Action) {
        let best = plan.estimate.and_then(|e| self.boxes.get(e.index));
        let (x, y, w, h, score) = best.map_or((0., 0., 0., 0., 0.), |d| {
            let b = d.bbox;
            (b.x, b.y, b.w, b.h, d.score)
        });
        let (cx, a) = self.red.map_or((-1, 0.), |r| (r.cx, r.area_ratio));
        let car = v.car;
        println!("F {} {} {} {} {} {} {} {} {} {:.1} {:.1} {:.1} {:.1} {:.3} {:.4} {:.4} {} {:.4} {} {} {:.0} {:.0} {:.1} {:.1} {:?}",
            self.stamp, v.now, self.stamp-self.begin, self.timing.preprocess_us,
            self.timing.forward_us,self.timing.postprocess_us,self.red_us,
            if plan.returning { "bin" } else { "ball" }, self.boxes.len(),
            x,y,w,h,score,plan.estimate.map_or(0.,|e| e.area),plan.preview,cx,a,
            car.rpm[0],car.rpm[1],car.pose.p.x*1000.,car.pose.p.y*1000.,
            car.pose.yaw.to_degrees(),plan.bin_error.to_degrees(),action);
    }
}
impl Vision {
    fn open(t: Tune, start: Instant) -> io::Result<Self> {
        // On this BSP the node is published at boot when the TPU probe passes.
        // RegisterModel aborts the process if it is absent. Return before the
        // vendor library, any pin changes or any commands to the chassis.
        ensure(
            Path::new("/dev/cvi-tpu0").try_exists()?,
            "missing /dev/cvi-tpu0",
        )?;
        // CVI stays on the control thread. Only camera open runs concurrently.
        let worker = thread::Builder::new()
            .stack_size(256 * 1024)
            .spawn(move || loop {
                match UsbCamera::open(CAMERA) {
                    // USB enumeration sometimes finishes after the startup hook.
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::NotFound | io::ErrorKind::NotConnected
                        ) && !stop_requested() =>
                    {
                        thread::sleep(Duration::from_millis(40));
                    }
                    result => break result.map(|cam| (cam, us(start))),
                }
            })?;
        let model = YoloModel::open(Path::new(t.file()));
        let loaded = us(start);
        let (camera, cam_time) = worker
            .join()
            .map_err(|_| io::Error::other("camera init thread"))??;
        let model = model.map_err(io::Error::other)?;
        let info = camera.info();
        ensure(
            info.width == 640 && matches!(info.height, 360 | 480),
            "camera size",
        )?;
        ensure(
            model.input_dimensions() == if t.model == 7 { (512, 384) } else { (640, 480) },
            "model input size",
        )?;
        println!(
            "INIT model={} width={} height={} camera_us={} model_us={}",
            t.model, info.width, info.height, cam_time, loaded
        );
        Ok(Self {
            camera,
            model,
            frame: CameraFrame::default(),
            grid: vec![0; 320 * info.height as usize],
            red_regions: Vec::new(),
            t,
            start,
            dropped: 0,
        })
    }

    fn next(
        &mut self,
        returning: bool,
        inspect: bool,
        brake: impl FnMut() -> io::Result<()>,
    ) -> io::Result<Image> {
        let begin = us(self.start);
        fresh_capture(
            &mut self.dropped,
            || self.camera.get_frame_into(&mut self.frame),
            brake,
        )?;
        self.infer_captured(begin, returning, inspect)
    }

    // Consume only a complete camera read. Inference errors must never be
    // mistaken for transient camera errors by the moving ten-ball adapter.
    fn infer_captured(&mut self, begin: u64, returning: bool, inspect: bool) -> io::Result<Image> {
        let stamp = us(self.start);
        let w = i32::from(self.frame.width);
        let h = i32::from(self.frame.height);
        let mut timing = InferTiming::default();
        let inference = InferenceConfig {
            confidence_threshold: self.t.score_milli as f32 / 1000.,
            ..Default::default()
        };
        let min_area = 400;
        // Red is out of view at the start. Avoid a full red pass on the
        // outward straight. On return skip the TPU altogether.
        let boxes = if returning {
            Vec::new()
        } else if self.t.model == 0 {
            self.model
                .infer_timed(&self.frame, inference, Some(&mut timing))
                .map_err(io::Error::other)?
        } else {
            #[cfg(any(target_arch = "riscv64", feature = "cmodel"))]
            {
                self.model
                    .infer_b08_raw(
                        &self.frame,
                        inference,
                        inspect.then_some(&mut self.grid),
                        &mut timing,
                    )
                    .map_err(io::Error::other)?
            }
            #[cfg(not(any(target_arch = "riscv64", feature = "cmodel")))]
            {
                return Err(io::Error::other("raw model requires CVI"));
            }
        };
        let b = us(self.start);
        let red = if returning || inspect {
            if returning || self.t.model == 0 {
                bucket::scan_red(&self.frame.pixels, &mut self.grid, w, h)?;
            }
            bucket::red_components(&self.grid, w, h, min_area, &mut self.red_regions)
        } else {
            self.red_regions.clear();
            None
        };
        let red_us = us(self.start) - b;
        Ok(Image {
            w,
            h,
            begin,
            stamp,
            timing,
            red_us,
            boxes,
            red,
        })
    }
}

struct Car {
    m: Motor,
    arm: Option<Arm>,
    odom: Odom,
    start: Instant,
}

impl Car {
    fn open(t: Tune, cfg: Config, start: Instant, race: bool) -> io::Result<Self> {
        let c = cfg.motor;
        let mut m = Motor::open_for_hunt(
            &MotorConfig {
                device: DRIVE.into(),
                speed_scale: c.speed_scale,
                min_speed: c.min_speed,
                ppr: c.ppr,
                pwm_freq: c.pwm_freq,
            },
            false,
        )?;
        m.supervise()?;
        m.brake();
        let arm = if race {
            Some(Arm::open(ARM, 115200)?)
        } else {
            None
        };
        let mut car = Self {
            m,
            arm,
            odom: Odom::new(t, c.ppr),
            start,
        };
        let _ = car.poll();
        Ok(car)
    }
    fn check(&self) -> io::Result<()> {
        ensure(!stop_requested(), "interrupted")
    }
    fn stop(&mut self) {
        self.m.brake();
        self.m.standby();
    }
    fn poll(&mut self) -> io::Result<()> {
        self.check()?;
        let a = us(self.start);
        if let Some(state) = self.m.sample_wheels() {
            let _ = self.odom.sample((a + us(self.start)) / 2, state.rpm);
        }
        self.check()
    }
    fn brake(&mut self) -> io::Result<()> {
        self.m.brake();
        self.check()
    }
    fn wait(&self, ms: u64) -> io::Result<()> {
        interruptible_wait(ms);
        self.check()
    }
    fn pulse(&mut self, l: i32, r: i32, ms: u64, gap: u64) -> io::Result<()> {
        self.check()?;
        let end = Instant::now() + Duration::from_millis(ms);
        while Instant::now() < end {
            self.m.drive(l, r);
            self.check()?;
            let left = end.saturating_duration_since(Instant::now());
            if left > Duration::from_millis(21) {
                self.poll()?;
            }
            thread::sleep(
                end.saturating_duration_since(Instant::now())
                    .min(Duration::from_millis(33)),
            );
        }
        self.brake()?;
        self.poll()?;
        self.wait(gap)?;
        self.poll()
    }
    fn arm(&mut self) -> io::Result<&mut Arm> {
        self.check()?;
        self.arm
            .as_mut()
            .ok_or_else(|| io::Error::other("no arm in approach mode"))
    }
    fn pick(&mut self, cfg: Config, t: Tune) -> io::Result<()> {
        self.brake()?;
        let g = cfg.grab;
        let a = cfg.arm;
        let (l, r) = super::grab_turn_wheels(g.grab_turn_speed, g.grab_turn_direction);
        for _ in 0..g.grab_turn_count {
            self.pulse(l, r, g.grab_turn_ms, g.grab_turn_gap_ms)?;
        }
        while !self.odom.now.stopped() {
            self.wait(10)?;
            self.poll()?;
        }
        self.odom.rest();
        println!(
            "REACH {} yaw={:.2}",
            us(self.start),
            self.odom.now.pose.yaw.to_degrees()
        );
        self.arm()?.set_angle(0, a.servo0_grab, t.down_ms);
        self.arm()?.set_angle(1, a.servo1_grab, t.down_ms);
        self.arm()?.set_angle(2, a.id2_angle_open, t.down_ms);
        self.wait((t.down_ms + t.pad_ms) as u64)?;
        println!("CLOSE {}", us(self.start));
        self.arm()?.set_angle(2, a.id2_angle_close, t.close_ms);
        self.wait((t.close_ms + t.pad_ms) as u64)?;
        println!("LIFT {}", us(self.start));
        self.arm()?.set_angle(0, a.servo0_lift, t.lift_ms);
        self.arm()?.set_angle(1, a.servo1_lift, t.lift_ms);
        self.wait((t.lift_ms + t.pad_ms) as u64)?;
        self.poll()
    }
    fn release(&mut self, cfg: Config, t: Tune) -> io::Result<()> {
        self.brake()?;
        let a = cfg.arm;
        self.arm()?.set_angle(2, a.id2_angle_open, t.open_ms);
        println!("OPEN {}", us(self.start));
        self.wait((t.open_ms + t.pad_ms) as u64)?;
        println!(
            "RELEASE_CYCLE {} verify_bottom_impact_in_video",
            us(self.start)
        );
        Ok(())
    }
}
impl Drop for Car {
    fn drop(&mut self) {
        self.m.brake();
    }
}

// The paired log reader accepts 2 MiB. Keep full telemetry for ordinary
// trials, then progressively sample routine frames during long waits. Never
// stop the controller or drop a pick, release or error for logging.
fn log_frame(index: u64, action: Action) -> bool {
    const FULL: u64 = 4096;
    index < FULL
        || !matches!(action, Action::Drive(..) | Action::Brake)
        || index.is_multiple_of(1u64 << (index.ilog2() - FULL.ilog2() + 5))
}

fn run(
    vision: &mut Vision,
    car: &mut Car,
    t: Tune,
    cfg: Config,
    start: Instant,
    race: bool,
) -> io::Result<()> {
    let mut plan = Plan::new(t, cfg);
    let mut preopened = false;
    let pwm = |v| wheel_pwm(v, cfg.motor.min_speed, cfg.motor.speed_scale);
    for (gear, input) in [
        ("far", t.far),
        ("mid", t.mid),
        ("near", t.near),
        ("reverse", -cfg.chassis.backward_speed),
        ("return_turn", t.return_turn),
        ("search", t.search),
        ("carry", t.carry),
        ("creep", t.creep),
        ("grab_turn", cfg.grab.grab_turn_speed),
    ] {
        println!("SPEED {gear} input={input} pwm={}", pwm(input));
    }
    let mut last_poll = 0;
    let mut index = 0u64;
    loop {
        car.check()?;
        let image = vision.next(plan.returning, false, || {
            car.brake()?;
            plan.camera_braked();
            car.poll()
        })?;
        if us(start) - last_poll >= 25_000 {
            car.poll()?;
            last_poll = us(start);
        }
        let view = image.view(us(start), car.odom.now);
        let action = plan.step(view);
        if race && !preopened && !plan.returning && matches!(action, Action::Drive(..)) {
            car.arm()?.grab_pos();
            preopened = true;
        }
        car.check()?;
        if let Action::Drive(l, r) = action {
            car.m.drive(l, r);
        } else {
            car.brake()?;
        }
        if index == 4096 {
            println!("TRACE_SAMPLED {} routine_frames_only", us(start));
        }
        if log_frame(index, action) {
            image.log(&plan, view, action);
        }
        index += 1;
        car.check()?;
        match action {
            Action::Drive(..) | Action::Brake => (),
            Action::Pick if !race => {
                println!("APPROACH_DONE {} no_arm", us(start));
                return Ok(());
            }
            Action::Pick => {
                car.pick(cfg, t)?;
                plan.after_pick();
            }
            Action::Release => return car.release(cfg, t),
        }
    }
}
