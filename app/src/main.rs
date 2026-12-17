use akars::arm::Arm;
use akars::camera::UsbCamera;
use akars::config::{self, DEFAULT_CONFIG_PATH};
use akars::motor::{Motor, MotorConfig};
use akars::robot::{
    install_signal_handlers, run_brake_test, run_tennis_hunter, BrakeTest, CircleMode, RobotConfig,
};
use akars::tpu::{open_model, InferenceConfig};
use akars::tracking::TrackingMode;
use akars::web::{serve, WebConfig};
use std::env;
use std::net::SocketAddr;
use std::path::PathBuf;

mod diagnostics;

#[derive(Debug)]
struct Cli {
    model: PathBuf,
    camera: String,
    motor: String,
    arm: String,
    frames: Option<u64>,
    time_limit: Option<std::time::Duration>,
    require_motor_ack: bool,
    require_grip: bool,
    wheel_status: bool,
    brake_test: Option<BrakeTest>,
    direct_input: bool,
    vision_only: bool,
    single_ball: bool,
    trace: Option<PathBuf>,
    tracking: TrackingMode,
    circle: CircleMode,
    brake_lead_ms: u64,
    classes: i32,
    conf: f32,
    iou: f32,
    config: PathBuf,
}

/// Arguments for the standalone TPU inference test: run a model on a single
/// image file and write an annotated result image.
#[derive(Debug)]
struct DetectCli {
    model: PathBuf,
    input: PathBuf,
    output: PathBuf,
    classes: i32,
    conf: f32,
    iou: f32,
}

/// Arguments for the camera capture test: grab a single frame and save it,
/// discarding the first few frames so the sensor's exposure/white-balance can
/// settle (warm up).
#[derive(Debug)]
struct CaptureCli {
    camera: String,
    output: PathBuf,
    config: Option<PathBuf>,
    warmup: u32,
    /// `--bucket`:额外跑一遍桶色检测,用来对着真桶标定颜色/距离,不用开整车。
    bucket: bool,
}

/// Arguments for manual arm debugging: set all three servo angles directly.
#[derive(Debug)]
struct ArmTestCli {
    arm: String,
    servo0: f32,
    servo1: f32,
    servo2: f32,
    time_ms: i32,
    config: PathBuf,
}

/// Arguments for the direct chassis test: drive/brake/reverse phases through
/// the same `Motor::open` handshake the hunter uses, so wheel direction can
/// be observed without the camera/TPU pipeline.
#[derive(Debug)]
struct MotorTestCli {
    motor: String,
    speed: i32,
    config: PathBuf,
}

#[derive(Debug)]
enum Command {
    Hunt(Cli),
    Probe(diagnostics::Probe),
    BucketScan(diagnostics::BucketScan),
    CheckConfig(PathBuf),
    Serve(WebConfig),
    Detect(DetectCli),
    Capture(CaptureCli),
    ArmTest(ArmTestCli),
    MotorTest(MotorTestCli),
}

impl Default for Cli {
    fn default() -> Self {
        Self {
            model: PathBuf::new(),
            camera: "/dev/cvi-usb-camera0".to_string(),
            motor: "/dev/ttyS3".to_string(),
            arm: "/dev/ttyS2".to_string(),
            frames: None,
            time_limit: None,
            require_motor_ack: false,
            require_grip: false,
            wheel_status: false,
            brake_test: None,
            direct_input: false,
            vision_only: false,
            single_ball: false,
            trace: None,
            tracking: TrackingMode::Off,
            circle: CircleMode::Off,
            brake_lead_ms: 0,
            classes: 1,
            conf: 0.5,
            iou: 0.5,
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
        }
    }
}

impl Default for DetectCli {
    fn default() -> Self {
        Self {
            model: PathBuf::new(),
            input: PathBuf::new(),
            output: PathBuf::from("detect_out.jpg"),
            classes: 1,
            conf: 0.5,
            iou: 0.5,
        }
    }
}

impl Default for CaptureCli {
    fn default() -> Self {
        Self {
            camera: "/dev/cvi-usb-camera0".to_string(),
            output: PathBuf::from("capture.jpg"),
            config: None,
            warmup: 30,
            bucket: false,
        }
    }
}

impl Default for ArmTestCli {
    fn default() -> Self {
        Self {
            arm: "/dev/ttyS2".to_string(),
            servo0: 0.0,
            servo1: 0.0,
            servo2: 0.0,
            time_ms: 1000,
            config: PathBuf::from(DEFAULT_CONFIG_PATH),
        }
    }
}

fn main() {
    let command = match parse_cli(env::args().skip(1)) {
        Ok(command) => command,
        Err(message) => {
            eprintln!("{message}");
            print_usage();
            std::process::exit(2);
        }
    };

    match command {
        Command::Hunt(cli) => {
            install_signal_handlers();
            if let Err(e) = run_hunt(cli) {
                eprintln!("[hunt] {e}");
                std::process::exit(1);
            }
        }
        Command::CheckConfig(path) => {
            let c = read_calibration(&path);
            println!("valid {}: grab {}..{} dwell={}ms turn={:?} reverse={} bucket={:?} enabled={} motor_scale={}",
                path.display(), c.grab.grab_area, c.grab.grab_area_max, c.grab.grab_confirm_ms,
                c.grab.grab_turn_direction, c.chassis.turn_reverse, c.bucket.bucket_color,
                c.bucket.chase_bucket, c.motor.speed_scale);
            println!(
                "grip_verify={} release_verify={} brake_area={} deposit_area={}",
                c.arm.grab_verify,
                c.bucket.verify_deposit,
                c.bucket.area_brake,
                c.bucket.area_deposit
            );
        }
        Command::Probe(probe) => {
            install_signal_handlers();
            if let Err(e) = probe.run() {
                eprintln!("[probe] {e}");
                std::process::exit(1);
            }
        }
        Command::BucketScan(scan) => {
            install_signal_handlers();
            if let Err(e) = scan.run() {
                eprintln!("[bucket-scan] {e}");
                std::process::exit(1);
            }
        }
        Command::Serve(web) => {
            config::init(if web.mock {
                config::load(&web.config_path)
            } else {
                read_calibration(&web.config_path)
            });
            let runtime = tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()
                .expect("failed to build tokio runtime");
            if let Err(err) = runtime.block_on(serve(web)) {
                eprintln!("[web] server failed: {err}");
                std::process::exit(1);
            }
        }
        Command::Detect(cli) => run_detect(cli),
        Command::Capture(cli) => run_capture(cli),
        Command::ArmTest(cli) => run_armtest(cli),
        Command::MotorTest(cli) => run_motortest(cli),
    }
}

fn run_armtest(cli: ArmTestCli) {
    config::init(read_calibration(&cli.config));
    let mut arm = match Arm::open(&cli.arm, 115200) {
        Ok(arm) => arm,
        Err(err) => {
            eprintln!("[armtest] failed to open {}: {err}", cli.arm);
            std::process::exit(1);
        }
    };

    let time_ms = cli.time_ms;
    arm.set_angle(0, cli.servo0, time_ms);
    arm.set_angle(1, cli.servo1, time_ms);
    arm.set_angle(2, cli.servo2, time_ms);

    eprintln!(
        "[armtest] sent: servo0={:.1} servo1={:.1} servo2={:.1} time_ms={}",
        cli.servo0, cli.servo1, cli.servo2, time_ms
    );
}

fn run_motortest(cli: MotorTestCli) {
    use std::time::{Duration, Instant};

    config::init(read_calibration(&cli.config));
    let motor_file = config::get().motor;
    let motor_config = MotorConfig {
        device: cli.motor.clone(),
        speed_scale: motor_file.speed_scale,
        min_speed: motor_file.min_speed,
        ppr: motor_file.ppr,
        pwm_freq: motor_file.pwm_freq,
    };
    let mut motor = match Motor::open(&motor_config) {
        Ok(motor) => motor,
        Err(err) => {
            eprintln!("[motortest] failed to open {}: {err}", cli.motor);
            std::process::exit(1);
        }
    };

    let speed = cli.speed;
    // 每 100ms 重发目标转速(与主循环同模式):ESP32 锁存目标值,重发只是保险,
    // 同时避开“发一次就被看门狗/自动复位吐掉”的歧义。相位名先打出来,方便
    // 盯轮子的人对齐时间轴报现象。
    let phases: [(&str, Duration); 4] = [
        ("FORWARD", Duration::from_secs(2)),
        ("BRAKE", Duration::from_secs(1)),
        ("BACKWARD", Duration::from_secs(2)),
        ("STOP", Duration::from_millis(300)),
    ];
    for (label, dur) in phases {
        eprintln!(
            "[motortest] PHASE_{label} speed={speed} for {}ms",
            dur.as_millis()
        );
        let until = Instant::now() + dur;
        while Instant::now() < until {
            match label {
                "FORWARD" => motor.drive(speed, speed),
                "BRAKE" => motor.brake(),
                "BACKWARD" => motor.drive(-speed, -speed),
                _ => motor.standby(),
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    }
    eprintln!("[motortest] done; sending CMD_RESET via drop");
}

fn parse_motortest_cli(args: impl Iterator<Item = String>) -> Result<MotorTestCli, String> {
    let mut cli = MotorTestCli {
        motor: "/dev/ttyS1".to_string(),
        speed: 20,
        config: PathBuf::from(DEFAULT_CONFIG_PATH),
    };
    let mut args = args.peekable();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_motortest_usage();
                std::process::exit(0);
            }
            "--motor" => cli.motor = take_value(&mut args, "--motor")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--speed" => {
                cli.speed = take_value(&mut args, "--speed")?
                    .parse()
                    .map_err(|_| "--speed expects an integer (1..100)".to_string())?;
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown motortest option: {value}"));
            }
            value => return Err(format!("unexpected motortest argument: {value}")),
        }
    }
    if !(1..=100).contains(&cli.speed) {
        return Err("--speed must be in 1..100".into());
    }
    Ok(cli)
}

fn print_motortest_usage() {
    eprintln!(
        "Usage: akars motortest [--motor DEV] [--speed N] [--config PATH]\n\nRuns timed drive/brake/reverse phases straight through the motor protocol\nso wheel direction can be observed with the car lifted. The car MOVES if\nit is on the ground: lift the wheels first.\n\nDefaults:\n  --motor /dev/ttyS1\n  --speed 20\n  --config /root/akars.toml"
    );
}

fn read_calibration(path: &std::path::Path) -> config::Config {
    config::load_checked(path).unwrap_or_else(|e| {
        eprintln!("[config] {e}");
        std::process::exit(2);
    })
}

fn run_hunt(cli: Cli) -> Result<(), Box<dyn std::error::Error>> {
    if !cli.vision_only {
        let cfg = config::load_checked(&cli.config)?;
        if let Some(test) = cli.brake_test {
            test.validate(&cfg)?;
        }
        if cli.require_grip && !cfg.arm.grab_verify {
            return Err("--require-grip needs [arm] grab_verify = true".into());
        }
        if cli.single_ball && (!cfg.bucket.chase_bucket || env::var_os("AKARS_NO_BUCKET").is_some())
        {
            return Err("--single-ball requires an enabled bucket".into());
        }
        config::init(cfg);
    }
    let camera = UsbCamera::open(&cli.camera).map_err(|e| format!("camera {}: {e}", cli.camera))?;
    let info = camera.info();
    eprintln!(
        "[camera] {} {}x{} format={}",
        cli.camera, info.width, info.height, info.format
    );
    let model =
        open_model(&cli.model).map_err(|e| format!("model {}: {e}", cli.model.display()))?;
    let robot_config = RobotConfig {
        inference: InferenceConfig {
            classes_num: cli.classes,
            confidence_threshold: cli.conf,
            iou_threshold: cli.iou,
        },
        frames: cli.frames,
        time_limit: cli.time_limit,
        direct_input: cli.direct_input,
        single_ball: cli.single_ball,
        require_grip: cli.require_grip,
        wheel_status: cli.wheel_status,
        bucket_scan: false,
        brake_test: cli.brake_test,
        trace: cli.trace,
        tracking: cli.tracking,
        circle: cli.circle,
        brake_lead_ms: cli.brake_lead_ms,
    };
    let actuators = if cli.vision_only {
        eprintln!("[hunt] vision only, no UART or pinmux access");
        None
    } else {
        let c = config::get().motor;
        eprintln!(
            "[hunt] motor={} arm={} tracking={:?} single_ball={}",
            cli.motor,
            if cli.brake_test.is_some() {
                "disabled"
            } else {
                &cli.arm
            },
            cli.tracking,
            cli.single_ball
        );
        let mut motor = Motor::open_for_hunt(
            &MotorConfig {
                device: cli.motor,
                speed_scale: c.speed_scale,
                min_speed: c.min_speed,
                ppr: c.ppr,
                pwm_freq: c.pwm_freq,
            },
            cli.require_motor_ack,
        )?;
        motor.supervise()?;
        if cli.brake_test.is_some() {
            run_brake_test(camera, model, motor, robot_config)?;
            return Ok(());
        }
        let arm = Arm::open(&cli.arm, 115200)?;
        Some((motor, arm))
    };
    run_tennis_hunter(camera, model, actuators, robot_config)?;
    Ok(())
}

fn run_detect(cli: DetectCli) {
    let image = match std::fs::read(&cli.input) {
        Ok(bytes) => bytes,
        Err(err) => {
            eprintln!("[detect] failed to read {}: {err}", cli.input.display());
            std::process::exit(1);
        }
    };

    let mut model = match open_model(&cli.model) {
        Ok(model) => model,
        Err(err) => {
            eprintln!("[tpu] failed to open model {}: {err}", cli.model.display());
            std::process::exit(1);
        }
    };

    let (width, height) = model.input_dimensions();
    eprintln!(
        "[detect] tensor {}x{} {:?}",
        width,
        height,
        model.input_format()
    );
    let config = InferenceConfig {
        classes_num: cli.classes,
        confidence_threshold: cli.conf,
        iou_threshold: cli.iou,
    };

    match model.detect_image(&image, &cli.output, config) {
        Ok(detections) => {
            eprintln!(
                "[detect] {} detection(s) on {}",
                detections.len(),
                cli.input.display()
            );
            for (i, d) in detections.iter().enumerate() {
                eprintln!(
                    "  #{i} class={} score={:.3} box=(cx={:.1}, cy={:.1}, w={:.1}, h={:.1})",
                    d.cls, d.score, d.bbox.x, d.bbox.y, d.bbox.w, d.bbox.h
                );
            }
            eprintln!(
                "[detect] annotated image written to {}",
                cli.output.display()
            );
        }
        Err(err) => {
            eprintln!("[detect] inference failed: {err}");
            std::process::exit(1);
        }
    }
}

fn run_capture(cli: CaptureCli) {
    // 桶色/最小面积的标定同样要看到调好的配置:否则 `capture --bucket` 打出来的
    // 判据和整车实际用的对不上。板端默认路径与其它子命令一致。
    config::init(match cli.config {
        Some(path) => read_calibration(&path),
        None => config::load(std::path::Path::new(DEFAULT_CONFIG_PATH)),
    });
    let mut camera = match UsbCamera::open(&cli.camera) {
        Ok(camera) => {
            let info = camera.info();
            eprintln!(
                "[capture] opened {}: {}x{} format={} connected={}",
                cli.camera, info.width, info.height, info.format, info.connected
            );
            camera
        }
        Err(err) => {
            eprintln!("[capture] failed to open {}: {err}", cli.camera);
            std::process::exit(1);
        }
    };

    // Discard the first few frames so the sensor's auto exposure / white
    // balance can settle before we keep one.
    let mut warmup = akars::camera::CameraFrame::default();
    for i in 0..cli.warmup {
        if let Err(err) = camera.get_frame_into(&mut warmup) {
            eprintln!("[capture] warm-up frame {i} failed: {err}");
            std::process::exit(1);
        }
    }
    if cli.warmup > 0 {
        eprintln!("[capture] discarded {} warm-up frame(s)", cli.warmup);
    }

    let frame = match camera.get_frame_into(&mut warmup) {
        Ok(()) => warmup,
        Err(err) => {
            eprintln!("[capture] failed to capture frame: {err}");
            std::process::exit(1);
        }
    };

    // ── 桶色检测(--bucket):对着真桶标定颜色/距离,不用开整车 ──
    if cli.bucket {
        let (w, h) = (frame.width as i32, frame.height as i32);
        // 本分支取帧路径固定返回 YUV422 planar。
        let planar = akars::camera::PlanarFormat::I422;
        let bcfg = config::get().bucket;
        match akars::bucket::detect_bucket(&frame.pixels, w, h, planar, bcfg.min_area_fullres) {
            Some(r) => eprintln!(
                "[bucket] found area={:.3} ({:.0}% of frame) box=({},{},{},{}) center=({},{})",
                r.area_ratio,
                r.area_ratio * 100.0,
                r.x,
                r.y,
                r.w,
                r.h,
                r.cx,
                r.cy
            ),
            None => eprintln!(
                "[bucket] not found (min_area={} full-res px)",
                bcfg.min_area_fullres
            ),
        }
        // 判不出来时最有用的一条:桶的实际色相落在哪。
        let color = akars::bucket::target_color();
        match akars::bucket::bucket_color_stats(&frame.pixels, w, h, planar) {
            Some((hue, sat, val, n)) => eprintln!(
                "[bucket] coloured pixels: mean H={hue} S={sat} V={val} (n={n}, 目标色 {} 判据 {} 且 S≥{} V≥{})",
                color.name,
                color.hue_window_label(),
                color.min_sat,
                color.min_val
            ),
            None => eprintln!("[bucket] no coloured pixels in view (S/V 下限全灭)"),
        }
    }

    if let Err(err) = akars::image_bridge::save_yuv422p(
        &frame.pixels,
        frame.width as i32,
        frame.height as i32,
        &cli.output,
    ) {
        eprintln!("[capture] failed to write {}: {err}", cli.output.display());
        std::process::exit(1);
    }

    eprintln!(
        "[capture] wrote {}x{} frame to {}",
        frame.width,
        frame.height,
        cli.output.display()
    );
}

fn parse_cli(args: impl Iterator<Item = String>) -> Result<Command, String> {
    let mut args = args.peekable();
    match args.peek().map(String::as_str) {
        Some("probe") => {
            args.next();
            diagnostics::Probe::parse(args).map(Command::Probe)
        }
        Some("bucket-scan") => {
            args.next();
            diagnostics::BucketScan::parse(args).map(Command::BucketScan)
        }
        Some("check-config") => {
            args.next();
            let path = args.next().ok_or("check-config requires a TOML file")?;
            if args.next().is_some() {
                return Err("expected one TOML path".into());
            }
            Ok(Command::CheckConfig(path.into()))
        }
        Some("serve") => {
            args.next();
            parse_serve_cli(args).map(Command::Serve)
        }
        Some("detect") => {
            args.next();
            parse_detect_cli(args).map(Command::Detect)
        }
        Some("capture") => {
            args.next();
            parse_capture_cli(args).map(Command::Capture)
        }
        Some("armtest") => {
            args.next();
            parse_armtest_cli(args).map(Command::ArmTest)
        }
        Some("motortest") => {
            args.next();
            parse_motortest_cli(args).map(Command::MotorTest)
        }
        _ => parse_hunt_cli(args).map(Command::Hunt),
    }
}

fn parse_armtest_cli(args: impl Iterator<Item = String>) -> Result<ArmTestCli, String> {
    let mut cli = ArmTestCli::default();
    let mut args = args.peekable();
    let mut positional: Vec<f32> = Vec::with_capacity(3);

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_armtest_usage();
                std::process::exit(0);
            }
            "--arm" => cli.arm = take_value(&mut args, "--arm")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--time" => {
                cli.time_ms = take_value(&mut args, "--time")?
                    .parse()
                    .map_err(|_| "--time expects an integer (ms)".to_string())?;
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown armtest option: {value}"));
            }
            value => {
                if positional.len() >= 3 {
                    return Err(format!("unexpected armtest argument: {value}"));
                }
                let angle = value
                    .parse::<f32>()
                    .map_err(|_| format!("invalid angle value: {value}"))?;
                positional.push(angle);
            }
        }
    }

    if positional.len() != 3 {
        return Err(
            "armtest expects exactly 3 angle arguments: <servo0> <servo1> <servo2>".to_string(),
        );
    }

    cli.servo0 = positional[0];
    cli.servo1 = positional[1];
    cli.servo2 = positional[2];
    if !positional.iter().all(|a| a.is_finite()) || !(1..=9999).contains(&cli.time_ms) {
        return Err("armtest expects finite angles and --time in 1..9999".into());
    }
    Ok(cli)
}

fn check_inference(classes: i32, conf: f32, iou: f32) -> Result<(), String> {
    if classes < 1 || !(0.0..=1.0).contains(&conf) || !(0.0..=1.0).contains(&iou) {
        return Err("expected positive --classes and finite --conf/--iou in 0..1".into());
    }
    Ok(())
}

fn parse_hunt_cli(args: impl Iterator<Item = String>) -> Result<Cli, String> {
    let mut cli = Cli::default();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "--camera" => cli.camera = take_value(&mut args, "--camera")?,
            "--motor" => cli.motor = take_value(&mut args, "--motor")?,
            "--arm" => cli.arm = take_value(&mut args, "--arm")?,
            "--config" => cli.config = PathBuf::from(take_value(&mut args, "--config")?),
            "--brake-lead-ms" => {
                cli.brake_lead_ms = take_value(&mut args, "--brake-lead-ms")?
                    .parse()
                    .map_err(|_| "--brake-lead-ms expects 0..180")?
            }
            "--vision-only" => cli.vision_only = true,
            "--single-ball" => cli.single_ball = true,
            "--require-motor-ack" => cli.require_motor_ack = true,
            "--require-grip" => cli.require_grip = true,
            "--wheel-status" => cli.wheel_status = true,
            "--brake-test" => {
                let speed = take_value(&mut args, "--brake-test SPEED")?
                    .parse()
                    .map_err(|_| "invalid speed")?;
                let area = take_value(&mut args, "--brake-test SPEED AREA")?
                    .parse()
                    .map_err(|_| "invalid stop area")?;
                cli.brake_test = Some(BrakeTest { speed, area });
            }
            "--direct-input" => cli.direct_input = true,
            "--time-limit-s" => {
                let seconds = take_value(&mut args, "--time-limit-s")?
                    .parse()
                    .map_err(|_| "--time-limit-s expects a positive integer")?;
                let limit = std::time::Duration::from_secs(seconds);
                if limit.is_zero() || std::time::Instant::now().checked_add(limit).is_none() {
                    return Err("invalid time limit".into());
                }
                cli.time_limit = Some(limit);
            }
            "--tracking" => cli.tracking = take_value(&mut args, "--tracking")?.parse()?,
            "--circle" => cli.circle = take_value(&mut args, "--circle")?.parse()?,
            "--trace" => cli.trace = Some(take_value(&mut args, "--trace")?.into()),
            "--frames" => {
                cli.frames = Some(
                    take_value(&mut args, "--frames")?
                        .parse()
                        .map_err(|_| "--frames expects an integer".to_string())?,
                );
            }
            "--classes" => {
                cli.classes = take_value(&mut args, "--classes")?
                    .parse()
                    .map_err(|_| "--classes expects an integer".to_string())?;
            }
            "--conf" => {
                cli.conf = take_value(&mut args, "--conf")?
                    .parse()
                    .map_err(|_| "--conf expects a float".to_string())?;
            }
            "--iou" => {
                cli.iou = take_value(&mut args, "--iou")?
                    .parse()
                    .map_err(|_| "--iou expects a float".to_string())?;
            }
            value if value.starts_with('-') => return Err(format!("unknown option: {value}")),
            value => {
                if cli.model.as_os_str().is_empty() {
                    cli.model = PathBuf::from(value);
                } else {
                    return Err(format!("unexpected positional argument: {value}"));
                }
            }
        }
    }

    if cli.model.as_os_str().is_empty() {
        return Err("missing cvimodel path".to_string());
    }
    if cli.frames == Some(0) {
        return Err("--frames must be positive".into());
    }
    if (cli.single_ball || cli.require_motor_ack || cli.require_grip) && cli.vision_only {
        return Err("motion options require actuators".into());
    }
    if cli.wheel_status && (!cli.require_motor_ack || cli.trace.is_none()) {
        return Err("--wheel-status needs --require-motor-ack and --trace NEW.csv".into());
    }
    if let Some(BrakeTest { speed, area }) = cli.brake_test {
        if !(20..=35).contains(&speed)
            || !(0.03..=0.225).contains(&area)
            || !cli.wheel_status
            || cli.single_ball
            || cli.require_grip
            || cli.classes != 1
            || cli.tracking == TrackingMode::Kalman
            || cli
                .time_limit
                .is_none_or(|d| d > std::time::Duration::from_secs(15))
        {
            return Err(
                "--brake-test SPEED AREA needs a bounded chassis-only run with --wheel-status"
                    .into(),
            );
        }
    }
    if !cli.vision_only && cli.motor == cli.arm {
        return Err("motor and arm require separate UARTs".into());
    }
    if cli.brake_lead_ms > 180 || (cli.brake_lead_ms != 0 && cli.tracking != TrackingMode::Kalman) {
        return Err("brake preview needs --tracking kalman and --brake-lead-ms in 1..180".into());
    }
    if cli.circle == CircleMode::Profile && cli.trace.is_none() {
        return Err("--circle profile needs --trace NEW.csv".into());
    }
    if (cli.tracking != TrackingMode::Off || cli.circle != CircleMode::Off) && cli.classes != 1 {
        return Err("single-ball tracking requires --classes 1".into());
    }
    check_inference(cli.classes, cli.conf, cli.iou)?;
    Ok(cli)
}

fn parse_serve_cli(args: impl Iterator<Item = String>) -> Result<WebConfig, String> {
    let mut config = WebConfig::default();
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_web_usage();
                std::process::exit(0);
            }
            "--listen" => {
                config.listen = take_value(&mut args, "--listen")?
                    .parse::<SocketAddr>()
                    .map_err(|_| {
                        "--listen expects HOST:PORT, for example 0.0.0.0:8080".to_string()
                    })?;
            }
            "--motor" => config.motor_device = take_value(&mut args, "--motor")?,
            "--arm" => config.arm_device = take_value(&mut args, "--arm")?,
            "--config" => config.config_path = PathBuf::from(take_value(&mut args, "--config")?),
            "--mock" => config.mock = true,
            value if value.starts_with('-') => {
                return Err(format!("unknown serve option: {value}"));
            }
            value => return Err(format!("unexpected serve argument: {value}")),
        }
    }
    Ok(config)
}

fn parse_detect_cli(args: impl Iterator<Item = String>) -> Result<DetectCli, String> {
    let mut cli = DetectCli::default();
    let mut positional = 0;
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_detect_usage();
                std::process::exit(0);
            }
            "-o" | "--out" => cli.output = PathBuf::from(take_value(&mut args, "--out")?),
            "--classes" => {
                cli.classes = take_value(&mut args, "--classes")?
                    .parse()
                    .map_err(|_| "--classes expects an integer".to_string())?;
            }
            "--conf" => {
                cli.conf = take_value(&mut args, "--conf")?
                    .parse()
                    .map_err(|_| "--conf expects a float".to_string())?;
            }
            "--iou" => {
                cli.iou = take_value(&mut args, "--iou")?
                    .parse()
                    .map_err(|_| "--iou expects a float".to_string())?;
            }
            value if value.starts_with('-') => {
                return Err(format!("unknown detect option: {value}"));
            }
            value => {
                match positional {
                    0 => cli.model = PathBuf::from(value),
                    1 => cli.input = PathBuf::from(value),
                    _ => return Err(format!("unexpected detect argument: {value}")),
                }
                positional += 1;
            }
        }
    }

    if cli.model.as_os_str().is_empty() {
        return Err("missing cvimodel path".to_string());
    }
    if cli.input.as_os_str().is_empty() {
        return Err("missing input image path".to_string());
    }
    check_inference(cli.classes, cli.conf, cli.iou)?;
    Ok(cli)
}

fn parse_capture_cli(args: impl Iterator<Item = String>) -> Result<CaptureCli, String> {
    let mut cli = CaptureCli::default();
    let mut positional = 0;
    let mut args = args.peekable();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_capture_usage();
                std::process::exit(0);
            }
            "--camera" => cli.camera = take_value(&mut args, "--camera")?,
            "-o" | "--out" => cli.output = PathBuf::from(take_value(&mut args, "--out")?),
            "--warmup" => {
                cli.warmup = take_value(&mut args, "--warmup")?
                    .parse()
                    .map_err(|_| "--warmup expects a non-negative integer".to_string())?;
            }
            "--bucket" => cli.bucket = true,
            "--config" => cli.config = Some(take_value(&mut args, "--config")?.into()),
            value if value.starts_with('-') => {
                return Err(format!("unknown capture option: {value}"));
            }
            value => {
                match positional {
                    0 => cli.output = PathBuf::from(value),
                    _ => return Err(format!("unexpected capture argument: {value}")),
                }
                positional += 1;
            }
        }
    }
    Ok(cli)
}

fn take_value(
    args: &mut std::iter::Peekable<impl Iterator<Item = String>>,
    option: &str,
) -> Result<String, String> {
    args.next()
        .ok_or_else(|| format!("{option} expects a value"))
}

fn print_usage() {
    eprintln!(
        "Usage:\n  akars <model.cvimodel> [--camera DEV] [--motor DEV] [--arm DEV] [--config PATH] [--frames N] [--time-limit-s N] [--require-motor-ack] [--require-grip] [--wheel-status] [--brake-test SPEED AREA] [--direct-input] [--vision-only] [--single-ball] [--tracking off|shadow|kalman] [--circle off|profile|scale=RATIO] [--brake-lead-ms N] [--trace NEW.csv] [--classes N] [--conf X] [--iou X]\n  akars check-config PATH\n  akars probe MOTOR_UART ARM_UART CONFIG\n  akars bucket-scan CAMERA CONFIG FRAMES NEW.csv\n  akars serve [--listen HOST:PORT] [--motor DEV] [--arm DEV] [--config PATH] [--mock]\n  akars detect <model.cvimodel> <image> [--out PATH] [--classes N] [--conf X] [--iou X]\n  akars capture [output.jpg] [--camera DEV] [--out PATH] [--warmup N] [--bucket] [--config PATH]\n  akars armtest <servo0> <servo1> <servo2> [--arm DEV] [--time MS] [--config PATH]\n  akars motortest [--motor DEV] [--speed N] [--config PATH]"
    );
}

fn print_capture_usage() {
    eprintln!(
        "Usage: akars capture [output.jpg] [--camera DEV] [--out PATH] [--warmup N] [--bucket] [--config PATH]\n\nGrabs a single JPEG frame from the camera, discarding the first N frames so the\nsensor's auto exposure / white balance can settle (warm up).\n\nWith --bucket it also runs the bucket-colour detector on that frame and reports the\nblob it would chase, the area ratio (放球阈值 0.90 / 制动阈值 0.70), and the mean\nH/S/V of the coloured pixels — so the colour thresholds can be calibrated against\nthe real bucket without driving the car.\n\nDefaults:\n  --camera /dev/cvi-usb-camera0\n  --out capture.jpg\n  --warmup 30"
    );
}

fn print_detect_usage() {
    eprintln!(
        "Usage: akars detect <model.cvimodel> <image> [--out PATH] [--classes N] [--conf X] [--iou X]\n\nRuns the TPU model on a single image and writes a copy with detection boxes drawn.\n\nDefaults:\n  --out detect_out.jpg\n  --classes 1\n  --conf 0.5\n  --iou 0.5"
    );
}

fn print_web_usage() {
    eprintln!(
        "Usage: akars serve [--listen HOST:PORT] [--motor DEV] [--arm DEV] [--config PATH] [--mock]\n\nDefaults:\n  --listen 0.0.0.0:8080\n  --motor /dev/ttyS3\n  --arm /dev/ttyS2\n  --config /root/akars.toml"
    );
}

fn print_armtest_usage() {
    eprintln!(
        "Usage: akars armtest <servo0> <servo1> <servo2> [--arm DEV] [--time MS] [--config PATH]\n\nSets three arm servo angles directly for debugging.\n\nDefaults:\n  --arm /dev/ttyS2\n  --time 1000"
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &str) -> Result<Command, String> {
        parse_cli(args.split_whitespace().map(str::to_owned))
    }

    #[test]
    fn vision_trace_is_not_a_hardware_command() {
        let Command::Hunt(args) =
            parse("tennis.cvimodel --vision-only --trace v.csv --frames 70 --tracking shadow")
                .unwrap()
        else {
            panic!("expected vision loop");
        };
        assert!(args.vision_only);
        assert!(!args.single_ball);
        assert_eq!(args.tracking, TrackingMode::Shadow);
        assert_eq!(args.frames, Some(70));
        assert_eq!(args.trace.unwrap(), PathBuf::from("v.csv"));
    }

    #[test]
    fn bucket_calibration_accepts_the_staged_file() {
        let Command::Capture(args) =
            parse("capture --bucket --out img.jpg --config /root/phase2/akars.toml").unwrap()
        else {
            panic!("expected capture")
        };
        assert!(args.bucket);
        assert_eq!(
            args.config.unwrap(),
            PathBuf::from("/root/phase2/akars.toml")
        );
    }

    #[test]
    fn defaults_keep_tracking_opt_in() {
        let Command::Hunt(args) =
            parse("tennis.cvimodel --motor /dev/ttyS1 --arm /dev/ttyS2").unwrap()
        else {
            panic!("expected hunter");
        };
        assert_eq!(args.tracking, TrackingMode::Off);
        assert!(!args.single_ball);
        assert_eq!(args.frames, None);
    }

    #[test]
    fn staged_motion_can_require_motor_ack_and_a_wall_clock_limit() {
        let Command::Hunt(args) =
            parse("model --single-ball --time-limit-s 90 --require-motor-ack").unwrap()
        else {
            panic!("expected hunt")
        };
        assert_eq!(args.time_limit, Some(std::time::Duration::from_secs(90)));
        assert!(args.require_motor_ack);
    }

    #[test]
    fn brake_trials_need_closed_loop_feedback_and_time_bounds() {
        let base = "model --wheel-status --require-motor-ack --trace x --time-limit-s 13";
        for suffix in [
            "--brake-test",
            "--brake-test 20",
            "--brake-test 19 0.12",
            "--brake-test 36 0.12",
            "--brake-test 20 NaN",
            "--brake-test 20 0.226",
            "--brake-test 20 0.029",
            "--brake-test 20 0.12 --single-ball",
            "--brake-test 20 0.12 --require-grip",
            "--brake-test 20 0.12 --classes 2",
            "--brake-test 20 0.12 --tracking kalman",
            "--brake-test 20 0.12 --time-limit-s 16",
        ] {
            assert!(parse(&format!("{base} {suffix}")).is_err(), "{suffix}");
        }
        assert!(parse("model --brake-test 20 0.12 --time-limit-s 13").is_err());
        assert!(
            parse("model --wheel-status --require-motor-ack --trace x --brake-test 20 0.12")
                .is_err()
        );
        let Command::Hunt(cli) =
            parse(&format!("{base} --brake-test 20 0.12 --tracking shadow")).unwrap()
        else {
            panic!("expected hunt")
        };
        assert_eq!(cli.brake_test.unwrap().speed, 20);
        assert!(cli.require_motor_ack && cli.wheel_status && !cli.require_grip && !cli.single_ball);
    }

    #[test]
    fn reject_invalid_or_conflicting_options_before_devices() {
        for line in [
            "check-config",
            "check-config a b",
            "probe",
            "probe a a c",
            "probe a b",
            "probe a b c d",
            "bucket-scan camera config 0 out",
            "bucket-scan camera config 3001 out",
            "model --wheel-status --trace x",
            "model --wheel-status --require-motor-ack",
            "model --frames 0",
            "model --time-limit-s 0",
            "model --time-limit-s 18446744073709551615",
            "model --vision-only --require-motor-ack",
            "model --vision-only --require-grip",
            "model --classes -1",
            "model --conf nan",
            "model --iou inf",
            "model --motor same --arm same",
            "model --tracking foo",
            "model --circle profile",
            "model --circle 1",
            "model --circle scale=NaN",
            "model --circle scale=1.3",
            "model --circle scale=1.0 --classes 2",
            "model --brake-lead-ms 60",
            "model --tracking shadow --brake-lead-ms 60",
            "model --tracking kalman --brake-lead-ms 181",
            "model --tracking kalman --classes 2",
            "model --vision-only --single-ball",
            "model --trace",
            "detect model input.jpg --iou 2",
            "armtest 0 NaN 90",
            "motortest --speed 0",
        ] {
            assert!(parse(line).is_err(), "unexpectedly accepted {line}");
        }
    }
}
