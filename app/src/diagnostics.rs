//! Preflight commands. None of these constructs a Motor or a moving robot.
use akars::arm::Arm;
use akars::config;
use akars::motor::ChassisProbe;
use std::io;
use std::path::PathBuf;

#[derive(Debug)]
pub struct Probe {
    motor: String,
    arm: String,
    config: PathBuf,
}

impl Probe {
    pub fn parse(mut args: impl Iterator<Item = String>) -> Result<Self, String> {
        let usage = "expected probe MOTOR_UART ARM_UART CONFIG";
        let motor = args.next().ok_or(usage)?;
        let arm = args.next().ok_or(usage)?;
        let config = args.next().ok_or(usage)?;
        if args.next().is_some()
            || motor == arm
            || [&motor, &arm, &config]
                .iter()
                .any(|v| v.is_empty() || v.starts_with('-'))
        {
            return Err(usage.into());
        }
        Ok(Self {
            motor,
            arm,
            config: config.into(),
        })
    }

    pub fn run(&self) -> Result<(), Box<dyn std::error::Error>> {
        config::init(config::load_checked(&self.config)?);
        let probe = ChassisProbe::open(&self.motor)?;
        let status = probe
            .status()
            .map_err(|e| format!("{} GET_STATUS: {e}", self.motor))?;
        eprintln!("[probe] {}: {status:?}", self.motor);
        if !status.idle() {
            return Err(
                "expected an idle chassis and zero indicated RPM. No control commands sent".into(),
            );
        }
        let (diameter, track) = match probe.geometry() {
            Ok(g) => (g.diameter.to_string(), g.track.to_string()),
            Err(e) => {
                eprintln!("[probe] GET_PHYS unavailable: {e}. Check firmware or measure geometry separately.");
                ("unknown".to_owned(), "unknown".to_owned())
            }
        };
        let mut arm = Arm::open(&self.arm, 115200)?;
        let mut pulse = [0; 3];
        for (id, value) in pulse.iter_mut().enumerate() {
            if let Some(p) = arm.query_position(id as i32) {
                *value = p;
                eprintln!("[probe] servo {id}: pulse {p}");
            } else {
                eprintln!("[probe] servo {id}: no valid position");
            }
        }
        if pulse.contains(&0) {
            return Err(io::Error::other(
                "check arm UART, servo IDs, PRAD support and pulse range",
            )
            .into());
        }
        println!("#probe,version=1,state={},m0_rpm={},m1_rpm={},status_bytes={},diameter_tenth_mm={diameter},track_tenth_mm={track},pulse0={},pulse1={},pulse2={}",
            status.state,status.rpm[0],status.rpm[1],if status.distance.is_some(){7}else{5},
            pulse[0],pulse[1],pulse[2]);
        Ok(())
    }
}

#[derive(Debug)]
pub struct BucketScan {
    camera: String,
    config: PathBuf,
    frames: u64,
    trace: PathBuf,
}

impl BucketScan {
    pub fn parse(mut args: impl Iterator<Item = String>) -> Result<Self, String> {
        let usage = "expected bucket-scan CAMERA CONFIG FRAMES NEW.csv";
        let camera = args.next().ok_or(usage)?;
        let config = args.next().ok_or(usage)?;
        let frames = args.next().ok_or(usage)?.parse().map_err(|_| usage)?;
        let trace = args.next().ok_or(usage)?;
        if args.next().is_some()
            || !(1..=3000).contains(&frames)
            || [&camera, &config, &trace]
                .iter()
                .any(|v| v.is_empty() || v.starts_with('-'))
        {
            return Err(usage.into());
        }
        Ok(Self {
            camera,
            config: config.into(),
            frames,
            trace: trace.into(),
        })
    }

    pub fn run(self) -> Result<(), Box<dyn std::error::Error>> {
        config::init(config::load_checked(&self.config)?);
        let camera = akars::camera::UsbCamera::open(&self.camera)
            .map_err(|e| format!("camera {}: {e}", self.camera))?;
        akars::robot::run_bucket_scan(camera, self.frames, self.trace)?;
        Ok(())
    }
}
