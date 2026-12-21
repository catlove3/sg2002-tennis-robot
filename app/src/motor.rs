mod protocol;
mod status;
mod watchdog;
use crate::serial::SerialPort;
pub use status::{ChassisProbe, ChassisStatus, Geometry};
use std::io;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use watchdog::Watchdog;

const FRAME_SOF0: u8 = 0xAA;
const FRAME_SOF1: u8 = 0x55;

const CMD_INIT: u8 = 0x01;
const CMD_CONFIG: u8 = 0x02;
const CMD_SET_SPEED: u8 = 0x10;
const CMD_STOP: u8 = 0x11;
const CMD_BRAKE: u8 = 0x12;
const CMD_RESET: u8 = 0xFF;

const RSP_ACK: u8 = 0x80;
const RSP_NACK: u8 = 0x81;
const MOTION_TIMEOUT: Duration = Duration::from_millis(50);

#[derive(Debug, Clone)]
pub struct MotorConfig {
    pub device: String,
    pub speed_scale: i32,
    pub ppr: u16,
    pub pwm_freq: u16,
    pub min_speed: i32,
}

impl Default for MotorConfig {
    fn default() -> Self {
        Self {
            device: "/dev/ttyS1".to_string(),
            speed_scale: 85,
            ppr: 4680,
            pwm_freq: 20000,
            min_speed: 15,
        }
    }
}

/// Requested commands before deadzone and PWM scaling, not encoder readings.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Motion {
    #[default]
    Standby,
    Brake,
    Drive(i32, i32),
}

pub struct Motor {
    guard: Option<Watchdog>,
    failed: bool,
    motion: Motion,
    port: Option<Arc<SerialPort>>,
    require_ack: bool,
    speed_scale: i32,
    min_speed: i32,
}

impl Motor {
    pub fn open(config: &MotorConfig) -> io::Result<Self> {
        Self::open_for_hunt(config, false)
    }

    /// The staging launcher requests an ACK before it opens the arm.
    /// The original diagnostic tools still support transmit-only firmware.
    pub fn open_for_hunt(config: &MotorConfig, require_ack: bool) -> io::Result<Self> {
        // The UART pads need muxing before the port will physically transmit;
        // the device tree enables UART1 but leaves its pins unrouted.
        crate::pinmux::configure_for_device(&config.device);
        let port = SerialPort::open(&config.device, 115200, true)?;
        eprintln!("[dbg][motor] port opened, sleeping 100ms");
        thread::sleep(Duration::from_millis(100));
        port.flush();
        port.discard_input()?;
        eprintln!("[dbg][motor] flushed, sending CMD_INIT");

        let mut motor = Self {
            guard: None,
            failed: false,
            motion: Motion::Standby,
            port: Some(Arc::new(port)),
            require_ack,
            speed_scale: config.speed_scale,
            min_speed: config.min_speed,
        };
        motor.send_frame(CMD_INIT, &[]);
        if !motor.confirm(CMD_INIT) && require_ack {
            return Err(io::Error::other(
                "no motor INIT ACK; check port, power and pinmux",
            ));
        }
        eprintln!("[dbg][motor] CMD_INIT done, sending CMD_CONFIG");
        motor.cmd_config(config.ppr, config.pwm_freq);
        if !motor.confirm(CMD_CONFIG) && require_ack {
            return Err(io::Error::other(
                "no motor CONFIG ACK; check controller state and calibration",
            ));
        }
        eprintln!("[dbg][motor] CMD_CONFIG done");
        if motor.failed {
            return Err(io::Error::other("motor initialization write failure"));
        }
        Ok(motor)
    }

    /// 无硬件桩:port=None 时所有 send_frame 自然变 no-op(已有 Option 设计)。
    /// 仅供单元测试和离线回放使用。
    pub(crate) fn mock() -> Self {
        Self {
            guard: None,
            failed: false,
            motion: Motion::Standby,
            port: None,
            require_ack: false,
            speed_scale: 1,
            min_speed: 0,
        }
    }

    /// Start only after the blocking initialization handshake has finished.
    pub fn supervise(&mut self) -> io::Result<()> {
        if self.guard.is_some() || self.faulted() {
            return Err(io::Error::other("motor already supervised or faulted"));
        }
        let port = self
            .port
            .clone()
            .ok_or_else(|| io::Error::other("no available motor port"))?;
        self.guard = Some(Watchdog::start(
            Duration::from_millis(350),
            Box::new(move |frame| port.write_all_drain(frame)),
        )?);
        Ok(())
    }

    pub fn faulted(&self) -> bool {
        self.failed || self.guard.as_ref().is_some_and(Watchdog::faulted)
    }

    pub(crate) fn supervised_ack(&self) -> bool {
        self.require_ack && self.guard.is_some()
    }

    pub fn motion(&self) -> Motion {
        self.motion
    }

    pub fn forward(&mut self, speed: i32) {
        self.drive(speed, speed);
    }

    pub fn backward(&mut self, speed: i32) {
        self.drive(-speed, -speed);
    }

    pub fn left(&mut self, speed: i32) {
        self.drive(-speed, speed);
    }

    pub fn right(&mut self, speed: i32) {
        self.drive(speed, -speed);
    }

    pub fn brake(&mut self) {
        self.motion = Motion::Brake;
        self.brake_now();
        self.confirm_pair(CMD_BRAKE);
    }

    pub fn standby(&mut self) {
        if self.faulted() {
            self.brake();
            return;
        }
        self.motion = Motion::Standby;
        self.cmd_stop(0);
        self.cmd_stop(1);
        self.confirm_pair(CMD_STOP);
    }

    pub fn drive(&mut self, left_speed: i32, right_speed: i32) {
        if crate::robot::stop_requested() || self.faulted() {
            self.brake();
            return;
        }
        self.motion = Motion::Drive(left_speed, right_speed);
        let left = wheel_pwm(left_speed, self.min_speed, self.speed_scale);
        let right = wheel_pwm(right_speed, self.min_speed, self.speed_scale);
        self.cmd_set_speeds(left, right);
        if matches!(self.motion, Motion::Drive(..)) {
            self.confirm_pair(CMD_SET_SPEED);
        }
    }

    /// ESP32-C3 protocol v1 ACK carries the echoed command. A delayed
    /// reply to INIT must never authorize CONFIG or movement.
    fn confirm(&self, expected: u8) -> bool {
        let Some(port) = &self.port else { return false };
        let deadline = Instant::now() + Duration::from_millis(500);
        if let Err(e) = protocol::wait_for(port, expected, RSP_ACK, deadline) {
            eprintln!("[motor] missing matching ACK for {expected:#04x}: {e}");
            return false;
        }
        true
    }

    fn brake_now(&mut self) {
        self.cmd_brake(0);
        self.cmd_brake(1);
    }

    fn trip(&mut self, command: u8, error: io::Error) {
        // No retries of the original command. Never wait for an ACK or for
        // stderr (possibly a full console) before requesting both brakes.
        self.failed = true;
        self.motion = Motion::Brake;
        self.brake_now();
        eprintln!("[motor] failed command {command:#04x}, drive inhibited: {error}");
    }

    fn confirm_pair(&mut self, command: u8) {
        if !self.require_ack || self.faulted() {
            return;
        }
        let Some(port) = &self.port else { return };
        // Send both motors first, so the chassis does not keep turning
        // while waiting for the first wheel's reply. Never retry on timeout:
        // a late ACK has no sequence number and could match another command.
        let deadline = Instant::now() + MOTION_TIMEOUT;
        for _ in 0..2 {
            if let Err(e) = protocol::wait_for(port, command, RSP_ACK, deadline) {
                self.trip(command, e);
                return;
            }
        }
    }

    fn cmd_config(&mut self, ppr: u16, pwm_freq: u16) {
        let mut payload = [0u8; 4];
        put_be16(&mut payload[0..2], ppr);
        put_be16(&mut payload[2..4], pwm_freq);
        self.send_frame(CMD_CONFIG, &payload);
    }

    fn cmd_set_speeds(&mut self, left_pwm: i16, right_pwm: i16) {
        self.cmd_set_speed(0, left_pwm);
        if self.faulted() || crate::robot::stop_requested() {
            self.motion = Motion::Brake;
            self.brake_now();
            return;
        }
        self.cmd_set_speed(1, right_pwm);
    }

    fn cmd_set_speed(&mut self, motor_id: u8, pwm: i16) {
        let raw = pwm as u16;
        let payload = [motor_id, (raw >> 8) as u8, raw as u8];
        self.send_frame(CMD_SET_SPEED, &payload);
    }

    fn cmd_stop(&mut self, motor_id: u8) {
        self.send_frame(CMD_STOP, &[motor_id]);
    }

    fn cmd_brake(&mut self, motor_id: u8) {
        self.send_frame(CMD_BRAKE, &[motor_id]);
    }

    fn send_frame(&mut self, cmd: u8, payload: &[u8]) {
        let result = if let Some(guard) = &self.guard {
            guard.send(cmd, payload)
        } else if let Some(port) = &self.port {
            port.write_all_drain(&encode(cmd, payload))
        } else {
            return;
        };
        if let Err(err) = result {
            self.failed = true;
            if self.guard.is_none() && matches!(cmd, CMD_SET_SPEED | CMD_STOP) {
                self.motion = Motion::Brake;
                self.brake_now();
            }
            eprintln!("[motor] command failed: {err}");
        }
    }
}

impl Drop for Motor {
    fn drop(&mut self) {
        self.send_frame(CMD_RESET, &[]);
    }
}

fn encode(cmd: u8, payload: &[u8]) -> Vec<u8> {
    let len = u8::try_from(payload.len()).expect("motor payload length");
    let mut frame = Vec::with_capacity(payload.len() + 5);
    frame.extend_from_slice(&[FRAME_SOF0, FRAME_SOF1, cmd, len]);
    frame.extend_from_slice(payload);
    frame.push(checksum(cmd, len, payload));
    frame
}

fn checksum(cmd: u8, len: u8, payload: &[u8]) -> u8 {
    payload.iter().fold(cmd ^ len, |acc, b| acc ^ *b)
}

fn put_be16(dst: &mut [u8], value: u16) {
    dst[0] = (value >> 8) as u8;
    dst[1] = value as u8;
}

/// Map one requested wheel speed to the signed value sent to the controller.
pub fn wheel_pwm(speed: i32, min_speed: i32, scale: i32) -> i16 {
    to_pwm(map_deadzone(speed, min_speed), scale)
}

fn map_deadzone(value: i32, min_speed: i32) -> i32 {
    if value == 0 {
        return 0;
    }
    let sign = value.signum();
    let mag = value.saturating_abs().min(100);
    let mapped = min_speed + (mag - 1) * (100 - min_speed) / 99;
    sign * mapped.min(100)
}

fn to_pwm(speed: i32, scale: i32) -> i16 {
    let clamped = speed.clamp(-100, 100);
    (clamped * scale / 100) as i16
}

#[cfg(test)]
mod tests {
    use super::{checksum, map_deadzone, to_pwm};

    #[test]
    fn checksum_matches_protocol() {
        assert_eq!(checksum(0x02, 4, &[0x12, 0x48, 0x4E, 0x20]), 0x32);
    }

    #[test]
    fn maps_deadzone_like_cpp_driver() {
        assert_eq!(map_deadzone(0, 15), 0);
        assert_eq!(map_deadzone(1, 15), 15);
        assert_eq!(map_deadzone(-1, 15), -15);
        assert_eq!(map_deadzone(100, 15), 100);
    }

    #[test]
    fn maps_speed_to_pwm() {
        assert_eq!(to_pwm(100, 150), 150);
        assert_eq!(to_pwm(-100, 150), -150);
        assert_eq!(to_pwm(50, 150), 75);
    }
}
