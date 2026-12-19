//! Exercise real termios, UART writes and replies through private pseudo
//! terminals only. No physical ports or pin routes are used.
#![cfg(target_os = "linux")]

use akars::arm::Arm;
use akars::motor::{Motion, Motor, MotorConfig};
use std::ffi::CStr;
use std::fs::{File, OpenOptions};
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::thread;
use std::time::{Duration, Instant};

fn terminal() -> (String, File, File) {
    let master = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOCTTY | libc::O_NONBLOCK)
        .open("/dev/ptmx")
        .unwrap();
    let fd = master.as_raw_fd();
    let mut name = [0; 128];
    // SAFETY: fd remains open, name is writable for exactly name.len() chars
    // and ptsname_r writes a NUL-terminated path on success.
    let device = unsafe {
        assert_eq!(libc::grantpt(fd), 0);
        assert_eq!(libc::unlockpt(fd), 0);
        assert_eq!(libc::ptsname_r(fd, name.as_mut_ptr(), name.len()), 0);
        CStr::from_ptr(name.as_ptr()).to_str().unwrap().to_owned()
    };
    assert!(device.starts_with("/dev/pts/"));
    let slave = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NOCTTY)
        .open(&device)
        .unwrap();
    (device, master, slave)
}

fn read(port: &mut File, n: usize) -> Vec<u8> {
    let mut buffer = vec![0; n];
    let stop = Instant::now() + Duration::from_secs(4);
    let mut filled = 0;
    while filled < n {
        assert!(Instant::now() < stop, "short UART read {filled}/{n}");
        match port.read(&mut buffer[filled..]) {
            Ok(0) => panic!("unexpected UART EOF"),
            Ok(k) => filled += k,
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(2));
            }
            Err(e) => panic!("UART read {e}"),
        }
    }
    buffer
}

fn command(port: &mut File) -> (u8, Vec<u8>) {
    let header = read(port, 4);
    assert_eq!(&header[..2], &[0xaa, 0x55]);
    let bytes = read(port, header[3] as usize + 1);
    assert_eq!(header[2..].iter().chain(&bytes).fold(0, |a, b| a ^ b), 0);
    (header[2], bytes[..bytes.len() - 1].to_vec())
}

fn reply(port: &mut File, code: u8, payload: &[u8]) {
    let mut bytes = vec![0xaa, 0x55, code, payload.len() as u8];
    bytes.extend_from_slice(payload);
    bytes.push(bytes[2..].iter().fold(0, |a, b| a ^ b));
    port.write_all(&bytes).unwrap();
}

fn acknowledge_start(port: &mut File) {
    for code in [1, 2] {
        assert_eq!(command(port).0, code);
        reply(port, 0x80, &[code]);
    }
}

#[test]
fn motor_commands_work_without_ack_lockout() {
    let (device, mut port, _slave) = terminal();
    let responder = thread::spawn(move || {
        acknowledge_start(&mut port);
        assert_eq!(command(&mut port), (0x10, vec![0, 0, 85]));
        assert_eq!(command(&mut port), (0x10, vec![1, 0xff, 0xab]));
        // Even with no ACKs returned, subsequent commands keep flowing.
        assert_eq!(command(&mut port), (0x12, vec![0]));
        assert_eq!(command(&mut port), (0x12, vec![1]));
        assert_eq!(command(&mut port), (0x11, vec![0]));
        assert_eq!(command(&mut port), (0x11, vec![1]));
        assert_eq!(command(&mut port), (0xff, vec![]));
    });
    let mut motor = Motor::open_for_hunt(
        &MotorConfig {
            device,
            ..Default::default()
        },
        true,
    )
    .unwrap();
    motor.supervise().unwrap();
    motor.drive(100, -100);
    assert_eq!(motor.motion(), Motion::Drive(100, -100));
    assert!(!motor.faulted());
    motor.brake();
    assert_eq!(motor.motion(), Motion::Brake);
    motor.standby();
    assert_eq!(motor.motion(), Motion::Standby);
    drop(motor);
    responder.join().unwrap();
}

#[test]
fn arm_pulse_is_ascii_four_digit_time_and_clamped() {
    let (device, mut port, _slave) = terminal();
    let mut arm = Arm::open(&device, 115200).unwrap();
    arm.set_angle(2, 135.0, 750);
    arm.set_angle(1, 400.0, 300);
    arm.set_angle(1, 20.0, 600);
    arm.set_angle(2, 140.0, 1000);
    let expected = b"#002P1500T0750!#001P2500T0300!#001P0648T0600!#002P1537T1000!";
    assert_eq!(read(&mut port, expected.len()), expected);
    assert!(!arm.faulted());
}

#[test]
fn fresh_arm_readback_skips_stale_data_and_never_latches_fault() {
    let (device, mut port, _slave) = terminal();
    let mut arm = Arm::open(&device, 115200).unwrap();
    port.write_all(b"#002P0999!").unwrap();
    let responder = thread::spawn(move || {
        for reply in ["#002P1395!", "#002P1200"] {
            assert_eq!(read(&mut port, 9), b"#002PRAD!");
            port.write_all(reply.as_bytes()).unwrap();
        }
        port
    });
    assert_eq!(arm.read_pulse(2), Some(1395));
    assert_eq!(arm.read_pulse(2), None);
    assert!(!arm.faulted());
    responder.join().unwrap();
}
