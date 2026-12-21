//! Exercise real termios, UART writes, replies and the brake timer through
//! private pseudo terminals only. No physical ports or pin routes are used.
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

fn supervised(device: String) -> Motor {
    let mut motor = Motor::open_for_hunt(
        &MotorConfig {
            device,
            ..Default::default()
        },
        true,
    )
    .unwrap();
    motor.supervise().unwrap();
    assert!(motor.supervise().is_err());
    motor
}

#[test]
fn real_serial_round_trip_and_stalled_loop_send_both_brakes() {
    let (device, mut port, _slave) = terminal();
    let responder = thread::spawn(move || {
        assert_eq!(command(&mut port), (1, vec![]));
        // Ignore a bad checksum before accepting the good ACK.
        port.write_all(&[0xaa, 0x55, 0x80, 0, 0x7f, 0xaa, 0x55, 0x80, 1, 1, 0x80])
            .unwrap();
        assert_eq!(command(&mut port), (2, vec![0x12, 0x48, 0x4e, 0x20]));
        // A duplicate INIT ACK cannot confirm CONFIG. The next frame can.
        port.write_all(&[0xaa, 0x55, 0x80, 1, 1, 0x80, 0xaa, 0x55, 0x80, 1, 2, 0x83])
            .unwrap();
        assert_eq!(command(&mut port), (0x10, vec![0, 0, 85]));
        assert_eq!(command(&mut port), (0x10, vec![1, 0xff, 0xab]));
        for _ in 0..2 {
            reply(&mut port, 0x80, &[0x10]);
        }
        port
    });
    let mut motor = supervised(device);
    motor.drive(100, -100);
    assert!(!motor.faulted());
    let mut port = responder.join().unwrap();
    // No renewal, no main-thread fault check. The guard must write on its own.
    for id in [0, 1] {
        assert_eq!(command(&mut port), (0x12, vec![id]));
    }
    assert!(motor.faulted());
    motor.forward(30);
    assert_eq!(motor.motion(), Motion::Brake);
    for id in [0, 1] {
        assert_eq!(command(&mut port), (0x12, vec![id]));
    }
    drop(motor);
    assert_eq!(command(&mut port), (0xff, vec![]));
}

#[test]
fn no_ack_does_not_send_config_or_speed_in_checked_mode() {
    let (device, mut port, _slave) = terminal();
    let result = Motor::open_for_hunt(
        &MotorConfig {
            device,
            ..Default::default()
        },
        true,
    );
    assert!(result.err().unwrap().to_string().contains("INIT ACK"));
    assert_eq!(command(&mut port), (1, vec![]));
    assert_eq!(command(&mut port), (0xff, vec![]));
}

#[test]
fn arm_pulse_is_ascii_and_clamped_to_servo_range() {
    let (device, mut port, _slave) = terminal();
    let mut arm = Arm::open(&device, 115200).unwrap();
    arm.set_angle(2, 135.0, 750);
    arm.set_angle(1, 400.0, 300);
    let expected = b"#002P1500T750!#001P2500T300!";
    assert_eq!(read(&mut port, expected.len()), expected);
    assert!(!arm.faulted());
}

#[test]
fn fresh_arm_readback_skips_stale_data_and_rejects_truncated_frames() {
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

#[test]
fn checked_init_rejects_empty_ack_wrong_echo_and_config_nack() {
    for reject_config in [false, true] {
        let (device, mut port, _slave) = terminal();
        let responder = thread::spawn(move || {
            assert_eq!(command(&mut port), (1, vec![]));
            if reject_config {
                port.write_all(&[0xaa, 0x55, 0x80, 1, 1, 0x80]).unwrap();
                assert_eq!(command(&mut port).0, 2);
                // Duplicate INIT acknowledgment, then CONFIG NACK (error 1).
                port.write_all(&[
                    0xaa, 0x55, 0x80, 1, 1, 0x80, 0xaa, 0x55, 0x81, 2, 2, 1, 0x80,
                ])
                .unwrap();
            } else {
                port.write_all(&[0xaa, 0x55, 0x80, 0, 0x80, 0xaa, 0x55, 0x80, 1, 2, 0x83])
                    .unwrap();
            }
            assert_eq!(command(&mut port), (0xff, vec![]));
        });
        let result = Motor::open_for_hunt(
            &MotorConfig {
                device,
                ..Default::default()
            },
            true,
        );
        let expected = if reject_config {
            "CONFIG ACK"
        } else {
            "INIT ACK"
        };
        assert!(result.err().unwrap().to_string().contains(expected));
        responder.join().unwrap();
    }
}

#[test]
fn strict_motion_requires_both_replies_and_latches_lost_link() {
    for (requested, failure) in [
        (0x10, "silent"),
        (0x10, "truncated"),
        (0x10, "bad_checksum"),
        (0x10, "other"),
        (0x10, "nack"),
        (0x11, "nack"),
        (0x12, "silent"),
    ] {
        let (device, mut port, _slave) = terminal();
        let responder = thread::spawn(move || {
            acknowledge_start(&mut port);
            for id in [0, 1] {
                let (cmd, data) = command(&mut port);
                assert_eq!((cmd, data[0]), (requested, id));
            }
            reply(&mut port, 0x80, &[requested]);
            match failure {
                "silent" => {}
                "bad_checksum" => port
                    .write_all(&[0xaa, 0x55, 0x80, 1, requested, 0xff])
                    .unwrap(),
                "truncated" => port.write_all(&[0xaa, 0x55, 0x80, 1, requested]).unwrap(),
                "other" => reply(&mut port, 0x80, &[2]),
                "nack" => {
                    reply(&mut port, 0x81, &[requested, 1]);
                    // A later ACK must never mask this refusal.
                    reply(&mut port, 0x80, &[requested]);
                }
                _ => unreachable!(),
            }
            for id in [0, 1] {
                assert_eq!(command(&mut port), (0x12, vec![id]));
            }
            port
        });
        let mut motor = supervised(device);
        let start = Instant::now();
        match requested {
            0x10 => motor.drive(60, 60),
            0x11 => motor.standby(),
            0x12 => motor.brake(),
            _ => unreachable!(),
        }
        assert!(motor.faulted(), "{failure}");
        assert!(start.elapsed() < Duration::from_millis(340));
        assert_eq!(motor.motion(), Motion::Brake);
        let mut port = responder.join().unwrap();
        reply(&mut port, 0x80, &[requested]); // late ACK
        motor.forward(100);
        for id in [0, 1] {
            assert_eq!(command(&mut port), (0x12, vec![id]));
        }
        drop(motor);
        assert_eq!(command(&mut port), (0xff, vec![]));
    }
}

#[test]
fn confirms_repeated_pairs_after_serial_noise() {
    let (device, mut port, _slave) = terminal();
    let responder = thread::spawn(move || {
        acknowledge_start(&mut port);
        for expected in [0x11, 0x10, 0x10, 0x12, 0x11] {
            for id in [0, 1] {
                let (cmd, data) = command(&mut port);
                assert_eq!((cmd, data[0]), (expected, id));
            }
            port.write_all(&[0x55, 0xaa, 0x55, 0x80, 255, 0xaa])
                .unwrap();
            for _ in 0..2 {
                reply(&mut port, 0x80, &[expected]);
            }
        }
        assert_eq!(command(&mut port), (0xff, vec![]));
    });
    let mut motor = supervised(device);
    motor.standby();
    motor.forward(30);
    motor.right(10);
    motor.brake();
    motor.standby();
    assert_eq!(motor.motion(), Motion::Standby);
    assert!(!motor.faulted());
    drop(motor);
    responder.join().unwrap();
}

#[test]
fn preflight_requests_only_sensing_and_closes_without_reset() {
    use akars::motor::{ChassisProbe, Geometry};
    let (device, mut port, _slave) = terminal();
    let responder = thread::spawn(move || {
        assert_eq!(command(&mut port), (0x21, vec![]));
        reply(&mut port, 0x91, &[0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(command(&mut port), (0x04, vec![]));
        reply(&mut port, 0x94, &[2, 108, 6, 214]);
        port
    });
    let probe = ChassisProbe::open(&device).unwrap();
    assert!(probe.status().unwrap().idle());
    assert_eq!(
        probe.geometry().unwrap(),
        Geometry {
            diameter: 620,
            track: 1750
        }
    );
    drop(probe);
    let mut port = responder.join().unwrap();
    assert_eq!(
        port.read(&mut [0; 5]).unwrap_err().kind(),
        std::io::ErrorKind::WouldBlock
    );
}

#[test]
fn wheel_status_requires_a_coherent_controller_state() {
    let (device, mut port, _slave) = terminal();
    let responder = thread::spawn(move || {
        acknowledge_start(&mut port);
        for frame in [[3, 0, 80, 255, 249, 0, 0], [1, 0, 0, 0, 0, 0, 0]] {
            assert_eq!(command(&mut port), (0x21, vec![]));
            reply(&mut port, 0x91, &frame);
        }
        for id in [0, 1] {
            assert_eq!(command(&mut port), (0x12, vec![id]));
        }
        assert_eq!(command(&mut port), (0xff, vec![]));
    });
    let mut motor = supervised(device);
    assert_eq!(motor.sample_wheels().unwrap().rpm, [80, -7]);
    assert!(motor.sample_wheels().is_none());
    assert!(motor.faulted());
    assert_eq!(motor.motion(), Motion::Brake);
    drop(motor);
    responder.join().unwrap();
}

#[test]
fn arm_query_skips_echo_invalid_ascii_and_another_id() {
    let (device, mut port, _slave) = terminal();
    let mut arm = Arm::open(&device, 115200).unwrap();
    assert_eq!(arm.query_position(3), None);
    let responder = thread::spawn(move || {
        assert_eq!(read(&mut port, 9), b"#002PRAD!");
        port.write_all(b"#002PRAD!\xff#001P1300!#+02P1400!#002P1500T300!#002P09#002P0950!\r\n")
            .unwrap();
        port
    });
    assert_eq!(arm.query_position(2), Some(950));
    assert!(!arm.faulted());
    responder.join().unwrap();
}
