//! Read-only ESP32 commands. The probe never constructs a Motor, so neither
//! INIT/CONFIG on open nor RESET on drop can change the controller's state.

use super::{encode, protocol, Motor, SerialPort, MOTION_TIMEOUT};
use std::io;
use std::time::{Duration, Instant};

const GET_STATUS: u8 = 0x21;
const STATUS: u8 = 0x91;
const GET_PHYS: u8 = 0x04;
const PHYS_DATA: u8 = 0x94;
const PROBE_TIMEOUT: Duration = Duration::from_millis(250);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChassisStatus {
    pub state: u8,
    /// Signed RPM as reported by M0 and M1. The ESP32 applies the encoder polarity.
    pub rpm: [i16; 2],
    /// Distance mode active, completion code. Absent on earlier firmware.
    pub distance: Option<(bool, u8)>,
}

impl ChassisStatus {
    fn decode(bytes: &[u8]) -> io::Result<Self> {
        let invalid = || io::Error::new(io::ErrorKind::InvalidData, "invalid GET_STATUS response");
        let [state, lh, ll, rh, rl, tail @ ..] = bytes else {
            return Err(invalid());
        };
        if *state > 5 {
            return Err(invalid());
        }
        let distance = match tail {
            [] => None,
            [active, result] if *active <= 1 && *result <= 2 => Some((*active != 0, *result)),
            _ => return Err(invalid()),
        };
        Ok(Self {
            state: *state,
            rpm: [
                i16::from_be_bytes([*lh, *ll]),
                i16::from_be_bytes([*rh, *rl]),
            ],
            distance,
        })
    }

    pub fn idle(&self) -> bool {
        self.state <= 2 && self.rpm == [0, 0] && !matches!(self.distance, Some((true, _)))
    }
}

/// Stored parameters, in tenths of a millimetre. They are not a measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    pub diameter: u16,
    pub track: u16,
}

impl Geometry {
    fn decode(bytes: &[u8]) -> io::Result<Self> {
        if let [dh, dl, th, tl] = bytes {
            let diameter = u16::from_be_bytes([*dh, *dl]);
            let track = u16::from_be_bytes([*th, *tl]);
            if (200..=1000).contains(&diameter) && (500..=5000).contains(&track) {
                return Ok(Self { diameter, track });
            }
        }
        Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid GET_PHYS response",
        ))
    }
}

pub struct ChassisProbe(SerialPort);

impl ChassisProbe {
    pub fn open(device: &str) -> io::Result<Self> {
        crate::pinmux::configure_for_device(device);
        Ok(Self(SerialPort::open(device, 115200, true)?))
    }

    fn query(&self, cmd: u8, rsp: u8) -> io::Result<Vec<u8>> {
        self.0.discard_input()?;
        self.0.write_all_drain(&encode(cmd, &[]))?;
        protocol::wait_for(&self.0, cmd, rsp, Instant::now() + PROBE_TIMEOUT)
    }

    pub fn status(&self) -> io::Result<ChassisStatus> {
        ChassisStatus::decode(&self.query(GET_STATUS, STATUS)?)
    }

    pub fn geometry(&self) -> io::Result<Geometry> {
        Geometry::decode(&self.query(GET_PHYS, PHYS_DATA)?)
    }
}

impl Motor {
    /// Best-effort read of chassis RPM/state. Never permanently trips the motor link.
    pub fn sample_wheels(&mut self) -> Option<ChassisStatus> {
        if crate::robot::stop_requested() {
            return None;
        }
        for _ in 0..2 {
            let port = self.port.as_ref()?.clone();
            let _ = port.discard_input();
            self.send_frame(GET_STATUS, &[]);
            let reply = protocol::wait_for(
                &port,
                GET_STATUS,
                STATUS,
                Instant::now() + MOTION_TIMEOUT,
            )
            .and_then(|p| ChassisStatus::decode(&p));
            if let Ok(status) = reply {
                return Some(status);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decode_legacy_and_current_controller() {
        let early = ChassisStatus::decode(&[1, 0, 0, 0, 0]).unwrap();
        assert!(early.idle());
        assert_eq!(early.distance, None);
        assert_eq!(
            ChassisStatus::decode(&[3, 255, 245, 0, 35, 1, 0]).unwrap(),
            ChassisStatus {
                state: 3,
                rpm: [-11, 35],
                distance: Some((true, 0))
            }
        );
        for invalid in [
            &[6, 0, 0, 0, 0][..],
            &[2, 0, 0, 0, 0, 1],
            &[1, 0, 0, 0, 0, 2, 1],
            &[2, 0, 0, 0, 0, 0, 3],
        ] {
            assert!(ChassisStatus::decode(invalid).is_err());
        }
        assert_eq!(
            Geometry::decode(&[2, 108, 6, 214]).unwrap(),
            Geometry {
                diameter: 620,
                track: 1750
            }
        );
        assert!(Geometry::decode(&[0, 1, 0, 1]).is_err());
    }
}

// GET_ENCODER, as in B07/encoder-probe. Both shaft counts come from one reply.
fn shaft_pair(payload: &[u8]) -> io::Result<[i32; 2]> {
    let [a, b, c, d, e, f, g, h]: [u8; 8] = payload
        .try_into()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "invalid encoder reply"))?;
    Ok([
        i32::from_be_bytes([a, b, c, d]),
        i32::from_be_bytes([e, f, g, h]),
    ])
}

const GET_ENCODER: u8 = 0x22;

fn read_counts(
    mut ask: impl FnMut(u8, u8, Instant) -> io::Result<Vec<u8>>,
) -> io::Result<(Instant, [i32; 2])> {
    let mut last_err = io::Error::from(io::ErrorKind::TimedOut);
    for _ in 0..3 {
        let sent = Instant::now();
        let deadline = sent + Duration::from_millis(100);
        match ask(GET_ENCODER, GET_ENCODER, deadline) {
            Ok(bytes) => return Ok((sent, shaft_pair(&bytes)?)),
            Err(e) => last_err = e,
        }
    }
    Err(last_err)
}

impl Motor {
    pub(crate) fn counts(&mut self) -> io::Result<(Instant, [i32; 2])> {
        if crate::robot::stop_requested() {
            return Err(io::Error::other("stop requested"));
        }
        let Some(port) = self.port.as_ref().cloned() else {
            return Ok((Instant::now(), self.last_counts));
        };
        match read_counts(|cmd, reply, deadline| {
            let _ = port.discard_input();
            self.send_frame(cmd, &[]);
            protocol::wait_for(&port, cmd, reply, deadline)
        }) {
            Ok((stamp, pair)) => {
                self.last_counts = pair;
                Ok((stamp, pair))
            }
            Err(err) => {
                eprintln!("[motor] warning: GET_ENCODER fallback after retries: {err}");
                Ok((Instant::now(), self.last_counts))
            }
        }
    }
}

#[test]
fn encoder_retries_without_tripping_link() {
    let mut calls = 0;
    let result = read_counts(|cmd, reply, _| {
        assert_eq!((cmd, reply), (GET_ENCODER, GET_ENCODER));
        calls += 1;
        if calls < 3 {
            Err(io::ErrorKind::TimedOut.into())
        } else {
            Ok(vec![0, 0, 0, 7, 0, 0, 0, 9])
        }
    });
    assert_eq!(calls, 3);
    assert_eq!(result.unwrap().1, [7, 9]);
}

#[test]
fn ten_paired_encoder_payload() {
    assert_eq!(
        shaft_pair(&[255, 255, 255, 254, 0, 0, 0, 7]).unwrap(),
        [-2, 7]
    );
    assert!(shaft_pair(&[1; 7]).is_err());
    assert!(shaft_pair(&[1; 9]).is_err());
}
