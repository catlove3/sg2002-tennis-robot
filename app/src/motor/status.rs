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
    /// Only for a synchronized controller. Querying must not refresh the
    /// drive timeout. Any error invalidates link state and inhibits motion.
    pub fn sample_wheels(&mut self) -> Option<ChassisStatus> {
        if !self.require_ack || self.faulted() || crate::robot::stop_requested() {
            return None;
        }
        self.send_frame(GET_STATUS, &[]);
        if self.faulted() {
            return None;
        }
        let reply = protocol::wait_for(
            self.port.as_ref()?,
            GET_STATUS,
            STATUS,
            Instant::now() + MOTION_TIMEOUT,
        )
        .and_then(|p| ChassisStatus::decode(&p));
        match reply {
            Ok(status)
                if matches!(status.state, 2 | 3) && !matches!(status.distance, Some((true, _))) =>
            {
                Some(status)
            }
            Ok(status) => {
                self.trip(
                    GET_STATUS,
                    io::Error::other(format!("unexpected controller state {status:?}")),
                );
                None
            }
            Err(e) => {
                self.trip(GET_STATUS, e);
                None
            }
        }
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
