//! ESP32 serial replies. Only the main loop reads. A stalled reply must never
//! hold the watchdog's writer lock. A single deadline covers the whole exchange.

use super::{checksum, SerialPort, FRAME_SOF0, FRAME_SOF1, RSP_ACK, RSP_NACK};
use std::io;
use std::time::Instant;

fn receive(port: &SerialPort, deadline: Instant) -> io::Result<(u8, Vec<u8>)> {
    let mut have_first = false;
    let next = || -> io::Result<u8> {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if !remaining.is_zero() {
            if let Some(byte) = port.read_byte(remaining)? {
                return Ok(byte);
            }
        }
        Err(io::ErrorKind::TimedOut.into())
    };
    loop {
        let byte = next()?;
        if !have_first || byte != FRAME_SOF1 {
            have_first = byte == FRAME_SOF0;
            continue;
        }
        let cmd = next()?;
        let len = next()?;
        // All current replies (ACK, NACK, status, dimensions) fit in 16.
        // An implausible frame must not consume the following ACKs as data.
        if len > 16 {
            have_first = len == FRAME_SOF0;
            continue;
        }
        let mut data = vec![0; usize::from(len)];
        for b in &mut data {
            *b = next()?;
        }
        let check = next()?;
        if check == checksum(cmd, len, &data) {
            return Ok((cmd, data));
        }
        have_first = check == FRAME_SOF0;
    }
}

/// The echoed command is the only correlation field in protocol v1.
/// There is no sequence number and no motor ID in an ACK.
pub(super) fn wait_for(
    port: &SerialPort,
    command: u8,
    response: u8,
    deadline: Instant,
) -> io::Result<Vec<u8>> {
    loop {
        let (cmd, payload) = receive(port, deadline)?;
        if cmd == RSP_NACK && payload.first() == Some(&command) {
            return Err(io::Error::other(format!(
                "NACK for {command:#04x}: {payload:?}"
            )));
        }
        if cmd == response && (cmd != RSP_ACK || payload == [command]) {
            return Ok(payload);
        }
    }
}
