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
