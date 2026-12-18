// GET_ENCODER, as in B07/encoder-probe. Both shaft counts come from one reply.
// Use the existing reader, ACK policy, watchdog and failure latch.
fn shaft_pair(payload: &[u8]) -> io::Result<[i32; 2]> {
    let [a, b, c, d, e, f, g, h]: [u8; 8] = payload
        .try_into()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidData, "invalid encoder reply"))?;
    Ok([
        i32::from_be_bytes([a, b, c, d]),
        i32::from_be_bytes([e, f, g, h]),
    ])
}

impl Motor {
    pub(crate) fn counts(&mut self) -> io::Result<[i32; 2]> {
        const GET_ENCODER: u8 = 0x22;
        if !self.supervised_ack() || self.faulted() || crate::robot::stop_requested() {
            return Err(io::Error::other("encoder link inactive"));
        }
        let deadline = Instant::now() + Duration::from_millis(20);
        self.send_frame(GET_ENCODER, &[]);
        if self.faulted() {
            return Err(io::Error::other("encoder request failed"));
        }
        let port = self
            .port
            .as_ref()
            .ok_or_else(|| io::Error::other("encoder port"))?;
        let pair = protocol::wait_for(port, GET_ENCODER, GET_ENCODER, deadline)
            .and_then(|payload| shaft_pair(&payload));
        if let Err(e) = pair {
            self.trip(GET_ENCODER, e);
            return Err(io::Error::other("invalid or missing GET_ENCODER"));
        }
        pair
    }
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
