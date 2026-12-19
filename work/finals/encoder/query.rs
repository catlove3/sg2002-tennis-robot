const GET_ENCODER: u8 = 0x22;

// Every exchange is read-only. The ESP32 handles requests in order but has
// no sequence numbers. Never issue a second 0x22 until a distinct STATUS
// reply has separated it from any late bytes of the previous one.
fn read_counts(
    start: Instant,
    mut ask: impl FnMut(u8, u8, Instant) -> io::Result<Vec<u8>>,
) -> io::Result<(Instant, [i32; 2])> {
    let end = start + MOTION_TIMEOUT;
    // Start resynchronization after one normal poll interval. The stock
    // motor link deadline covers the entire exchange, including recovery.
    let early = start + Duration::from_millis(9);
    match ask(GET_ENCODER, GET_ENCODER, early) {
        Ok(bytes) => return Ok((start, shaft_pair(&bytes)?)),
        Err(e) if e.kind() == io::ErrorKind::TimedOut => {}
        Err(e) => return Err(e),
    }
    let state = ChassisStatus::decode(&ask(GET_STATUS, STATUS, end)?)?;
    if !matches!(state.state, 2 | 3) || matches!(state.distance, Some((true, _))) {
        return Err(io::Error::other("unsafe encoder recovery state"));
    }
    let sent = Instant::now();
    let bytes = ask(GET_ENCODER, GET_ENCODER, end)?;
    Ok((sent, shaft_pair(&bytes)?))
}

impl Motor {
    pub(crate) fn counts(&mut self) -> io::Result<(Instant, [i32; 2])> {
        match self.count_exchange() {
            Ok(pair) => return Ok(pair),
            Err(err) if err.kind() == io::ErrorKind::TimedOut && !self.faulted()
                && !crate::robot::stop_requested() => {}
            Err(err) => {
                self.trip(GET_ENCODER, err);
                return Err(io::Error::other("invalid GET_ENCODER"));
            }
        }
        // Both brake ACKs separate old bytes from the stationary query.
        // Never replay a drive command, invent counts, or clear a link fault.
        self.brake();
        if self.faulted() || crate::robot::stop_requested() {
            return Err(io::Error::other("encoder recovery brake failed"));
        }
        let fresh = self.count_exchange();
        if let Err(err) = fresh {
            self.trip(GET_ENCODER, err);
            return Err(io::Error::other("encoder unavailable after brake"));
        }
        println!("TEN_ENCODER_RESUMED after_brake");
        fresh
    }

    fn count_exchange(&mut self) -> io::Result<(Instant, [i32; 2])> {
        read_counts(Instant::now(), |cmd, reply, deadline| {
            if !self.supervised_ack() || self.faulted() || crate::robot::stop_requested() {
                return Err(io::Error::other("encoder link inactive"));
            }
            if Instant::now() >= deadline {
                return Err(io::ErrorKind::TimedOut.into());
            }
            self.send_frame(cmd, &[]);
            if self.faulted() {
                return Err(io::Error::other("encoder request failed"));
            }
            let port = self.port.as_ref().ok_or_else(|| io::Error::other("encoder port"))?;
            protocol::wait_for(port, cmd, reply, deadline)
        })
    }
}

#[test]
fn encoder_recovers_once_only_across_a_valid_status_reply() {
    let t = Instant::now();
    for (state, success) in [(2, true), (3, true), (0, false)] {
        let mut calls = vec![];
        let result = read_counts(t, |cmd, reply, deadline| {
            calls.push((cmd, reply));
            assert!(deadline <= t + MOTION_TIMEOUT);
            match calls.len() {
                1 => Err(io::ErrorKind::TimedOut.into()),
                2 => Ok(vec![state, 0, 0, 0, 0]),
                3 => Ok(vec![0, 0, 0, 7, 0, 0, 0, 9]),
                _ => panic!(),
            }
        });
        assert_eq!(&calls[..2], &[(0x22, 0x22), (GET_STATUS, STATUS)]);
        if success {
            assert_eq!(calls[2], (0x22, 0x22));
            assert_eq!(result.unwrap().1, [7, 9]);
        } else {
            assert_eq!(calls.len(), 2);
            assert!(result.is_err());
        }
    }
    let mut n = 0;
    let result = read_counts(t, |_, _, _| {
        n += 1;
        if n == 2 { Ok(vec![2, 0, 0, 0, 0]) } else { Err(io::ErrorKind::TimedOut.into()) }
    });
    assert!(result.is_err());
    assert_eq!(n, 3);
    let mut n = 0;
    assert!(read_counts(t, |_, _, _| {
        n += 1;
        Err(io::Error::other("NACK"))
    }).is_err());
    assert_eq!(n, 1);
}
