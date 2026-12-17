//! Scoped time budget for the synchronous hunter and its arm/pulse waits.
//! Separate from the motor watchdog. Neither one can preempt a stuck kernel.

use std::cell::Cell;
use std::io;
use std::time::{Duration, Instant};

thread_local! {
    static UNTIL: Cell<Option<Instant>> = const { Cell::new(None) };
}

pub(super) fn expired() -> bool {
    UNTIL.get().is_some_and(|t| Instant::now() >= t)
}

pub(super) fn with_limit<T>(
    limit: Option<Duration>,
    run: impl FnOnce() -> io::Result<T>,
) -> io::Result<T> {
    let Some(limit) = limit else { return run() };
    let until = Instant::now()
        .checked_add(limit)
        .filter(|_| !limit.is_zero())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "invalid time limit"))?;
    // Restore even when a mock unwinds. Nested scopes can only shorten a limit.
    struct Reset(Option<Instant>);
    impl Drop for Reset {
        fn drop(&mut self) {
            UNTIL.set(self.0);
        }
    }
    let _reset = Reset(UNTIL.get());
    UNTIL.set(Some(UNTIL.get().map_or(until, |old| old.min(until))));
    run()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::{Motion, Motor};

    #[test]
    fn a_deadline_stops_a_pulse_without_cancelling_other_runs() {
        let mut motor = Motor::mock();
        let started = Instant::now();
        with_limit(Some(Duration::from_millis(35)), || {
            super::super::drive_for(&mut motor, 25, 25, 2500);
            assert!(expired());
            assert!(super::super::stop_requested());
            assert!(!std::thread::spawn(expired).join().unwrap());
            assert_eq!(motor.motion(), Motion::Brake);
            Ok(())
        })
        .unwrap();
        assert!(started.elapsed() < Duration::from_secs(2));
        assert!(!super::super::stop_requested());
        assert!(with_limit(Some(Duration::ZERO), || Ok(())).is_err());
    }
}
