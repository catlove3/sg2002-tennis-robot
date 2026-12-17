//! Independent brake request when the camera, inference or logging stalls.
//! This best-effort host thread cannot handle a kernel hang, power loss,
//! blocked UART driver or a disconnected controller.

use super::{encode, CMD_BRAKE, CMD_RESET, CMD_SET_SPEED, CMD_STOP};
use std::io;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

type WriteFrame = Box<dyn FnMut(&[u8]) -> io::Result<()> + Send>;
struct State {
    write: WriteFrame,
    until: Option<Instant>,
    fault: bool,
    closed: bool,
}

impl State {
    fn trip(&mut self) {
        self.until = None;
        self.fault = true;
        for id in [0, 1] {
            let _ = (self.write)(&encode(CMD_BRAKE, &[id]));
        }
    }

    fn expire(&mut self, now: Instant) {
        if self.until.is_some_and(|deadline| deadline <= now) {
            self.trip();
        }
    }
}

pub(super) struct Watchdog {
    shared: Arc<(Mutex<State>, Condvar)>,
    worker: Option<JoinHandle<()>>,
    timeout: Duration,
}

impl Watchdog {
    pub(super) fn start(timeout: Duration, write: WriteFrame) -> io::Result<Self> {
        let shared = Arc::new((
            Mutex::new(State {
                write,
                until: None,
                fault: false,
                closed: false,
            }),
            Condvar::new(),
        ));
        let thread_state = shared.clone();
        let worker = thread::Builder::new()
            .name("motor-timeout".into())
            .spawn(move || {
                let (lock, wake) = &*thread_state;
                let mut s = lock.lock().unwrap();
                while !s.closed {
                    s.expire(Instant::now());
                    s = if let Some(deadline) = s.until {
                        let left = deadline.saturating_duration_since(Instant::now());
                        wake.wait_timeout(s, left).unwrap().0
                    } else {
                        wake.wait(s).unwrap()
                    };
                }
            })?;
        Ok(Self {
            shared,
            timeout,
            worker: Some(worker),
        })
    }

    pub(super) fn send(&self, cmd: u8, payload: &[u8]) -> io::Result<()> {
        let (lock, wake) = &*self.shared;
        let mut s = lock.lock().unwrap();
        // A delayed main thread must not renew an already expired command
        // before the watchdog worker gets its timeslice.
        let now = Instant::now();
        s.expire(now);
        if cmd == CMD_SET_SPEED && s.fault {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "drive inhibited after motor fault",
            ));
        }
        if let Err(e) = (s.write)(&encode(cmd, payload)) {
            s.trip();
            return Err(e);
        }
        if cmd == CMD_SET_SPEED {
            s.until = Some(now + self.timeout);
        } else if cmd == CMD_RESET || (matches!(cmd, CMD_STOP | CMD_BRAKE) && payload == [1]) {
            // Both wheel commands have now been sent.
            s.until = None;
        }
        wake.notify_one();
        Ok(())
    }

    pub(super) fn faulted(&self) -> bool {
        let mut s = self.shared.0.lock().unwrap();
        s.expire(Instant::now());
        s.fault
    }
}

impl Drop for Watchdog {
    fn drop(&mut self) {
        let (lock, wake) = &*self.shared;
        {
            let mut s = lock.lock().unwrap();
            if s.until.is_some() {
                s.trip();
            }
            s.closed = true;
            wake.notify_one();
        }
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;

    #[test]
    fn stalled_main_thread_sends_two_brakes_and_latches_fault() {
        let (tx, rx) = mpsc::channel();
        let guard = Watchdog::start(
            Duration::from_millis(20),
            Box::new(move |b| {
                tx.send(b.to_vec()).unwrap();
                Ok(())
            }),
        )
        .unwrap();
        guard.send(CMD_SET_SPEED, &[0, 0, 20]).unwrap();
        assert_eq!(rx.recv().unwrap(), encode(CMD_SET_SPEED, &[0, 0, 20]));
        for id in [0, 1] {
            assert_eq!(
                rx.recv_timeout(Duration::from_secs(2)).unwrap(),
                encode(CMD_BRAKE, &[id])
            );
        }
        assert!(guard.faulted());
        assert!(guard.send(CMD_SET_SPEED, &[1, 0, 10]).is_err());
        assert!(rx.try_recv().is_err());
    }

    #[test]
    fn normal_stop_disarms_guard_while_arm_is_busy() {
        let guard = Watchdog::start(Duration::from_millis(100), Box::new(|_| Ok(()))).unwrap();
        guard.send(CMD_SET_SPEED, &[1, 0, 10]).unwrap();
        for id in [0, 1] {
            guard.send(CMD_STOP, &[id]).unwrap();
        }
        thread::sleep(Duration::from_millis(130));
        assert!(!guard.faulted());
    }

    #[test]
    fn write_failure_inhibits_further_drive() {
        let guard = Watchdog::start(
            Duration::from_secs(1),
            Box::new(|b| {
                if b[2] == CMD_SET_SPEED {
                    Err(io::ErrorKind::BrokenPipe.into())
                } else {
                    Ok(())
                }
            }),
        )
        .unwrap();
        assert!(guard.send(CMD_SET_SPEED, &[0, 0, 30]).is_err());
        assert!(guard.faulted());
        guard.send(CMD_STOP, &[1]).unwrap();
    }
}
