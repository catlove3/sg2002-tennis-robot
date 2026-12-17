//! An optional stop-only preview. The live controller still requires a
//! measured area, centering, and dwell before authorizing a grasp.

use crate::{config::GrabConfig, motor::Motion, tracking::Estimate};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Preview {
    until: Option<Instant>,
}

impl Preview {
    pub(super) fn reset(&mut self) {
        self.until = None;
    }

    pub(super) fn stop(
        &mut self,
        estimate: Estimate,
        previous: Motion,
        grab: &GrabConfig,
        lead: Duration,
        delay: Duration,
        now: Instant,
    ) -> bool {
        if lead.is_zero() {
            self.reset();
            return false;
        }
        if self.until.is_some_and(|end| now < end) {
            return true;
        }
        self.reset();
        // Inside the last 10% of the area threshold, re-evaluate from
        // rest after each new straight drive command. This is frame-based,
        // not a guaranteed physical step length.
        if estimate.hits < 3
            || (estimate.range_rate >= 0.0 && estimate.area < 0.9 * grab.grab_area)
            || !matches!(previous, Motion::Drive(l, r) if l == r && l > 0)
        {
            return false;
        }
        // Depth proxy in units of 1 / sqrt(area). The explicit lead accounts
        // for exposure/capture latency, stopping lag and sample quantization.
        // The measured inference/copy delay is added once, at runtime.
        let z = estimate.area.sqrt().recip();
        let target = grab.grab_area.sqrt().recip();
        let horizon = (lead + delay).min(Duration::from_millis(250)).as_secs_f32();
        let advance = (-estimate.range_rate * horizon).min(0.22 * z);
        if z - advance > target && estimate.area < 0.9 * grab.grab_area {
            return false;
        }
        // Brake, let the wheels settle, then return to closed-loop sensing.
        // This function cannot drive forward, reverse or engage the gripper.
        self.until =
            Some(now + (lead * 2).clamp(Duration::from_millis(120), Duration::from_millis(300)));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lead_is_opt_in_and_cannot_start_motion_or_fire_at_a_distance() {
        let mut preview = Preview::default();
        let cfg = GrabConfig {
            grab_area: 0.25,
            grab_area_max: 0.26,
            ..Default::default()
        };
        let now = Instant::now();
        let mut e = Estimate {
            index: 0,
            cx: 320.0,
            area: 0.22,
            range_rate: -2.5,
            vx_px_s: 0.0,
            hits: 4,
            nis: 0.1,
        };
        let mut decide = |est, cmd, ms, at| {
            preview.stop(
                est,
                cmd,
                &cfg,
                Duration::from_millis(ms),
                Duration::from_millis(18),
                now + Duration::from_millis(at),
            )
        };
        let drive = Motion::Drive(20, 20);
        assert!(!decide(e, drive, 0, 0));
        assert!(!decide(e, Motion::Drive(20, -20), 90, 0));
        assert!(!decide(Estimate { hits: 1, ..e }, drive, 90, 0));
        assert!(!decide(
            Estimate {
                range_rate: 1.0,
                ..e
            },
            drive,
            90,
            0
        ));
        assert!(!decide(
            Estimate {
                area: 0.04,
                range_rate: -100.0,
                ..e
            },
            drive,
            90,
            0
        ));
        assert!(decide(e, drive, 90, 0));
        e.range_rate = 0.0;
        assert!(decide(e, Motion::Brake, 90, 120));
        assert!(!decide(e, Motion::Brake, 90, 181));
    }
}
