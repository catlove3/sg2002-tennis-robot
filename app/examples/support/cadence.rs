//! Offline comparison of stopping previews. No access to ground-truth
//! position, future frames, servo state or devices. Only the delay just
//! measured and previous capture timestamps are available here.
use std::time::Duration;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) enum Rule {
    #[default]
    Fixed,
    HalfPeriod,
    DelayFloor,
    Combined,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Cadence {
    rule: Rule,
    nominal_us: u64,
    previous: Option<Duration>,
    intervals: [u64; 5],
    pointer: usize,
}

impl Cadence {
    pub(super) fn new(rule: Rule, nominal_us: u64) -> Self {
        Self {
            rule,
            nominal_us,
            intervals: [nominal_us; 5],
            ..Self::default()
        }
    }

    pub(super) fn preview(&mut self, fixed: u64, stamp: Duration, delay: Duration) -> Duration {
        if self.rule == Rule::Fixed || fixed == 0 {
            return Duration::from_millis(fixed);
        }
        if let Some(t) = self.previous {
            let dt = stamp.saturating_sub(t).as_micros() as u64;
            if (1..=240_000).contains(&dt) {
                self.intervals[self.pointer] = dt;
                self.pointer = (self.pointer + 1) % 5;
            } else {
                self.intervals.fill(self.nominal_us);
            }
        }
        self.previous = Some(stamp);
        let mut intervals = self.intervals;
        intervals.sort_unstable();
        let median = intervals[2];
        // Only correct the additional sampling phase. The production
        // controller already adds the current frame's processing delay.
        let mut lead = fixed;
        if matches!(self.rule, Rule::HalfPeriod | Rule::Combined) {
            lead += (median.saturating_sub(self.nominal_us) + 1000) / 2000;
        }
        if matches!(self.rule, Rule::DelayFloor | Rule::Combined)
            && (delay >= Duration::from_millis(40) || median >= 60_000)
        {
            lead = lead.max(100);
        }
        Duration::from_millis(lead.min(180))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(dt: u64) -> Duration {
        Duration::from_millis(dt)
    }

    #[test]
    fn does_not_readd_current_processing_delay() {
        let mut x = Cadence::new(Rule::HalfPeriod, 40_000);
        for t in [0, 80, 160] {
            assert_eq!(x.preview(75, ms(t), ms(55)), ms(75));
        }
        assert_eq!(x.preview(75, ms(240), ms(55)), ms(95));
        assert_eq!(x.preview(175, ms(320), ms(55)), ms(180));
        assert_eq!(x.preview(75, ms(590), ms(55)), ms(75));
    }

    #[test]
    fn floor_never_enables_preview_or_reduces_calibration() {
        let mut x = Cadence::new(Rule::DelayFloor, 45_000);
        assert_eq!(x.preview(0, ms(0), ms(70)), ms(0));
        assert_eq!(x.preview(55, ms(64), ms(55)), ms(100));
        assert_eq!(x.preview(55, ms(110), ms(10)), ms(55));
        assert_eq!(x.preview(128, ms(150), ms(55)), ms(128));
    }
}
