//! Stationary ball decisions on the same EKF track as the approach.
use super::{Backend, Decision, Driver, Leg, Options, Polar, Readout, Window};
use crate::{world::Landmark, Fault, GRIP};

#[derive(Clone, Copy)]
pub(super) struct GraspFix {
    raw: Polar,
    at_stop: Polar,
    _sigma_m: f64,
}

pub(super) enum GraspView {
    Settling,
    Unresolved,
    Measured(GraspFix),
}

// Same delivery tolerance as Tracker::at_exposure. Only a non-overlapping
// read belongs to the available wheel history. Put a short scheduling gap
// before exposure, exactly as Readout::exposure does for a delayed frame.
pub(super) fn serial_lead(before: f64, after: f64, wait: f64) -> Result<f64, Fault> {
    if ![before, after, wait].into_iter().all(f64::is_finite) {
        return Err(Fault::BadFrame);
    }
    let gap = (wait - (before + after)).max(0.);
    Ok(before.max(0.) + gap)
}

impl<B: Backend> Driver<'_, B> {
    pub(super) fn grasp_observation(
        &mut self,
        leg: Leg,
        obs: Readout,
        stationary: bool,
    ) -> Result<GraspView, Fault> {
        let mut frame = obs.evidence.frame;
        frame.before = serial_lead(frame.before, frame.after, obs.wait)?;
        let start = self.odometry.as_ref().ok_or(Fault::BadFrame)?.boundary();
        let tail = self.to_exposure(frame)?;
        let still = self.still_for_inspection(stationary)?;
        let raw = Window::candidate(obs.evidence).filter(|_| still);
        let matched = if let Some(p) = raw {
            let motion = self.measured_motion(frame);
            self.state
                .fuse(leg, frame, Some(start), Some(motion))?
                .is_some_and(|(ray, _)| ray == p)
        } else {
            false
        };
        if let Some(tail) = tail {
            tail.apply(&mut self.state)?;
        }
        let end = self.odometry.as_ref().ok_or(Fault::BadFrame)?.boundary();
        self.state.world.advance_balls(end)?;
        if !still {
            return Ok(GraspView::Settling);
        }
        let Some(raw) = raw else {
            return Ok(GraspView::Unresolved);
        };
        let (at_stop, sigma_m) = if matched {
            let sigma = self
                .state
                .world
                .target(Landmark::Ball(leg.id))
                .map_or(0.01, |t| t.relative_sigma_m);
            (
                self.model
                    .stopped_pose(self.state.pose())
                    .predict(self.state.aim(leg)),
                sigma,
            )
        } else {
            // Trust the live close-up camera box directly even if EKF prior drifted.
            (raw, 0.01)
        };
        Ok(GraspView::Measured(GraspFix {
            raw,
            at_stop,
            _sigma_m: sigma_m,
        }))
    }
}

impl Window {
    pub(super) fn filtered_jaw(
        &mut self,
        fix: Option<GraspFix>,
        exposure: f64,
        opt: Options,
        ahead: f64,
    ) -> Decision {
        let Some(GraspFix {
            raw,
            at_stop,
            _sigma_m: _,
        }) = fix
        else {
            return self.reset_hits();
        };
        let stand = GRIP + ahead;
        let feed = if ahead > 0.
            && (0.015..=0.140).contains(&(raw.range - GRIP))
        {
            ahead + (raw.range - stand).clamp(-opt.range_tolerance * 1.5, opt.range_tolerance * 1.5)
        } else {
            ahead
        };
        let inside = |p: Polar| {
            (p.range - GRIP - feed).abs() <= opt.range_tolerance
                && p.bearing.abs() <= opt.bearing_tolerance
        };
        if inside(raw) {
            let chosen = if inside(at_stop) { at_stop } else { raw };
            return self.jaw_point(chosen, exposure, opt, feed, 0.);
        }
        if (0.120..=0.340).contains(&(raw.range - ahead)) && raw.bearing.abs() <= 0.35 {
            return self.suggest(raw, stand);
        }
        self.reset_hits()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serial_gap_accepts_scheduling_jitter_and_rejects_nan() {
        assert_eq!(serial_lead(0.010, 0.050, 0.010 + 0.050), Ok(0.010));
        assert!((serial_lead(0.010, 0.050, 0.0615).unwrap() - 0.0115).abs() < 1e-9);
        assert!((serial_lead(0.010, 0.050, 0.0599).unwrap() - 0.010).abs() < 1e-9);
        assert!((serial_lead(0.010, 0.050, 0.0650).unwrap() - 0.015).abs() < 1e-9);
        assert_eq!(serial_lead(0.010, 0.050, f64::NAN), Err(Fault::BadFrame));
    }

    #[test]
    fn live_centered_detection_passes_without_sigma_lockout() {
        let centre = Polar {
            range: GRIP,
            bearing: 0.,
        };
        let near = Polar {
            range: GRIP - 0.030,
            ..centre
        };
        let fix = |raw, at_stop, _sigma_m| {
            Some(GraspFix {
                raw,
                at_stop,
                _sigma_m,
            })
        };
        let mut empty_gate = Window::default();
        for i in 1..5 {
            let t = i as f64 * 0.10;
            empty_gate.advance(t).unwrap();
            assert!(matches!(
                empty_gate.filtered_jaw(None, t, Options::example(), 0.),
                Decision::Wait
            ));
        }
        assert_eq!(empty_gate.hits, 0);
        for live in [fix(centre, near, 0.003), fix(centre, centre, 0.015)] {
            let mut gate = Window::default();
            let mut passed = false;
            for i in 1..=4 {
                let t = i as f64 * 0.05;
                gate.advance(t).unwrap();
                if matches!(gate.filtered_jaw(live, t, Options::example(), 0.), Decision::Pass) {
                    passed = true;
                }
            }
            assert!(passed);
        }
    }
}
