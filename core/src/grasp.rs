//! Stationary ball decisions on the same EKF track as the approach.
use super::{Backend, Decision, Driver, Leg, Options, Polar, Readout, Window};
use crate::{world::Landmark, Fault, GRIP};

#[derive(Clone, Copy)]
pub(super) struct GraspFix {
    raw: Polar,
    at_stop: Polar,
    sigma_m: f64,
}

pub(super) enum GraspView {
    Settling,
    Unresolved,
    Measured(GraspFix),
}

// Same delivery tolerance as Tracker::at_exposure. Only a non-overlapping
// read belongs to the available wheel history. Put a short scheduling gap
// before exposure, exactly as Readout::exposure does for a delayed frame.
fn serial_lead(before: f64, after: f64, wait: f64) -> Result<f64, Fault> {
    let gap = wait - (before + after);
    if !(-1e-9..=0.002).contains(&gap) {
        return Err(Fault::BadFrame);
    }
    Ok(before + gap.max(0.))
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
        let tail = self.to_exposure(frame)?.ok_or(Fault::BadFrame)?;
        let still = stationary
            && self.model.measured_max()? <= 0.005
            && self.last_travel.iter().all(|x| x.abs() < 0.001);
        let raw =
            Window::candidate(obs.evidence).filter(|_| still && frame.detections.edge_hint() == 0);
        let matched = if let Some(p) = raw {
            let motion = self.measured_motion(frame);
            self.state
                .fuse(leg, frame, Some(start), Some(motion))?
                .is_some_and(|(ray, _)| ray == p)
        } else {
            false
        };
        tail.apply(&mut self.state)?;
        let end = self.odometry.as_ref().ok_or(Fault::BadFrame)?.boundary();
        self.state.world.advance_balls(end)?;
        if !still {
            return Ok(GraspView::Settling);
        }
        let Some(raw) = raw.filter(|_| matched) else {
            return Ok(GraspView::Unresolved);
        };
        let target = self
            .state
            .world
            .target(Landmark::Ball(leg.id))
            .ok_or(Fault::InvalidState)?;
        Ok(GraspView::Measured(GraspFix {
            raw,
            at_stop: self
                .model
                .stopped_pose(self.state.pose())
                .predict(self.state.aim(leg)),
            sigma_m: target.relative_sigma_m,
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
            sigma_m,
        }) = fix
        else {
            return self.reset_hits();
        };
        // When a metered feed follows inspection, its distance comes from
        // the four fixes. Shift the inspection point by at most one range
        // tolerance if both rays support the remaining feed. Corrections
        // below still use the nominal stand and never inherit this shift.
        let stand = GRIP + ahead;
        let feed = if ahead > 0.
            && (raw.range - at_stop.range).abs() <= opt.range_tolerance
            && [raw, at_stop]
                .iter()
                .all(|p| (0.025..=0.110).contains(&(p.range - GRIP)))
        {
            ahead + (at_stop.range - stand).clamp(-opt.range_tolerance, opt.range_tolerance)
        } else {
            ahead
        };
        // Bound both axes using the trace of the *relative* covariance.
        // It includes yaw uncertainty and pose/ball cross-correlation.
        let width = opt
            .range_tolerance
            .min((GRIP + feed) * opt.bearing_tolerance.sin());
        if !(0.0..=0.5 * width).contains(&sigma_m) {
            return self.reset_hits();
        }
        let inside = |p: Polar| {
            (p.range - GRIP - feed).abs() <= opt.range_tolerance
                && p.bearing.abs() <= opt.bearing_tolerance
        };
        if inside(raw) && inside(at_stop) {
            // Only this exposure can earn a hit. Test stability and aim the
            // optional metered feed with the posterior, never the raw box.
            // Each of the four views already has a measured wheel stop.
            return self.jaw_point(at_stop, exposure, opt, feed, 0.);
        }
        // Suppress each disputed axis separately. A noisy distance must not
        // add a backward command to a well-supported turn, or vice versa.
        let agrees = |a: f64, b: f64, tol: f64| a * b > 0. && a.abs() > tol && b.abs() > tol;
        let radial = agrees(
            raw.range - stand,
            at_stop.range - stand,
            opt.range_tolerance,
        );
        let turn = agrees(raw.bearing, at_stop.bearing, opt.bearing_tolerance);
        if !(radial || turn)
            || !(0.148..=0.249).contains(&(raw.range - ahead))
            || raw.bearing.abs() > 0.23
        {
            return self.reset_hits();
        }
        let trim = Polar {
            range: if radial { at_stop.range } else { stand },
            bearing: if turn { at_stop.bearing } else { 0. },
        };
        // Retain the two consistent, same-sign observations required by suggest().
        self.jaw_point(trim, exposure, opt, ahead, 0.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serial_gap_uses_the_delivery_clock_without_accepting_a_queued_frame() {
        assert_eq!(serial_lead(0.010, 0.050, 0.010 + 0.050), Ok(0.010));
        assert!((serial_lead(0.010, 0.050, 0.0615).unwrap() - 0.0115).abs() < 1e-9);
        for wait in [0.0599, 0.0621, f64::NAN] {
            assert_eq!(serial_lead(0.010, 0.050, wait), Err(Fault::BadFrame));
        }
    }

    #[test]
    fn a_prediction_cannot_confirm_or_correct_without_agreement() {
        let centre = Polar {
            range: GRIP,
            bearing: 0.,
        };
        let near = Polar {
            range: GRIP - 0.030,
            ..centre
        };
        let fix = |raw, at_stop, sigma_m| {
            Some(GraspFix {
                raw,
                at_stop,
                sigma_m,
            })
        };
        for disputed in [
            None,
            fix(centre, near, 0.003),
            fix(near, centre, 0.003),
            fix(centre, centre, 0.015),
        ] {
            let mut gate = Window::default();
            for i in 1..10 {
                let t = i as f64 * 0.10;
                gate.advance(t).unwrap();
                assert!(matches!(
                    gate.filtered_jaw(disputed, t, Options::example(), 0.),
                    Decision::Wait
                ));
            }
            assert_eq!(gate.hits, 0);
        }
    }
}
