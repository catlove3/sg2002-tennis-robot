    fn predictive_vision(&self) -> bool { true }
    fn capture_in_stride(&mut self, kind: Kind, key: u32) -> Result<Frame, Fault> {
        use tennis_route::control::GAP_US;
        let frame = self.capture(kind, key)?;
        let delay = frame.before + frame.after;
        let budget = GAP_US as f64 * 1e-6;
        if delay >= budget / 2. || !frame.detections.points().is_empty()
            || frame.detections.edge_hint() != 0 {
            return Ok(frame);
        }
        let mut next = self.capture(kind, 1400 + key)?;
        next.before += delay;
        if next.before + next.after >= budget {
            return Err(Fault::Deadline);
        }
        self.gap = true;
        Ok(next)
    }
