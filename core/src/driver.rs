//! Isolated V4 adapter. Route geometry, walls and collision checks still
//! receive survey coordinates. All filter states use the bin-centred axes.
use crate::{
    course::{Course, Kind, Leg},
    geom::{Point, Polar, Pose},
    vision::Frame,
    wheels::Motion,
    world::{Landmark, Sight, World},
    Fault,
};

#[derive(Debug, Clone)]
pub struct Estimate {
    pub world: World,
    pub lens: Option<crate::lens::Lens>,
    last_us: u64,
    period: Option<f64>,
}
impl Estimate {
    pub fn start(course: &Course, lens: Option<crate::lens::Lens>) -> Result<Self, Fault> {
        Ok(Self {
            world: World::placed_course(course)?,
            lens,
            last_us: 0,
            period: None,
        })
    }
    #[cfg(test)]
    pub fn new(pose: Pose) -> Result<Self, Fault> {
        let frame = crate::field::Baseline::measure([Point::new(0., 0.), Point::new(1., 0.)])?;
        Ok(Self {
            world: World::new(frame, frame.to_field(pose), &[])?,
            lens: None,
            last_us: 0,
            period: None,
        })
    }
    pub fn pose(&self) -> Pose {
        self.world.frame.from_field(self.world.pose())
    }
    pub fn bias(&self) -> [f64; 3] {
        self.world.bias()
    }
    pub fn compensated(&self, value: f64, pivot: bool) -> f64 {
        value / (1. + self.bias()[if pivot { 1 } else { 2 }]).clamp(0.9, 1.1)
    }
    pub fn predict(&mut self, ds: f64, da: f64, residual: Point) -> Result<(), Fault> {
        self.world.drive(ds, da, residual, [0.; 2])
    }
    pub fn aim(&self, leg: Leg) -> Point {
        if leg.kind != Kind::Ball || leg.via {
            return leg.target;
        }
        let Some(t) = self.world.target(Landmark::Ball(leg.id)) else {
            return leg.target;
        };
        self.world.frame.original(t.p)
    }
    /// Skip an optional *distant* look only if the projected silhouette,
    /// clearance offset and a 3-sigma margin fit the next planned view.
    /// The near observations and post-stop evidence are always retained.
    pub fn clear_view(&self, leg: Leg, offset: Point, stand: f64) -> bool {
        if leg.kind != Kind::Ball || leg.via {
            return false;
        }
        let Some(lens) = self.lens else {
            return false;
        };
        let Some(t) = self.world.target(Landmark::Ball(leg.id)) else {
            return false;
        };
        let mut w = self.world.clone();
        let dist = (t.relative.range - stand).max(0.);
        let yaw = (t.p + offset.rotated(-w.frame.angle) - w.pose().p).arg();
        let turn = crate::geom::angle(yaw - w.pose().yaw);
        if w.drive(0., turn, Point::default(), [0.; 2]).is_err()
            || w.drive(dist, 0., Point::default(), [0.; 2]).is_err()
        {
            return false;
        }
        let boxes = lens.predict(&w);
        let Some(q) = boxes.iter().find(|q| q.id == leg.id) else {
            return false;
        };
        let margin = 3. * q.sigma_px;
        q.visible
            && q.bounds.left > margin
            && q.bounds.right + margin < 640.
            && q.bounds.top > margin
            && q.bounds.bottom + margin < f64::from(lens.sensor.rows)
            && boxes.iter().all(|b| {
                b.id == q.id
                    || !b.visible
                    || (b.centre - q.centre).norm()
                        > margin + b.sigma_px + (q.bounds.right - q.bounds.left)
            })
    }
    /// Reduce only the extra post-turn wait of unloaded long approaches.
    /// Compare the angular uncertainty cone with the remaining horizontal
    /// field of view. Use the wheel response and real request duration to
    /// allow for the residual motion when the next view will be taken.
    pub fn wait(
        &self,
        leg: Leg,
        offset: Point,
        stand: f64,
        top: f64,
        brake: f64,
        turn: crate::calibration::Pulse,
        track: f64,
        wait: f64,
    ) -> f64 {
        if leg.via || leg.kind != Kind::Ball || turn.request == 0 {
            return wait;
        }
        let Some(lens) = self.lens else { return wait };
        let Some(t) = self.world.target(Landmark::Ball(leg.id)) else {
            return wait;
        };
        let free = (t.relative.range - stand).max(0.);
        let fov =
            (lens.sensor.lens.cx.min(640. - lens.sensor.lens.cx) / lens.sensor.lens.fx).atan();
        let yaw = 2. * turn.settled_metres * (1. + self.bias()[1]) / track;
        let centre = crate::geom::angle(t.relative.bearing - yaw - lens.mount.yaw);
        let uncertainty =
            (3. * t.relative_sigma_m + lens.sensor.lens.ball_diameter * 0.5 + offset.norm())
                .atan2(stand);
        let margin = (fov - centre.abs() - uncertainty).max(0.);
        let coast = 2. * turn.velocity.abs() * brake / track;
        let allowance = margin / (margin + coast + f64::EPSILON);
        let room = free / (free + top * brake + f64::EPSILON);
        wait * (1. - room * allowance)
    }

    pub fn frame_time(&self) -> f64 {
        self.period.unwrap_or(0.060)
    }
    pub fn view(
        &mut self,
        leg: Leg,
        frame: Frame,
        request: Option<u64>,
    ) -> Result<Option<(Polar, Point)>, Fault> {
        self.fuse(leg, frame, request, None)
    }
    pub(crate) fn fuse(
        &mut self,
        leg: Leg,
        frame: Frame,
        request: Option<u64>,
        measured: Option<Motion>,
    ) -> Result<Option<(Polar, Point)>, Fault> {
        self.period = Some(frame.before + frame.after);
        let us = request
            .unwrap_or(self.last_us)
            .checked_add((frame.before * 1e6).round() as u64)
            .ok_or(Fault::BadFrame)?;
        self.last_us = us
            .checked_add((frame.after * 1e6).round() as u64)
            .ok_or(Fault::BadFrame)?;
        let rays: Vec<_> = frame
            .detections
            .points()
            .iter()
            .enumerate()
            .map(|(i, &p)| {
                let mut z = Sight::new(frame.kind, p);
                if frame.kind == Kind::Ball {
                    z.lens = self.lens;
                }
                if measured.is_some() {
                    // A neighbouring silhouette makes the centre less certain.
                    // Keep an angular noise floor even on high-scoring boxes.
                    let crowded = frame.detections.points().iter().enumerate().any(|(j, q)| {
                        i != j && (p.bearing - q.bearing).abs() < 0.067 / p.range.min(q.range)
                    });
                    let scale = f64::from(frame.detections.noise_scale[i].max(1.))
                        * if crowded { 1.5 } else { 1. };
                    z.range_sigma *= scale;
                    z.bearing_sigma = z.bearing_sigma.hypot(0.010) * scale;
                }
                z
            })
            .collect();
        // Simulator stamps are exact. The hardware interface takes a time sigma too.
        if leg.kind == Kind::Bin && self.world.searching() {
            self.world.advance_balls(us)?;
            if let [ray] = rays.as_slice() {
                if ray.valid() && frame.detections.edge_hint() == 0 {
                    self.world.locate_red(ray.z)?;
                    return Ok(Some((ray.z, self.world.frame.origin)));
                }
            }
            return Ok(None);
        }
        // The board timestamps delivery, not exposure. Budget 20 ms of
        // timestamp jitter along the measured relative velocity. Replay
        // backends retain exact timestamps and the original observation law.
        let timing = if measured.is_some() { 0.020 } else { 0. };
        let fixes = self
            .world
            .observe(us, &rays, measured.unwrap_or_default(), timing)?;
        let id = match leg.kind {
            Kind::Ball => Landmark::Ball(leg.id),
            Kind::Bin => Landmark::Bin(leg.id),
        };
        let Some(fix) = fixes.iter().find(|f| f.target == id) else {
            return Ok(None);
        };
        let target = self.world.target(id).ok_or(Fault::InvalidState)?;
        // Predict where a rolling ball will be at result delivery. Avoid
        // advancing the posterior clock beyond the next camera exposure.
        let lead = -self.world.roll_s * (-frame.after / self.world.roll_s).exp_m1();
        Ok(Some((
            rays[fix.ray].z,
            self.world.frame.original(target.p + target.velocity * lead),
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{course::Rule, geom::angle, vision::Detections};

    #[test]
    fn noisy_or_turning_camera_moves_the_posterior_less() {
        let c = Course::example(1, Rule::Split).unwrap();
        let leg = c.legs()[0];
        let prior = c.start().predict(leg.target);
        let update = |noise, omega, error| {
            let mut e = Estimate::start(&c, None).unwrap();
            let z = Polar {
                bearing: prior.bearing + error,
                ..prior
            };
            let mut d = Detections::from_slice(&[z], 0).unwrap();
            d.noise_scale[0] = noise;
            let frame = Frame {
                kind: leg.kind,
                serial: 1,
                before: 0.010,
                after: 0.045,
                detections: d,
            };
            let motion = Motion {
                omega,
                ..Default::default()
            };
            e.fuse(leg, frame, Some(0), Some(motion))
                .unwrap()
                .map(|(_, mark)| {
                    let z = e.pose().predict(mark);
                    let sigma = e
                        .world
                        .target(Landmark::Ball(leg.id))
                        .unwrap()
                        .relative_sigma_m;
                    (angle(z.bearing - prior.bearing), sigma)
                })
        };
        let (clear, sigma) = update(1., 0., 0.035).unwrap();
        assert!(clear > 0. && clear < 0.035);
        for (b, s) in [
            update(2., 0., 0.035).unwrap(),
            update(1., 1.6, 0.035).unwrap(),
        ] {
            assert!(b > 0. && b < clear && s > sigma);
        }
        assert!(update(1., 0., 0.6).is_none());
    }
}
