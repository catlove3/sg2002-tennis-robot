//! A bounded window of measured wheel increments and camera exposures. Retain
//! an EKF checkpoint rather than copying the full covariance on every tick.
use crate::{
    encoder::Snapshot,
    field::Chassis,
    geom::Point,
    wheels::{Dynamics, Motion, Wheels},
    world::{Fix, Sight, World},
    Fault,
};
use std::collections::VecDeque;

#[derive(Clone, Debug)]
pub struct Exposure {
    pub at_us: u64,
    pub ready_us: u64,
    /// Standard deviation, in seconds, of the estimated image timestamp.
    pub sigma_s: f64,
    pub rays: Vec<Sight>,
}
impl Exposure {
    pub fn from_return(
        returned_us: u64,
        ready_us: u64,
        offset_us: u64,
        sigma_s: f64,
        rays: Vec<Sight>,
    ) -> Result<Self, Fault> {
        if returned_us > ready_us {
            return Err(Fault::BadFrame);
        }
        Ok(Self {
            at_us: returned_us.checked_sub(offset_us).ok_or(Fault::BadFrame)?,
            ready_us,
            sigma_s,
            rays,
        })
    }
}

#[derive(Clone, Copy, Debug)]
struct Step {
    start: u64,
    end: u64,
    distance: f64,
    yaw: f64,
}
impl Step {
    fn apply(self, state: &mut World, from: u64, to: u64) -> Result<(), Fault> {
        let f = (to - from) as f64 / (self.end - self.start) as f64;
        state.drive(self.distance * f, self.yaw * f, Point::default(), [0.; 2])
    }
    fn motion(self) -> Motion {
        let dt = (self.end - self.start) as f64 * 1e-6;
        Motion {
            v: self.distance / dt,
            omega: self.yaw / dt,
            ..Motion::default()
        }
    }
}

#[derive(Clone, Debug)]
pub struct Forecast {
    pub at_us: u64,
    pub world: World,
    pub motion: Motion,
    pub wheel_age_us: u64,
    pub camera_age_us: Option<u64>,
    /// Associations of the last processed image only. This is never a new image.
    pub fixes: Vec<Fix>,
}

#[derive(Debug)]
pub struct Navigator {
    chassis: Chassis,
    wheels: Wheels,
    base: World,
    base_time: u64,
    retention_us: u64,
    steps: VecDeque<Step>,
    exposures: VecDeque<Exposure>,
    time: u64,
    last_image: Option<u64>,
}
impl Navigator {
    pub fn new(
        world: World,
        chassis: Chassis,
        dyns: Dynamics,
        first: Snapshot,
        retention_us: u64,
    ) -> Result<Self, Fault> {
        Ok(Self {
            chassis,
            wheels: Wheels::new(chassis, dyns, first)?,
            base: world,
            base_time: first.at_us,
            retention_us,
            steps: VecDeque::new(),
            exposures: VecDeque::new(),
            time: first.at_us,
            last_image: None,
        })
    }
    /// Insert a completed image in exposure order, including out-of-order delivery.
    /// A camera batch contains all candidate balls and bins from this exposure.
    pub fn camera(&mut self, image: Exposure) -> Result<(), Fault> {
        if image.at_us < self.base_time
            || image.ready_us < image.at_us
            || !image.sigma_s.is_finite()
            || image.sigma_s < 0.
            || !image.rays.iter().all(|z| z.valid())
        {
            return Err(Fault::BadFrame);
        }
        let index = self.exposures.partition_point(|z| z.at_us < image.at_us);
        if self
            .exposures
            .get(index)
            .is_some_and(|z| z.at_us == image.at_us)
            || self.last_image == Some(image.at_us)
        {
            return Err(Fault::BadFrame);
        }
        self.time = self.time.max(image.ready_us);
        self.last_image = Some(image.at_us.max(self.last_image.unwrap_or(0)));
        self.exposures.insert(index, image);
        Ok(())
    }
    fn split(
        s: &mut World,
        step: Step,
        views: &mut impl Iterator<Item = Exposure>,
    ) -> Result<Vec<Fix>, Fault> {
        let mut prev = step.start;
        let mut fixes = vec![];
        for image in views {
            step.apply(s, prev, image.at_us)?;
            prev = image.at_us;
            fixes = s.observe(prev, &image.rays, step.motion(), image.sigma_s)?;
        }
        step.apply(s, prev, step.end)?;
        Ok(fixes)
    }
    /// Samples use one monotonic clock. Motion during a delayed frame is
    /// reconstructed from the two parts of every measured interval.
    pub fn wheel(&mut self, next: Snapshot) -> Result<(), Fault> {
        let start = self.wheels.last().at_us;
        let ds = self.wheels.observe(next)?;
        if start == next.at_us {
            return Ok(());
        }
        let [distance, yaw] = self.chassis.twist(ds);
        self.steps.push_back(Step {
            start,
            end: next.at_us,
            distance,
            yaw,
        });
        self.time = self.time.max(next.at_us);
        while self
            .steps
            .front()
            .is_some_and(|s| next.at_us - s.end > self.retention_us)
        {
            let step = self.steps.pop_front().unwrap();
            let n = self.exposures.partition_point(|z| z.at_us <= step.end);
            Self::split(&mut self.base, step, &mut self.exposures.drain(..n))?;
            self.base_time = step.end;
        }
        Ok(())
    }
    /// Look forward without committing any synthetic wheel or camera observations.
    pub fn forecast(&self, at_us: u64) -> Result<Forecast, Fault> {
        if at_us < self.time {
            return Err(Fault::BadFrame);
        }
        let mut s = self.base.clone();
        let mut views = self.exposures.iter().peekable();
        let mut fixes = vec![];
        for &step in &self.steps {
            let has = views.peek().is_some_and(|v| v.at_us <= step.end);
            if has {
                let mut batch =
                    std::iter::from_fn(|| views.next_if(|v| v.at_us <= step.end).cloned());
                fixes = Self::split(&mut s, step, &mut batch)?;
            } else {
                step.apply(&mut s, step.start, step.end)?;
            }
        }
        let last = self.wheels.last().at_us;
        let mut prev = last;
        let mut motion = Motion::default();
        let mut travel = [0.; 2];
        let mut prev_var = [0.; 2];
        // A camera may finish before the next encoder reply. Use the rate
        // forecast for that tail only. Later real counts replace the tail.
        for (t, image) in views.map(|v| (v.at_us, Some(v))).chain([(at_us, None)]) {
            if t != prev || self.wheels.at(t).is_ok() {
                motion = self.wheels.at(t)?;
                let (dist, var) = self.wheels.travel(t)?;
                let delta = std::array::from_fn(|i| dist[i] - travel[i]);
                let [d, a] = self.chassis.twist(delta);
                let sum = (var[0] + var[1] - prev_var[0] - prev_var[1]).max(0.);
                s.drive(
                    d,
                    a,
                    Point::default(),
                    [sum * 0.25, sum / self.chassis.track.powi(2)],
                )?;
                travel = dist;
                prev_var = var;
                prev = t;
            }
            if let Some(v) = image {
                fixes = s.observe(t, &v.rays, motion, v.sigma_s)?;
            }
        }
        s.advance_balls(at_us)?;
        Ok(Forecast {
            at_us,
            world: s,
            motion,
            wheel_age_us: at_us - last,
            camera_age_us: self.last_image.map(|t| at_us - t),
            fixes,
        })
    }
    /// Commit known pickup evidence at the current encoder boundary. A later
    /// frame cannot recreate this identity by rewinding to before the pickup.
    pub fn picked(&mut self, i: usize) -> Result<(), Fault> {
        let at = self.wheels.last().at_us;
        let mut state = self.forecast(at)?.world;
        state.remove(i)?;
        self.base = state;
        self.base_time = at;
        self.steps.clear();
        self.exposures.clear();
        Ok(())
    }
}
