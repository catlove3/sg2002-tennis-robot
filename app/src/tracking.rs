//! Single-ball association and filtering for a moving monocular camera.
//!
//! Tracks (cx / W, cy / H, 1 / sqrt(box_area / frame_area)). For a ball of
//! fixed diameter, the third coordinate is approximately proportional to
//! optical depth. It is not a metric distance, especially when clipped.
//! Only matched, current measurements leave this module. Prediction alone
//! must never become evidence for a grasp or a reason to keep driving.

use crate::detector::Detection;
use std::time::Duration;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TrackingMode {
    #[default]
    Off,
    /// Log the alternative, without changing which box controls the chassis.
    Shadow,
    Kalman,
}

impl std::str::FromStr for TrackingMode {
    type Err = &'static str;
    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "off" => Ok(Self::Off),
            "shadow" => Ok(Self::Shadow),
            "kalman" => Ok(Self::Kalman),
            _ => Err("expected off, shadow or kalman"),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Estimate {
    /// Association into the *current* frame's detections.
    pub index: usize,
    pub cx: f32,
    pub area: f32,
    pub vx_px_s: f32,
    pub range_rate: f32,
    /// Consecutive hits, reset on every miss/rejection or discontinuity.
    pub hits: u32,
    /// Squared Mahalanobis distance before correction. Zero for a new seed.
    pub nis: f32,
}

impl Estimate {
    /// A bounded preview used only for speed scheduling. Never commands a
    /// stop by itself and never advances the grasp state machine.
    pub fn approach_area(&self, lead: Duration) -> f32 {
        if self.hits < 3 || self.range_rate >= 0.0 {
            return self.area;
        }
        let depth = self.area.sqrt().recip();
        let dt = lead.min(Duration::from_millis(100)).as_secs_f32();
        let projected = depth + (self.range_rate * dt).max(-0.12 * depth);
        projected.powi(-2).min(1.0)
    }
}

#[derive(Clone, Copy, Debug)]
struct Axis {
    pos: f64,
    vel: f64,
    // Upper triangle of symmetric covariance.
    pp: f64,
    pv: f64,
    vv: f64,
}

impl Axis {
    fn new(pos: f64, sigma: f64, velocity_sigma: f64) -> Self {
        Self {
            pos,
            vel: 0.0,
            pp: sigma * sigma,
            pv: 0.0,
            vv: velocity_sigma * velocity_sigma,
        }
    }

    fn predict(&mut self, dt: f64, q: f64) {
        // Constant velocity and continuous white acceleration spectral density q.
        self.pos += self.vel * dt;
        self.pp += 2.0 * dt * self.pv + dt * dt * (self.vv + q * dt / 3.0);
        self.pv += dt * (self.vv + 0.5 * q * dt);
        self.vv += q * dt;
    }

    fn distance(&self, obs: f64, sigma: f64) -> f64 {
        (obs - self.pos).powi(2) / (self.pp + sigma * sigma)
    }

    fn correct(&mut self, obs: f64, sigma: f64) {
        let variance = sigma * sigma;
        let innovation = obs - self.pos;
        let s = self.pp + variance;
        let kp = self.pp / s;
        let kv = self.pv / s;
        self.pos += kp * innovation;
        self.vel += kv * innovation;
        // Joseph form (I-KH)P(I-KH)' + KRK', H = [1, 0].
        let (pp, pv) = (self.pp, self.pv);
        self.pp = (1.0 - kp).powi(2) * pp + kp * kp * variance;
        self.pv = (1.0 - kp) * (pv - kv * pp) + kp * kv * variance;
        self.vv += kv * kv * (pp + variance) - 2.0 * kv * pv;
    }
}

/// Geometric checks also apply to legacy mode. The deployed tennis model has
/// one class. Leave class selection to the detector in legacy mode.
pub fn valid_box(d: &Detection, width: i32, height: i32) -> bool {
    let b = d.bbox;
    let (w, h) = (width as f32, height as f32);
    width > 0
        && height > 0
        && d.score > 0.0
        && d.score <= 1.0
        && (0.0..=w).contains(&b.x)
        && (0.0..=h).contains(&b.y)
        && (1.0..=w).contains(&b.w)
        && (1.0..=h).contains(&b.h)
        && b.x >= b.w * 0.5 - 0.5
        && b.x <= w - b.w * 0.5 + 0.5
        && b.y >= b.h * 0.5 - 0.5
        && b.y <= h - b.h * 0.5 + 0.5
}

pub fn largest(detections: &[Detection], width: i32, height: i32) -> Option<usize> {
    detections
        .iter()
        .enumerate()
        .filter(|(_, d)| valid_box(d, width, height))
        .max_by(|(_, a), (_, b)| (a.bbox.w * a.bbox.h).total_cmp(&(b.bbox.w * b.bbox.h)))
        .map(|(index, _)| index)
}

#[derive(Clone, Copy, Debug)]
struct Measurement {
    index: usize,
    x: f64,
    y: f64,
    z: f64,
    score: f64,
}

impl Measurement {
    // A nearby false positive must not dominate by area at reacquisition.
    // In the single-ball start the target is straight ahead. Use weak center
    // and size preferences; together they change confidence by at most 0.10.
    fn initial_priority(&self) -> f64 {
        self.score + 0.05 / self.z - 0.10 * (self.x - 0.5).abs()
    }
}

// Priors for replay, not measured camera noise. Fractional error grows for a
// tiny bounding box: a one-pixel size error then matters much more.
fn depth_sigma(z: f64) -> f64 {
    z * (0.03 + 0.0015 * z).min(0.25)
}

const X_SIGMA: f64 = 0.010;
const Y_SIGMA: f64 = 0.015;
const MAX_GAP: Duration = Duration::from_millis(240);
const MAX_MISSES: u32 = 3;
const GATE: f64 = 16.27; // chi²(3), approximately 99.9% under the nominal model.

#[derive(Clone, Copy, Debug)]
struct Track {
    x: Axis,
    y: Axis,
    z: Axis,
    last_seen: Duration,
    hits: u32,
    misses: u32,
    shape: (i32, i32),
}

impl Track {
    fn seed(m: Measurement, stamp: Duration, shape: (i32, i32)) -> Self {
        Self {
            x: Axis::new(m.x, X_SIGMA, 0.8),
            y: Axis::new(m.y, Y_SIGMA, 0.5),
            z: Axis::new(m.z, depth_sigma(m.z), 8.0),
            last_seen: stamp,
            hits: 1,
            misses: 0,
            shape,
        }
    }

    fn predict(&mut self, dt: f64) {
        self.x.predict(dt, 2.25);
        self.y.predict(dt, 1.0);
        self.z.predict(dt, 36.0);
        self.z.pos = self.z.pos.max(1.0);
    }

    fn distance(&self, m: Measurement) -> f64 {
        self.x.distance(m.x, X_SIGMA)
            + self.y.distance(m.y, Y_SIGMA)
            + self.z.distance(m.z, depth_sigma(self.z.pos))
    }

    fn correct(&mut self, m: Measurement, stamp: Duration) {
        let scale = (0.9 / m.score.max(0.3)).sqrt();
        self.x.correct(m.x, X_SIGMA * scale);
        self.y.correct(m.y, Y_SIGMA * scale);
        self.z.correct(m.z, depth_sigma(self.z.pos) * scale);
        self.last_seen = stamp;
        self.hits = self.hits.saturating_add(1);
        self.misses = 0;
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BallTracker {
    track: Option<Track>,
    last_frame: Option<Duration>,
}

impl BallTracker {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// stamp is monotonic capture completion time relative to a common origin.
    /// Call once per frame, including empty frames. No heap allocations.
    pub fn observe(
        &mut self,
        stamp: Duration,
        width: i32,
        height: i32,
        detections: &[Detection],
    ) -> Option<Estimate> {
        let shape = (width, height);
        if let (Some(t), Some(prev)) = (&mut self.track, self.last_frame) {
            if shape != t.shape || stamp <= prev || stamp - t.last_seen > MAX_GAP {
                self.track = None;
            } else {
                t.predict((stamp - prev).as_secs_f64());
            }
        }
        self.last_frame = Some(stamp);
        let w = f64::from(width);
        let h = f64::from(height);
        let measurements = detections
            .iter()
            .enumerate()
            .filter(|(_, d)| d.cls == 0 && d.batch_idx == 0 && valid_box(d, width, height))
            .map(|(index, d)| Measurement {
                index,
                x: f64::from(d.bbox.x) / w,
                y: f64::from(d.bbox.y) / h,
                z: (w * h / (f64::from(d.bbox.w) * f64::from(d.bbox.h))).sqrt(),
                score: f64::from(d.score),
            });
        let (m, nis) = match &mut self.track {
            Some(t) => {
                let candidate = measurements
                    .map(|m| (m, t.distance(m)))
                    .filter(|(_, nis)| *nis <= GATE)
                    .min_by(|(a, da), (b, db)| (da - a.score).total_cmp(&(db - b.score)));
                let Some((m, nis)) = candidate else {
                    t.hits = 0;
                    t.misses += 1;
                    if t.misses >= MAX_MISSES {
                        self.track = None;
                    }
                    return None;
                };
                t.correct(m, stamp);
                (m, nis)
            }
            None => {
                let m = measurements
                    .max_by(|a, b| a.initial_priority().total_cmp(&b.initial_priority()))?;
                self.track = Some(Track::seed(m, stamp, shape));
                (m, 0.0)
            }
        };
        let t = self.track.as_ref()?;
        Some(Estimate {
            index: m.index,
            cx: (t.x.pos.clamp(0.0, 1.0) * w) as f32,
            area: t.z.pos.max(1.0).powi(-2) as f32,
            vx_px_s: (t.x.vel * w) as f32,
            range_rate: t.z.vel as f32,
            hits: t.hits,
            nis: nis as f32,
        })
    }
}

#[cfg(test)]
mod tests;
