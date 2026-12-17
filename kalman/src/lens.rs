//! Predict the image before consuming detections. Coordinates refer to the
//! original camera image, not letterboxed network input.
use crate::{
    course::Kind,
    geom::{Point, Polar},
    sphere::{Bounds, Policy, SphereCamera},
    vision::{Camera, Mount},
    world::{Landmark, Sight, World},
    Fault,
};

#[derive(Clone, Copy, Debug)]
pub struct Lens {
    pub sensor: SphereCamera,
    pub mount: Mount,
    pub pixel_sigma: f64,
}
impl Default for Lens {
    fn default() -> Self {
        let lens = Camera::example();
        Self {
            sensor: SphereCamera {
                lens,
                fy: lens.fx,
                cy: 180.,
                rows: 360,
                height: 0.106,
                pitch: 0.,
            },
            mount: Mount::default(),
            pixel_sigma: 2.,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct BoxScore {
    pub bounds: Bounds,
    pub score: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct Expected {
    pub id: usize,
    pub centre: Point,
    pub search: Point,
    pub bounds: Bounds,
    pub range: f64,
    pub sigma_px: f64,
    pub clipped: bool,
    pub occluded: bool,
    pub visible: bool,
}

impl Lens {
    pub fn validate(self) -> Result<Self, Fault> {
        self.sensor.validate()?;
        self.mount.validate()?;
        if self.pixel_sigma <= 0. || !self.pixel_sigma.is_finite() {
            return Err(Fault::Calibration);
        }
        Ok(self)
    }
    /// Horizontal and vertical tangent rays of a ball sitting on the floor.
    /// The complete (unclipped) rectangle is useful even outside the sensor.
    pub fn project(self, relative: Polar) -> Option<Bounds> {
        let ray = self.mount.to_optical(relative).ok()?;
        let p = Point::polar(ray.range, ray.bearing);
        let s = self.sensor;
        let r = s.lens.ball_diameter / 2.;
        let (sn, cs) = s.pitch.sin_cos();
        let z = cs * p.x + sn * (s.height - r);
        if z <= r {
            return None;
        }
        let axis = |q: f64, f: f64, o: f64| {
            let a = q.atan2(z);
            let b = (r / q.hypot(z)).asin();
            (o + f * (a - b).tan(), o + f * (a + b).tan())
        };
        let (left, right) = axis(-p.y, s.lens.fx, s.lens.cx);
        let (top, bottom) = axis(cs * (s.height - r) - sn * p.x, s.fy, s.cy);
        Some(Bounds {
            left,
            right,
            top,
            bottom,
        })
    }
    /// All remaining map identities are projected before association, including
    /// off-screen centres. A hit is never required merely because it is visible.
    pub fn predict(self, w: &World) -> Vec<Expected> {
        let mut list = vec![];
        let mut silhouettes = vec![];
        for i in 0..w.capacity() {
            let Some(t) = w.target(Landmark::Ball(i)) else {
                continue;
            };
            let Some(b) = self.project(t.relative) else {
                continue;
            };
            let s = self.sensor;
            let Ok(ray) = self.mount.to_optical(t.relative) else {
                continue;
            };
            let centre = Point::new((b.left + b.right) * 0.5, (b.top + b.bottom) * 0.5);
            let height = f64::from(s.rows);
            let inside = b.left < 640. && b.right > 0. && b.top < height && b.bottom > 0.;
            let clipped = b.left < 0. || b.right > 640. || b.top < 0. || b.bottom > height;
            let r = s.lens.ball_diameter * 0.5;
            let slope = (s.height - r).atan2(ray.range);
            let radius = (r / ray.range.hypot(s.height - r)).asin();
            silhouettes.push((ray.bearing, slope, radius));
            let sigma_px = (s.lens.fx * t.relative_sigma_m / ray.range).hypot(self.pixel_sigma);
            list.push(Expected {
                id: i,
                centre,
                // The raw centre is more reliable than depth-based reprojection
                // when motion is smaller than the measured detector jitter.
                search: w.anchor(i).map_or(centre, |(pixel, reference)| {
                    let d2 = (centre - reference).norm().powi(2);
                    let weight = d2 / (d2 + self.pixel_sigma.powi(2));
                    pixel + (centre - pixel) * weight
                }),
                bounds: b,
                range: ray.range,
                sigma_px,
                clipped,
                occluded: false,
                visible: inside,
            });
        }
        // A nearer sphere fully covers the farther cone only if the sum of
        // its angular separation and the smaller angular radius fits inside.
        for j in 0..list.len() {
            let (a, b, r) = silhouettes[j];
            for i in 0..list.len() {
                if list[i].range >= list[j].range {
                    continue;
                }
                let (u, v, q) = silhouettes[i];
                let dot = b.sin() * v.sin() + b.cos() * v.cos() * (a - u).cos();
                if q >= r && dot >= (q - r).cos() {
                    list[j].occluded = true;
                    list[j].visible = false;
                    break;
                }
            }
        }
        list
    }

    /// Infer apparent pitch from a complete sphere of known size and floor
    /// height. Does not claim to identify both intrinsics and extrinsics.
    pub fn pitch_sample(self, b: Bounds) -> Result<f64, Fault> {
        self.validate()?;
        let s = self.sensor;
        if b.left <= 0.
            || b.right >= 640.
            || b.top <= 0.
            || b.bottom >= f64::from(s.rows)
            || b.left >= b.right
            || b.top >= b.bottom
        {
            return Err(Fault::BadFrame);
        }
        let up = ((b.top - s.cy) / s.fy).atan();
        let down = ((b.bottom - s.cy) / s.fy).atan();
        let r = s.lens.ball_diameter / 2.;
        let pitch = ((s.height - r) / r * ((down - up) * 0.5).sin()).asin() - (down + up) * 0.5;
        if !pitch.is_finite() {
            return Err(Fault::BadFrame);
        }
        Ok(pitch)
    }

    /// Convert each anonymous detection into a metric sighting. Also retain
    /// row and size consistency: two boxes with equal x and width can describe
    /// very different heights above the floor.
    pub fn ball(self, candidate: BoxScore) -> Result<Option<Sight>, Fault> {
        self.validate()?;
        let b = candidate.bounds;
        if !(0. < candidate.score && candidate.score <= 1.)
            || b.right <= b.left
            || b.top >= b.bottom
            || ![b.left, b.right, b.top, b.bottom]
                .iter()
                .all(|x| x.is_finite())
        {
            return Err(Fault::BadFrame);
        }
        let d = self.sensor.balls(&[b], Policy::Adaptive)?;
        let Some(&optical) = d.points().first() else {
            return Ok(None);
        };
        let z = self.mount.from_optical(optical)?;
        let Some(p) = self.project(z) else {
            return Ok(None);
        };
        let mut ray = Sight::new(Kind::Ball, z);
        let yerr = [
            (p.top.max(0.) - b.top),
            (p.bottom.min(f64::from(self.sensor.rows)) - b.bottom),
        ];
        let row_sigma = self.pixel_sigma.hypot(0.04 * (b.bottom - b.top));
        let penalty = (yerr[0].powi(2) + yerr[1].powi(2)) / (2. * row_sigma.powi(2));
        ray.cost = penalty - 2. * candidate.score.ln();
        // Measurement uncertainty from the detector's pixel resolution.
        let ratio = self.pixel_sigma / (b.right - b.left);
        ray.range_sigma = (ratio * optical.range).hypot(0.003) / candidate.score.sqrt();
        ray.bearing_sigma = (self.pixel_sigma / self.sensor.lens.fx) / candidate.score.sqrt();
        ray.lens = Some(self);
        if b.top > 0. && b.bottom < f64::from(self.sensor.rows) {
            ray.pixel = Some(Point::new(
                (b.left + b.right) * 0.5,
                (b.top + b.bottom) * 0.5,
            ));
        }
        Ok(Some(ray))
    }

    /// Bucket boxes use the left edge, unlike centre-based ball boxes.
    pub fn bin(self, left: f64, width: f64) -> Result<Option<Sight>, Fault> {
        self.validate()?;
        let d = self.sensor.lens.bucket(left, width)?;
        let Some(&p) = d.points().first() else {
            return Ok(None);
        };
        Ok(Some(Sight::new(Kind::Bin, self.mount.from_optical(p)?)))
    }
}
