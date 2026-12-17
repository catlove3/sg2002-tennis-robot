//! Optional geometric cross-check of a *current* tennis detection in packed
//! planar I422. This never searches the whole image or creates a new target.
//! A partial arc, clipped edge, low chroma or inconsistent fit returns None.

use crate::camera::CameraFrame;
use crate::detector::{Box2d, Detection};
use crate::tracking::valid_box;

const RAYS: usize = 32;
const MIN_INLIERS: usize = 24;
type Point = (f32, f32);

#[derive(Clone, Copy, Debug)]
pub struct Circle {
    pub x: f32,
    pub y: f32,
    pub radius: f32,
    pub support: u8,
    pub rms_px: f32,
    /// Number of radial probes with clipped red and green channels.
    pub saturated: u8,
}

impl Circle {
    /// Area thresholds are trained on rectangular bounding boxes (4r²).
    /// The area of a filled disk (πr²) would require a different calibration.
    pub fn bbox(self) -> Box2d {
        Box2d {
            x: self.x,
            y: self.y,
            w: 2.0 * self.radius,
            h: 2.0 * self.radius,
        }
    }

    /// An area scale from a stable *same-pose* calibration, not a radius
    /// multiplier. Preserve YOLO's centre, aspect ratio and clipping guard.
    pub fn calibrated(self, frame: &CameraFrame, raw: Detection, scale: f32) -> Option<Detection> {
        let b = raw.bbox;
        let (w, h) = (i32::from(frame.width), i32::from(frame.height));
        if self.saturated >= 8 || !(0.8..=1.25).contains(&scale) || !valid_box(&raw, w, h) {
            return None;
        }
        let current = b.w * b.h;
        let ratio = 4. * self.radius * self.radius * scale / current;
        // The baseline controls long-range search. A candidate far from
        // the current detection is a disagreement, not extra evidence.
        if current < 0.06 * w as f32 * h as f32 || !(0.90..=1.10).contains(&ratio) {
            return None;
        }
        let factor = ratio.sqrt();
        let adjusted = Detection {
            bbox: Box2d {
                w: b.w * factor,
                h: b.h * factor,
                ..b
            },
            ..raw
        };
        (!crate::robot::ball_bottom_clipped(&raw, h)
            && !crate::robot::ball_bottom_clipped(&adjusted, h)
            && valid_box(&adjusted, w, h))
        .then_some(adjusted)
    }
}

struct Chroma<'a> {
    width: usize,
    height: usize,
    y: &'a [u8],
    u: &'a [u8],
    v: &'a [u8],
}

impl<'a> Chroma<'a> {
    fn new(frame: &'a CameraFrame) -> Option<Self> {
        let (width, height) = (usize::from(frame.width), usize::from(frame.height));
        let n = width.checked_mul(height)?;
        if !width.is_multiple_of(2) || n == 0 || n.checked_mul(2)? != frame.pixels.len() {
            return None;
        }
        let (y, uv) = frame.pixels.split_at(n);
        let (u, v) = uv.split_at(n / 2);
        Some(Self {
            width,
            height,
            y,
            u,
            v,
        })
    }

    fn clipped_rg(&self, x: f32, y: f32) -> bool {
        // Approximate full-range BT.601 inverse transform in fixed point.
        let i = y as usize * self.width + x as usize;
        let u = i32::from(self.u[i / 2]) - 128;
        let v = i32::from(self.v[i / 2]) - 128;
        let y = i32::from(self.y[i]) * 256;
        y + 359 * v >= 248 * 256 && y - 88 * u - 183 * v >= 248 * 256
    }

    /// Reject grey, green, red and very dark pixels before estimating the
    /// local yellow/green chroma. The reference varies with illumination.
    fn yellow(&self, x: f32, y: f32) -> Option<i32> {
        if x < 0. || y < 0. || x >= self.width as f32 || y >= self.height as f32 {
            return None;
        }
        let i = y as usize * self.width + x as usize;
        let u = i32::from(self.u[i / 2]);
        let v = i32::from(self.v[i / 2]);
        let s = 128 - u;
        let hue = v - u;
        Some(
            if self.y[i] >= 26 && s >= 8 && hue * 2 >= s && hue * 5 <= 8 * s + 15 {
                s
            } else {
                0
            },
        )
    }
}

fn directions() -> &'static [Point; RAYS] {
    static DIRS: std::sync::OnceLock<[Point; RAYS]> = std::sync::OnceLock::new();
    DIRS.get_or_init(|| {
        std::array::from_fn(|i| {
            let (dy, dx) = (i as f32 * std::f32::consts::TAU / RAYS as f32).sin_cos();
            (dx, dy)
        })
    })
}

/// One weighted geometric least-squares update. Eliminate the radius
/// increment (the intercept) to solve just a 2×2 system for the centre.
fn improve(edges: &[Option<Point>; RAYS], c: &mut Circle, trim: bool) -> Option<()> {
    let (mut xx, mut xy, mut yy, mut xr, mut yr) = (0., 0., 0., 0., 0.);
    let (mut sx, mut sy, mut sr, mut total) = (0., 0., 0., 0.);
    let threshold = (c.radius * 0.035).max(1.8);
    for &(px, py) in edges.iter().flatten() {
        let (x, y) = (px - c.x, py - c.y);
        let d = (x * x + y * y).sqrt();
        if d < 1. {
            return None;
        }
        let (u, v, e) = (x / d, y / d, d - c.radius);
        if trim && e.abs() > threshold {
            continue;
        }
        let w = threshold / e.abs().max(threshold);
        total += w;
        sx += w * u;
        sy += w * v;
        sr += w * e;
        xx += w * u * u;
        xy += w * u * v;
        yy += w * v * v;
        xr += w * u * e;
        yr += w * v * e;
    }
    if total < 3. {
        return None;
    }
    xx -= sx * sx / total;
    xy -= sx * sy / total;
    yy -= sy * sy / total;
    xr -= sx * sr / total;
    yr -= sy * sr / total;
    let det = xx * yy - xy * xy;
    if det < 0.01 * total * total {
        return None;
    }
    let dx = (xr * yy - yr * xy) / det;
    let dy = (yr * xx - xr * xy) / det;
    c.x += dx;
    c.y += dy;
    c.radius += (sr - sx * dx - sy * dy) / total;
    Some(())
}

/// Recover a circle only when the initial detector and a large fraction of
/// the contour agree. Work is proportional to the box diameter with no heap.
pub fn measure(frame: &CameraFrame, d: &Detection) -> Option<Circle> {
    let (width, height) = (i32::from(frame.width), i32::from(frame.height));
    let b = d.bbox;
    if d.cls != 0
        || d.batch_idx != 0
        || !valid_box(d, width, height)
        || d.score < 0.60
        || b.w.min(b.h) < 36.
        || !(0.76..=1.32).contains(&(b.w / b.h))
        || b.x - b.w / 2. < 2.
        || b.x + b.w / 2. > width as f32 - 2.
        || b.y - b.h / 2. < 2.
        || b.y + b.h / 2. > height as f32 - 2.
    {
        return None;
    }
    let chroma = Chroma::new(frame)?;
    let start = (b.w + b.h) / 4.;
    let mut interior = [0; RAYS];
    let mut saturated = 0;
    for (&(dx, dy), sample) in directions().iter().zip(&mut interior) {
        let (x, y) = (b.x + 0.52 * start * dx, b.y + 0.52 * start * dy);
        *sample = chroma.yellow(x, y)?;
        saturated += u8::from(chroma.clipped_rg(x, y));
    }
    interior.sort_unstable();
    let median = interior[RAYS / 2];
    let threshold = ((median * 3) / 5).max(10);
    if median < 16 || interior[RAYS / 4] < threshold {
        return None;
    }

    let mut edges = [None; RAYS];
    for (&(dx, dy), edge) in directions().iter().zip(&mut edges) {
        // Search inwards from outside the rim. Require three yellow samples
        // in a row so a JPEG fringe is not mistaken for the boundary.
        let mut count = 0;
        let mut outside = false;
        for r in ((start * 0.52) as i32..=(start * 1.4).ceil() as i32).rev() {
            if let Some(value) = chroma.yellow(b.x + dx * r as f32, b.y + dy * r as f32) {
                if value < threshold {
                    outside = true;
                    count = 0;
                } else if outside {
                    count += 1;
                    if count == 3 {
                        let radius = r as f32 + 2.5;
                        *edge = Some((b.x + dx * radius, b.y + dy * radius));
                        break;
                    }
                }
            }
        }
    }
    if edges.iter().flatten().count() < MIN_INLIERS {
        return None;
    }
    let mut c = Circle {
        x: b.x,
        y: b.y,
        radius: start,
        support: 0,
        rms_px: 0.,
        saturated,
    };
    for i in 0..4 {
        improve(&edges, &mut c, i == 3)?;
    }
    if !(0.82..=1.18).contains(&(c.radius / start))
        || (c.x - b.x).hypot(c.y - b.y) > start * 0.20
        || c.x - c.radius < 2.
        || c.x + c.radius > width as f32 - 2.
        || c.y - c.radius < 2.
        || c.y + c.radius > height as f32 - 2.
    {
        return None;
    }
    let mut support = [0; 4];
    for (i, &point) in edges.iter().enumerate() {
        let Some((x, y)) = point else { continue };
        let residual = (x - c.x).hypot(y - c.y) - c.radius;
        if residual.abs() <= (0.035 * c.radius).max(1.8) {
            support[i / (RAYS / 4)] += 1;
            c.support += 1;
            c.rms_px += residual * residual;
        }
    }
    if usize::from(c.support) < MIN_INLIERS || support.iter().any(|&v| v < 4) {
        return None;
    }
    c.rms_px = (c.rms_px / f32::from(c.support)).sqrt();
    Some(c)
}

#[cfg(test)]
mod tests;
