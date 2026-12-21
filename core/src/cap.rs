//! Geometry check for a yellow ball cut by the lower sensor edge.
//! Offline only. A colour blob alone is insufficient to start an approach.
//! Call after two associated approach fixes, for a stationary frame, when
//! there is no current normal detection. This code never sends commands.
use crate::{
    geom::{angle, Polar},
    sphere::{Bounds, Policy, SphereCamera},
    vision::Mount,
    Fault,
};
const WIDTH: usize = 640;

#[derive(Clone, Copy, Debug)]
pub struct Patch {
    pub bounds: Bounds,
    pub fill: f64,
    pub error: f64,
}

#[derive(Clone, Copy)]
struct Span {
    left: usize,
    right: usize,
    hits: usize,
}
impl Span {
    fn width(self) -> usize {
        self.right - self.left
    }
    fn center(self) -> f64 {
        (self.left + self.right) as f64
    }
}

pub struct Planar<'a> {
    y: &'a [u8],
    u: &'a [u8],
    v: &'a [u8],
    rows: usize,
}
impl<'a> Planar<'a> {
    pub fn i422(pixels: &'a [u8], rows: u16) -> Result<Self, Fault> {
        if !matches!(rows, 360 | 480) || pixels.len() != WIDTH * rows as usize * 2 {
            return Err(Fault::BadFrame);
        }
        let (y, uv) = pixels.split_at(WIDTH * rows as usize);
        let (u, v) = uv.split_at(y.len() / 2);
        Ok(Self {
            y,
            u,
            v,
            rows: rows as usize,
        })
    }
    fn yellow(&self, i: usize) -> bool {
        // The same chroma convention as akars' ball_circle (I422).
        let u = i32::from(self.u[i]);
        let v = i32::from(self.v[i]);
        let s = 128 - u;
        let tone = v - u;
        self.y[2 * i].max(self.y[2 * i + 1]) >= 42
            && s >= 18
            && tone * 2 >= s
            && tone * 5 <= 8 * s + 15
    }
    fn span(&self, row: usize, near: f64, gap: usize) -> Option<Span> {
        let start = row * (WIDTH / 2);
        let mut result = None;
        let mut part = Span {
            left: 0,
            right: 0,
            hits: 0,
        };
        let mut score = 0.;
        let mut visit = |span: Span| {
            if span.hits < 4 || span.hits * 2 < span.width() {
                return;
            }
            let cost = (span.center() - near).abs();
            if cost > 115. {
                return;
            }
            let v = span.hits as f64 - cost * 0.35;
            if v > score {
                score = v;
                result = Some(span)
            }
        };
        for x in 0..WIDTH / 2 {
            if !self.yellow(start + x) {
                continue;
            }
            if part.hits != 0 && x > part.right + gap {
                visit(part);
                part.hits = 0;
            }
            if part.hits == 0 {
                part.left = x
            }
            part.right = x + 1;
            part.hits += 1;
        }
        visit(part);
        result
    }
    /// Sample the component extending up from the bottom. Test its contour
    /// against the observed chord and height, including curvature and fill.
    pub fn patch(&self, expected_x: f64) -> Option<Patch> {
        if !(80.0..=560.).contains(&expected_x) {
            return None;
        }
        let anchor = self.span(self.rows - 2, expected_x, 16)?;
        if anchor.width() < 46 || anchor.left < 2 || anchor.right > 318 {
            return None;
        }
        let mid = anchor.center();
        let mut keep = [anchor; 156];
        let mut n = 1;
        let mut skipped = 0;
        let mut top = self.rows - 2;
        let mut left = anchor.left;
        let mut right = anchor.right;
        let mut hits = anchor.hits;
        let mut area = anchor.width();
        for j in 1..keep.len() {
            let y = self.rows - 2 - 2 * j;
            let mut next = self.span(y, mid, 16);
            if next.is_some_and(|q| (q.center() - mid).abs() > 0.32 * anchor.width() as f64 + 10.) {
                next = None
            }
            if let Some(q) = next {
                if q.left <= 1 || q.right >= 319 {
                    return None;
                }
                if q.width() * 4 > anchor.width() * 5 + 12 {
                    return None;
                }
                keep[n] = q;
                n += 1;
                hits += q.hits;
                area += q.width();
                top = y;
                left = left.min(q.left);
                right = right.max(q.right);
                skipped = 0;
            } else {
                skipped += 1;
                if skipped > 2 {
                    break;
                }
            }
        }
        let h = (self.rows - top) as f64;
        let chord = (right - left) as f64;
        let fill = hits as f64 / area as f64;
        if n < 12 || h > chord * 1.42 || h < 26. || fill < 0.66 || 2. * (n as f64) < 0.84 * h {
            return None;
        }
        let radius = (chord * chord + h * h) / (2. * h);
        if !(56.0..=335.).contains(&radius) {
            return None;
        }
        let mut error = 0.;
        let mut center = 0.;
        // The spherical silhouette can be slightly elliptical. Robustly
        // tolerate small seams, reflections, and a couple of skipped rows.
        for (i, q) in keep[..n].iter().enumerate() {
            let v = h * (1. - (i as f64 + 0.5) / n as f64);
            let want = (v * (2. * radius - v)).max(0.).sqrt().min(chord);
            error += ((q.width() as f64 - want) / chord).abs().min(0.25);
            center += ((q.center() - mid) / chord).abs().min(0.25);
        }
        error /= n as f64;
        if error > 0.132 || center / n as f64 > 0.145 {
            return None;
        }
        let bounds = Bounds {
            left: 2. * left as f64,
            right: 2. * right as f64,
            top: top as f64,
            bottom: self.rows as f64,
        };
        Some(Patch {
            bounds,
            fill,
            error,
        })
    }

    pub fn near_ball(
        &self,
        device: SphereCamera,
        mount: Mount,
        forecast: Polar,
    ) -> Result<Option<Polar>, Fault> {
        device.validate()?;
        if device.rows as usize != self.rows
            || !forecast.bearing.is_finite()
            || !forecast.range.is_finite()
        {
            return Err(Fault::BadFrame);
        }
        if !(0.15..=0.245).contains(&forecast.range) || forecast.bearing.abs() > 0.19 {
            return Ok(None);
        }
        let axis = mount.to_optical(forecast)?;
        let pixel = device.lens.cx - device.lens.fx * axis.bearing.tan();
        let Some(shape) = self.patch(pixel) else {
            return Ok(None);
        };
        let points = device.balls(&[shape.bounds], Policy::Cap)?;
        let Some(&point) = points.points().first() else {
            return Ok(None);
        };
        let z = mount.from_optical(point)?;
        Ok(((z.range - forecast.range).abs() < 0.028
            && angle(z.bearing - forecast.bearing).abs() < 0.115)
            .then_some(z))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn picture(center: f64, rect: bool) -> Vec<u8> {
        let mut p = vec![128; 640 * 360 * 2];
        let n = 640 * 360;
        for y in 0..360 {
            for x in 0..320 {
                let u = x as f64 * 2. + 1. - center;
                let inside = if rect {
                    u.abs() < 130. && y >= 274
                } else {
                    u * u + (y as f64 + 0.5 - 444.).powi(2) < 170. * 170.
                };
                if inside {
                    p[n + y * 320 + x] = 52;
                    p[n + n / 2 + y * 320 + x] = 104;
                }
            }
        }
        p
    }
    #[test]
    fn yellow_segment_is_curved_and_on_bottom() {
        let p = picture(340., false);
        let patch = Planar::i422(&p, 360).unwrap().patch(320.).unwrap();
        assert!((patch.bounds.left - 192.).abs() <= 6. && (patch.bounds.top - 274.).abs() <= 2.);
        assert!(Planar::i422(&picture(90., false), 360)
            .unwrap()
            .patch(90.)
            .is_none());
        assert!(Planar::i422(&picture(330., true), 360)
            .unwrap()
            .patch(320.)
            .is_none());
        assert!(Planar::i422(&vec![120; 640 * 360 * 2], 360)
            .unwrap()
            .patch(320.)
            .is_none());
    }
    #[test]
    fn no_inference_from_bad_layout() {
        assert!(Planar::i422(&[], 480).is_err());
        assert!(Planar::i422(&vec![128; 640 * 240 * 2], 240).is_err());
        let p = picture(320., false);
        let a = Planar::i422(&p, 360).unwrap();
        assert!(a.patch(f64::NAN).is_none());
        let c = SphereCamera {
            lens: crate::vision::Camera::example(),
            height: 0.106,
            rows: 360,
            fy: 754.,
            cy: 180.,
            pitch: 0.20,
        };
        let far = Polar {
            range: 0.60,
            bearing: 0.02,
        };
        assert!(a.near_ball(c, Mount::default(), far).unwrap().is_none());
    }
}
