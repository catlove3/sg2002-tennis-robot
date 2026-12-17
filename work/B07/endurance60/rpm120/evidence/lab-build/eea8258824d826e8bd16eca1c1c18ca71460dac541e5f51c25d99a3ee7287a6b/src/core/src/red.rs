//! Bin observations in image coordinates. A component is required for each
//! measurement. A projected bucket or an EKF prediction alone cannot trigger
//! a release. Position estimates are in the optical frame on the ground.
use crate::{
    geom::Polar,
    sphere::SphereCamera,
    vision::{Detections, Mount},
    Fault,
};

/// A target's left edge and width, in full-resolution pixels, and the first
/// and one-past-last occupied rows. Edges are measured before projection.
#[derive(Clone, Copy, Debug)]
pub struct Component {
    pub left: f64,
    pub width: f64,
    pub top: f64,
    pub bottom: f64,
}
#[derive(Clone, Copy, Debug)]
pub enum Fusion {
    /// Require floor consistency when available but keep the width estimate.
    Width,
    /// Paired comparison with a fixed 40 percent floor contribution.
    Fixed,
    /// Approximate uncertainty propagation with a shared radius error.
    Weighted { radius_sd: f64, optical_scale: f64 },
}
impl Fusion {
    pub fn validate(self) -> Result<(), Fault> {
        if let Self::Weighted {
            radius_sd,
            optical_scale,
        } = self
        {
            if !(0.0001..=0.020).contains(&radius_sd) || !(0.25..=6.).contains(&optical_scale) {
                return Err(Fault::Calibration);
            }
        }
        Ok(())
    }
}

/// A contiguous upper part of the image. Count pixels *in this region*.
/// Never divide the area of a full-frame component by a smaller image size.
#[derive(Copy, Clone, Debug)]
pub struct Crop {
    full: u16,
    visible: u16,
}
impl Crop {
    pub fn upper(full: u16, visible: u16) -> Result<Self, Fault> {
        if !matches!(full, 360 | 480) || visible > full || visible < full / 2 {
            return Err(Fault::Calibration);
        }
        Ok(Self { full, visible })
    }
    pub fn inspection(full: u16) -> Result<Self, Fault> {
        if !matches!(full, 360 | 480) {
            return Err(Fault::Calibration);
        }
        Self::upper(full, full * 3 / 5)
    }
    pub fn rows(self) -> u16 {
        self.visible
    }
    pub fn hidden(self) -> f64 {
        1. - self.visible as f64 / self.full as f64
    }
    /// Area: number of I422 target-chroma samples in the largest component.
    pub fn area(self, samples: usize) -> Result<f64, Fault> {
        let n = 320 * self.visible as usize;
        if samples > n {
            return Err(Fault::BadFrame);
        }
        Ok(samples as f64 / n as f64)
    }
}
impl SphereCamera {
    /// Select two inspection points from the visible ground at the upper row.
    /// Cap how near the chassis may come before the last verification.
    pub fn bin_stands(self, mount: Mount) -> Result<(f64, f64), Fault> {
        self.validate()?;
        mount.validate()?;
        let (s, c) = self.pitch.sin_cos();
        let v = (0.5 - self.cy) / self.fy;
        let far = self.height * (c - s * v) / (s + c * v).max(0.01) + mount.forward;
        let first = (far - 0.055).clamp(0.70, 0.98);
        Ok((first, (first - 0.18).clamp(0.52, 0.65)))
    }

    /// Estimate from the two tangent rays and, when visible, the ground.
    /// hidden is the lower fraction obscured by the tool or an actual crop.
    /// An inconsistent or thin target provides no depth measurement.
    pub fn bin(
        self,
        component: Component,
        hidden: f64,
        fusion: Fusion,
    ) -> Result<Detections, Fault> {
        self.validate()?;
        fusion.validate()?;
        if !(0.0..=0.5).contains(&hidden) {
            return Err(Fault::Calibration);
        }
        let rows = self.rows as f64;
        let Component {
            left,
            width,
            top,
            bottom,
        } = component;
        if !(0.0..=rows).contains(&top) || !(top..=rows).contains(&bottom) || bottom == top {
            return Err(Fault::BadFrame);
        }
        let (s, c) = self.pitch.sin_cos();
        let d = c + s * (self.cy - 0.5) / self.fy;
        let mut lens = self.lens;
        lens.fx *= d;
        let det = lens.bucket(left, width)?;
        let [z] = det.points() else { return Ok(det) };
        if bottom - top < 15. {
            return Ok(Detections::default());
        }
        if bottom >= (1. - hidden) * rows - 8. {
            return Ok(det);
        }
        let v = (bottom - self.cy) / self.fy;
        let denom = s + c * v;
        if denom <= 0. {
            return Ok(Detections::default());
        }
        let x = self.height * (c - s * v) / denom + lens.bin_radius;
        let by_floor = x / z.bearing.cos();
        if !(0.13..=3.0).contains(&by_floor) || (by_floor - z.range).abs() > 0.12 * z.range + 0.018
        {
            return Ok(Detections::default());
        }
        if z.range <= 0.32 {
            return Ok(det);
        }
        let weight = match fusion {
            Fusion::Width => return Ok(det),
            Fusion::Fixed => 0.40,
            Fusion::Weighted {
                radius_sd: sigma,
                optical_scale: scale,
            } => {
                // The same radius enters both estimates. Keep its covariance.
                let a = z.range / lens.bin_radius;
                let b = 1. / z.bearing.cos();
                let depth = x - lens.bin_radius;
                let dz = depth / self.height;
                let slope = self.height * (1. + dz * dz);
                let vw = (a * sigma).powi(2)
                    + z.range.powi(2) * ((0.008 * scale).powi(2) + (3.0 / width).powi(2));
                let vf = (sigma * b).powi(2)
                    + b.powi(2)
                        * ((0.001 * scale * dz).powi(2)
                            + slope.powi(2) * ((0.0035 * scale).powi(2) + (2.5 / self.fy).powi(2)));
                let shared = a * b * sigma * sigma;
                ((vw - shared) / (vw + vf - 2. * shared)).clamp(0., 0.80)
            }
        };
        Detections::from_slice(
            &[Polar {
                range: z.range + weight * (by_floor - z.range),
                bearing: z.bearing,
            }],
            0,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vision::Camera;
    fn cam() -> SphereCamera {
        SphereCamera {
            lens: Camera::example(),
            rows: 360,
            cy: 180.,
            fy: 753.8727570636,
            height: 0.106,
            pitch: 13f64.to_radians(),
        }
    }
    fn seen() -> Component {
        Component {
            left: 174.,
            width: 292.,
            top: 0.,
            bottom: 171.,
        }
    }
    #[test]
    fn independent_ideal_bucket() {
        // From the per-ray I422 oracle at chassis 650 mm, sensor 55 mm forward.
        let c = cam();
        for f in [
            Fusion::Width,
            Fusion::Fixed,
            Fusion::Weighted {
                radius_sd: 0.005,
                optical_scale: 1.,
            },
        ] {
            let z = c.bin(seen(), 0., f).unwrap();
            let [p] = z.points() else {
                panic!("lost depth")
            };
            assert!((p.range - 0.595).abs() < 0.004);
            assert!(p.bearing.abs() < 1e-12);
        }
    }
    #[test]
    fn clipped_floor_does_not_imply_a_long_range() {
        let c = SphereCamera {
            height: 0.130,
            ..cam()
        };
        let z = Component {
            // A 50% crop of a 360-row sensor ends at row 180. A component
            // ending at row 140 would show the floor above that boundary.
            bottom: 180.,
            ..seen()
        };
        let width = c.bin(z, 0.5, Fusion::Width).unwrap();
        let fused = c.bin(z, 0.5, Fusion::Fixed).unwrap();
        assert_eq!(width.points().len(), 1);
        assert_eq!(width.points()[0].range, fused.points()[0].range);
        let visible_wrong = Component {
            bottom: 140.,
            ..seen()
        };
        assert!(c
            .bin(visible_wrong, 0.5, Fusion::Width)
            .unwrap()
            .points()
            .is_empty());
        let wrong = Component {
            bottom: 75.,
            ..seen()
        };
        assert!(cam()
            .bin(wrong, 0., Fusion::Fixed)
            .unwrap()
            .points()
            .is_empty());
    }
    #[test]
    fn no_depth_from_the_side_of_a_bin() {
        let z = Component { left: 0., ..seen() };
        let det = cam().bin(z, 0., Fusion::Fixed).unwrap();
        assert!(det.points().is_empty());
        assert_eq!(det.edge_hint(), 1);
        let short = Component {
            bottom: 10.,
            ..seen()
        };
        assert!(cam()
            .bin(short, 0., Fusion::Width)
            .unwrap()
            .points()
            .is_empty());
    }
    #[test]
    fn reject_invalid_component_and_noise() {
        assert!(cam()
            .bin(
                Component {
                    bottom: f64::NAN,
                    ..seen()
                },
                0.,
                Fusion::Width
            )
            .is_err());
        assert!(cam()
            .bin(
                Component {
                    top: 180.,
                    ..seen()
                },
                0.,
                Fusion::Width
            )
            .is_err());
        assert!(cam().bin(seen(), -0.1, Fusion::Width).is_err());
        assert!(cam()
            .bin(
                seen(),
                0.,
                Fusion::Weighted {
                    radius_sd: 0.,
                    optical_scale: 1.
                }
            )
            .is_err());
        assert!(cam()
            .bin(
                seen(),
                0.,
                Fusion::Weighted {
                    radius_sd: 0.001,
                    optical_scale: f64::NAN
                }
            )
            .is_err());
    }
    #[test]
    fn normalized_chroma_uses_actual_cropped_samples() {
        for n in [360, 480] {
            let roi = Crop::inspection(n).unwrap();
            assert_eq!(roi.rows(), n * 3 / 5);
            assert!((roi.hidden() - 0.4).abs() < 1e-10);
            let p = roi.rows() as usize * 320;
            assert_eq!(roi.area(p), Ok(1.));
            assert_eq!(roi.area(p + 1), Err(Fault::BadFrame));
            assert_eq!(roi.area(p / 2), Ok(0.5));
        }
        assert!(Crop::upper(360, 0).is_err());
        assert!(Crop::upper(480, 481).is_err());
        assert!(Crop::inspection(u16::MAX).is_err());
    }
    #[test]
    fn steep_pitch_moves_the_first_stop_closer() {
        let mut c = cam();
        let m = Mount {
            forward: 0.055,
            ..Mount::default()
        };
        assert_eq!(c.bin_stands(m).unwrap(), (0.98, 0.65));
        c.pitch = 25f64.to_radians();
        assert_eq!(c.bin_stands(m).unwrap(), (0.70, 0.52));
    }
}
