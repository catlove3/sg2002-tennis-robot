//! Shared synthetic crop and photometric transform for host experiments.
use akars::camera::CameraFrame;
use akars::image_bridge::rgb_planar_to_i422;
use image::{Rgb, RgbImage};
use std::error::Error;

pub struct View {
    width: u16,
    height: u16,
    left: f64,
    top: f64,
    crop_width: f64,
    gain: f64,
    blur: f32,
}

impl View {
    pub fn parse(f: &[&str]) -> Result<Self, Box<dyn Error>> {
        let v = Self {
            width: f[0].parse()?,
            height: f[1].parse()?,
            left: f[2].parse()?,
            top: f[3].parse()?,
            crop_width: f[4].parse()?,
            gain: f[5].parse()?,
            blur: f[6].parse()?,
        };
        if !matches!((v.width, v.height), (640, 480) | (640, 360))
            || !v.left.is_finite()
            || !v.top.is_finite()
            || !(16.0..=16384.0).contains(&v.crop_width)
            || !(0.0..=4.0).contains(&v.gain)
            || !(0.0..=8.0).contains(&v.blur)
        {
            return Err("invalid virtual view".into());
        }
        Ok(v)
    }

    pub fn render(&self, source: &RgbImage) -> Result<CameraFrame, Box<dyn Error>> {
        let step = self.crop_width / f64::from(self.width);
        let mut rgb = RgbImage::from_fn(self.width.into(), self.height.into(), |x, y| {
            let sx = self.left + (f64::from(x) + 0.5) * step - 0.5;
            let sy = self.top + (f64::from(y) + 0.5) * step - 0.5;
            if sx < 0.0
                || sy < 0.0
                || sx >= f64::from(source.width() - 1)
                || sy >= f64::from(source.height() - 1)
            {
                return Rgb([0; 3]);
            }
            let (ix, iy) = (sx as u32, sy as u32);
            let (a, b) = (sx.fract(), sy.fract());
            Rgb(std::array::from_fn(|c| {
                let line = |row| {
                    f64::from(source.get_pixel(ix, row)[c]) * (1.0 - a)
                        + f64::from(source.get_pixel(ix + 1, row)[c]) * a
                };
                (self.gain * ((1.0 - b) * line(iy) + b * line(iy + 1)))
                    .round()
                    .clamp(0.0, 255.0) as u8
            }))
        });
        if self.blur > 0.0 {
            rgb = image::imageops::blur(&rgb, self.blur);
        }
        let n = usize::from(self.width) * usize::from(self.height);
        let mut planar = vec![0; n * 3];
        for (i, p) in rgb.pixels().enumerate() {
            for c in 0..3 {
                planar[c * n + i] = p[c];
            }
        }
        Ok(rgb_planar_to_i422(&planar, self.width, self.height)?)
    }
}
