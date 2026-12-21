//! Prepare a saved JPEG or PNG for the same planar input path as a camera.
//! This is a test route; camera frames already arrive in I422.

use super::{
    checked_image_len, clamp_u8, ImageBridgeError, ImagePreprocessTiming, ImagePreprocessor,
};
use crate::camera::CameraFrame;

impl ImagePreprocessor {
    /// Decode, letterbox and simulate an I422 camera at the specified size.
    /// The returned timing contains the original dimensions for box remapping.
    pub fn image_to_i422(
        &mut self,
        bytes: &[u8],
        width: u16,
        height: u16,
    ) -> Result<(CameraFrame, ImagePreprocessTiming), ImageBridgeError> {
        let mut rgb = vec![0; checked_image_len(width.into(), height.into(), 3)?];
        let meta = self.mjpeg_to_rgb_planar(bytes, &mut rgb, width.into(), height.into())?;
        Ok((rgb_planar_to_i422(&rgb, width, height)?, meta))
    }
}

/// Full-range BT.601. Average the two neighbours before chroma quantisation.
pub fn rgb_planar_to_i422(
    rgb: &[u8],
    width: u16,
    height: u16,
) -> Result<CameraFrame, ImageBridgeError> {
    if width == 0
        || height == 0
        || !width.is_multiple_of(2)
        || rgb.len() != checked_image_len(width.into(), height.into(), 3)?
    {
        return Err(ImageBridgeError::InvalidInput("invalid RGB input for I422"));
    }
    let n = width as usize * height as usize;
    let (r, gb) = rgb.split_at(n);
    let (g, b) = gb.split_at(n);
    let mut pixels = vec![0; 2 * n];
    let (y, uv) = pixels.split_at_mut(n);
    let (u, v) = uv.split_at_mut(n / 2);
    let luma = |i: usize| {
        ((19595 * i32::from(r[i]) + 38470 * i32::from(g[i]) + 7471 * i32::from(b[i]) + 32768) >> 16)
            as u8
    };
    for p in 0..n / 2 {
        let i = p * 2;
        y[i] = luma(i);
        y[i + 1] = luma(i + 1);
        let sum = |c: &[u8]| i32::from(c[i]) + i32::from(c[i + 1]);
        let (r, g, b) = (sum(r), sum(g), sum(b));
        u[p] = clamp_u8(128 + ((-11059 * r - 21709 * g + 32768 * b + 65536) >> 17));
        v[p] = clamp_u8(128 + ((32768 * r - 27439 * g - 5329 * b + 65536) >> 17));
    }
    Ok(CameraFrame {
        pixels,
        width,
        height,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::image_bridge::yuv422p_to_yuv420p;

    #[test]
    fn planar_primaries_map_to_full_range_601() {
        let red_blue = [255, 255, 0, 0, 0, 0, 0, 0, 0, 0, 255, 255];
        let c = rgb_planar_to_i422(&red_blue, 2, 2).unwrap();
        assert_eq!(&c.pixels, &[76, 76, 29, 29, 85, 255, 255, 107]);
        let mut input = [0; 6];
        yuv422p_to_yuv420p(&c.pixels, &mut input, 2, 2).unwrap();
        assert_eq!(&input, &[76, 76, 29, 29, 170, 181]);
        assert!(rgb_planar_to_i422(&red_blue, 1, 4).is_err());
        assert!(rgb_planar_to_i422(&red_blue[..11], 2, 2).is_err());
    }

    #[test]
    fn png_can_use_the_camera_path_with_the_original_shape() {
        let im = image::RgbImage::from_pixel(5, 3, image::Rgb([255, 255, 255]));
        let mut cursor = std::io::Cursor::new(Vec::new());
        im.write_to(&mut cursor, image::ImageFormat::Png).unwrap();
        let (frame, meta) = ImagePreprocessor::new()
            .image_to_i422(cursor.get_ref(), 10, 8)
            .unwrap();
        assert_eq!((meta.src_w, meta.src_h), (5, 3));
        assert_eq!(frame.pixels.len(), 160);
        assert!(frame.pixels[..10].iter().all(|&x| x == 0));
        assert!(frame.pixels[10..70].iter().all(|&x| x == 255));
        assert!(frame.pixels[80..].iter().all(|&x| x == 128));
    }
}
