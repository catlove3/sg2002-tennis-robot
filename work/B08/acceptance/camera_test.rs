#[cfg(test)]
mod b08_alignment {
    use super::*;

    #[test]
    fn frame_equivalence() {
        let mut seed = 925u32;
        let preset = color_preset(config::BucketColor::Red);
        for (w, h, dw, dh) in [
            (640, 480, 640, 480),
            (640, 360, 640, 480),
            (640, 480, 512, 384),
            (640, 480, 768, 576),
            (62, 34, 94, 78),
            (66, 34, 62, 28),
            (4, 2, 4, 4),
            (2, 128, 32, 32),
            (130, 2, 32, 32),
        ] {
            let frame: Vec<_> = (0..w * h * 2)
                .map(|_| {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    (seed >> 24) as u8
                })
                .collect();
            let mut expected = vec![0; dw * dh * 3 / 2];
            crate::image_bridge::yuv422p_to_yuv420p_scaled(
                &frame,
                &mut expected,
                w as i32,
                h as i32,
                dw as i32,
                dh as i32,
            )
            .unwrap();
            let mut actual = vec![42; expected.len()];
            let mut red = vec![42; w * h / 2];
            crate::b08::prepare(&frame, (w, h), &mut actual, (dw, dh), Some(&mut red)).unwrap();
            assert!(actual == expected, "{w}x{h} -> {dw}x{dh}");
            let layout = ChromaLayout::for_format(PlanarFormat::I422, w as i32, h as i32);
            for (i, &got) in red.iter().enumerate() {
                let (h, s, v) = sample_hsv(&frame, w, &layout, i % (w / 2), i / (w / 2));
                assert_eq!(got, preset.matches(h, s, v) as u8);
            }
            actual.fill(42);
            crate::b08::prepare(&frame, (w, h), &mut actual, (dw, dh), None).unwrap();
            assert!(actual == expected);
        }
    }

    #[test]
    fn red_exhaustive() {
        let preset = color_preset(config::BucketColor::Red);
        // All 256^3 YUV combinations in 256 strips. Two identical luma
        // values isolate the predicate from the averaging tested above.
        let n = 256 * 512;
        let mut frame = vec![0; n * 2];
        let mut dst = vec![0; n * 3 / 2];
        let mut mask = vec![0; n / 2];
        for i in 0..n / 2 {
            frame[n + i] = (i / 256) as u8;
            frame[n + n / 2 + i] = i as u8;
        }
        for y in 0..=255 {
            frame[..n].fill(y);
            crate::b08::prepare(&frame, (512, 256), &mut dst, (512, 256), Some(&mut mask)).unwrap();
            for (i, &got) in mask.iter().enumerate() {
                let (r, g, b) = yuv_to_rgb(y, (i / 256) as u8, i as u8);
                let (h, s, v) = rgb2hsv(r, g, b);
                assert_eq!(got, preset.matches(h, s, v) as u8, "y={y} uv={i}");
            }
        }
    }
}
