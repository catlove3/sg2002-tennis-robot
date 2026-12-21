//! Detection-head experiment for the specific 640x480 one-class gate4 exports.
//! The CVI model emits four DFL distances divided by four, then confidence.
//! Reverse the gain and grid translation only for candidates above threshold.
//! Model identity is verified by the experiment driver. Do not auto-detect it
//! from shape or filename. Standard YOLO outputs have exactly the same shape.

use crate::detector::{Box2d, Detection};

pub const SITES: usize = 6300;
pub const VALUES: usize = 5 * SITES;

pub fn parse_gate4(values: &[f32], threshold: f32) -> Result<Vec<Detection>, &'static str> {
    if values.len() != VALUES || !(0.0..=1.0).contains(&threshold) {
        return Err("invalid gate4 tensor or threshold");
    }
    // Unsigned DFL has 16 bins. Allow a little rounding at the theoretical
    // maximum of 15/4, but reject an ordinary pixel head or a damaged buffer.
    let (distances, scores) = values.split_at(4 * SITES);
    if !distances.iter().all(|x| (0.0..=4.0).contains(x)) {
        return Err("expected normalized gate4 distances");
    }
    let mut result = Vec::new();
    for (i, &score) in scores.iter().enumerate() {
        if !score.is_finite() {
            return Err("non-finite gate4 score");
        }
        // Preserve parse_yolov8_output's strict threshold and >1 rejection.
        if score <= threshold || score > 1.0 {
            continue;
        }
        let (offset, width, stride) = match i {
            0..4800 => (0, 80, 8.),
            4800..6000 => (4800, 40, 16.),
            _ => (6000, 20, 32.),
        };
        let x = ((i - offset) % width) as f32 + 0.5;
        let y = ((i - offset) / width) as f32 + 0.5;
        let left = x - 4.0 * distances[i];
        let top = y - 4.0 * distances[SITES + i];
        let right = x + 4.0 * distances[2 * SITES + i];
        let bottom = y + 4.0 * distances[3 * SITES + i];
        if right > left && bottom > top {
            result.push(Detection {
                bbox: Box2d {
                    x: (left + right) * 0.5 * stride,
                    y: (top + bottom) * 0.5 * stride,
                    w: (right - left) * stride,
                    h: (bottom - top) * stride,
                },
                score,
                cls: 0,
                batch_idx: 0,
            });
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boundaries_and_xywh() {
        let mut values = vec![0.; VALUES];
        let cases = [
            (0, 4., 4., 8.),
            (4799, 636., 476., 8.),
            (4800, 8., 8., 16.),
            (5999, 632., 472., 16.),
            (6000, 16., 16., 32.),
            (6299, 624., 464., 32.),
        ];
        for (i, _, _, _) in cases {
            for (c, value) in [0.25, 0.5, 0.75, 1., 0.625].iter().enumerate() {
                values[c * SITES + i] = *value;
            }
        }
        let boxes = parse_gate4(&values, 0.5).unwrap();
        assert_eq!(boxes.len(), cases.len());
        for (d, (_, x, y, s)) in boxes.iter().zip(cases) {
            let b = d.bbox;
            assert_eq!((b.x, b.y, b.w, b.h), (x + s, y + s, s * 4., s * 6.));
            assert_eq!(d.score, 0.625);
        }
    }

    #[test]
    fn filters_just_like_pixel_head() {
        let mut a = vec![0.25; VALUES];
        a[4 * SITES..][..5].copy_from_slice(&[0.5, 0.5001, 1.0, 1.001, 0.75]);
        a[4] = 0.;
        a[2 * SITES + 4] = 0.;
        let b = parse_gate4(&a, 0.5).unwrap();
        assert_eq!(b.len(), 2);
        assert_eq!((b[0].score, b[1].score), (0.5001, 1.));
    }

    #[test]
    fn rejects_bad_inputs_including_pixel_model() {
        let mut a = vec![0.; VALUES];
        assert!(parse_gate4(&a[..VALUES - 1], 0.5).is_err());
        assert!(parse_gate4(&a, f32::NAN).is_err());
        a[SITES] = 32.;
        assert!(parse_gate4(&a, 0.5).is_err());
        a[SITES] = f32::NAN;
        assert!(parse_gate4(&a, 0.5).is_err());
        a[SITES] = 1.;
        a[VALUES - 1] = f32::INFINITY;
        assert!(parse_gate4(&a, 0.5).is_err());
    }
}
