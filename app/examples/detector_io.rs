//! Offline comparison with exported ONNX detectors, without device access.
//! "rgb" reads repeated little-endian JPEG lengths and bytes and returns
//! original widths, heights and letterboxed 640x480 planar RGB bytes.
//! "boxes" reads original width, height and [1,5,6300] f32 output and
//! returns detections after the same decoding, NMS and clipping as the car.

use akars::detector::{correct_yolo_boxes, nms, parse_yolov8_output};
use akars::image_bridge::ImagePreprocessor;
use akars::tpu::InferenceConfig;
use akars::tracking::valid_box;
use std::error::Error;
use std::io::{self, BufRead, Read, Write};

const WIDTH: i32 = 640;
const HEIGHT: i32 = 480;
const OUTPUT: usize = 5 * 6300;

fn read_dim(reader: &mut impl Read, limit: i32) -> Result<i32, Box<dyn Error>> {
    let mut bytes = [0; 4];
    reader.read_exact(&mut bytes)?;
    let n = i32::from_le_bytes(bytes);
    if !(1..=limit).contains(&n) {
        return Err("invalid detector_io request size".into());
    }
    Ok(n)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mode = std::env::args().nth(1).ok_or("expected rgb or boxes")?;
    if !matches!(mode.as_str(), "rgb" | "boxes") {
        return Err("expected rgb or boxes".into());
    }
    let mut reader = io::stdin().lock();
    let mut writer = io::stdout().lock();
    let mut jpeg = Vec::new();
    let mut pre = ImagePreprocessor::new();
    let mut rgb = vec![0; (WIDTH * HEIGHT * 3) as usize];
    let mut raw = vec![0; OUTPUT * 4];
    let cfg = InferenceConfig::default();
    while !reader.fill_buf()?.is_empty() {
        if mode == "rgb" {
            jpeg.resize(read_dim(&mut reader, 32 * 1024 * 1024)? as usize, 0);
            reader.read_exact(&mut jpeg)?;
            let meta = pre.mjpeg_to_rgb_planar(&jpeg, &mut rgb, WIDTH, HEIGHT)?;
            writer.write_all(&meta.src_w.to_le_bytes())?;
            writer.write_all(&meta.src_h.to_le_bytes())?;
            writer.write_all(&rgb)?;
        } else {
            let w = read_dim(&mut reader, 65535)?;
            let h = read_dim(&mut reader, 65535)?;
            reader.read_exact(&mut raw)?;
            let values: Vec<_> = raw
                .chunks_exact(4)
                .map(|x| f32::from_le_bytes([x[0], x[1], x[2], x[3]]))
                .collect();
            let mut boxes = parse_yolov8_output(
                &values,
                [1, 5, 6300, 1],
                cfg.classes_num,
                cfg.confidence_threshold,
            );
            nms(&mut boxes, cfg.iou_threshold);
            correct_yolo_boxes(&mut boxes, h, w, HEIGHT, WIDTH);
            boxes.retain(|d| valid_box(d, w, h));
            writer.write_all(&(boxes.len() as u32).to_le_bytes())?;
            for d in boxes {
                let b = d.bbox;
                for x in [b.x, b.y, b.w, b.h, d.score] {
                    writer.write_all(&x.to_le_bytes())?;
                }
            }
        }
        writer.flush()?;
    }
    Ok(())
}
