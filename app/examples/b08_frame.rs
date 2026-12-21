//! Offline saved-frame replay only. No camera or actuator access.
use akars::{
    image_bridge::ImagePreprocessor,
    tpu::{InferenceConfig, YoloModel},
};
use std::{error::Error, path::Path};

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let mode = args.next().ok_or("expected raw, raw-single or stock")?;
    let path = args.next().ok_or("expected model path")?;
    if !matches!(mode.as_str(), "raw" | "raw-single" | "stock") || args.len() == 0 {
        return Err("usage: b08_frame raw|raw-single|stock tennis.cvimodel image.jpg ...".into());
    }
    let mut model = YoloModel::open(Path::new(&path))?;
    let mut pre = ImagePreprocessor::new();
    let mut grid = vec![0; 640 * 480 / 2];
    let cfg = InferenceConfig::default();
    for (i, image) in args.enumerate() {
        let (frame, _) = pre.image_to_i422(&std::fs::read(image)?, 640, 480)?;
        let mut boxes = if mode != "stock" {
            model.infer_b08_raw(&frame, cfg, Some(&mut grid), &mut Default::default())?
        } else {
            model.infer(&frame, cfg)?
        };
        // The raw kernel orders detections by descending logit, stable on ties.
        // The single-ball qualifier can use its first valid detection.
        if mode == "raw-single" {
            boxes.truncate(1);
        }
        print!("B08 {i} {}", boxes.len());
        for d in boxes {
            let b = d.bbox;
            print!(" {} {} {} {} {}", b.x, b.y, b.w, b.h, d.score);
        }
        println!();
    }
    Ok(())
}
