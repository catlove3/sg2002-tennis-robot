//! Offline CV181x model experiment. No camera, motors or shell commands.
//!
//! Usage: model_lab MODEL IMAGE_DIR <cases.csv
//! Each line: id,filename,mode,width,height,left,top,crop_width,gain,blur
//! 'photo' feeds the original bytes. 'direct' and 'both' create a synthetic
//! I422 camera view from a labelled region. 'both' also checks the two-step
//! conversion and copy path. Only CVI_* records are part of the result.

use akars::camera::CameraFrame;
use akars::detector::Detection;
use akars::tpu::{open_model, preprocess_frame, InferenceConfig, ModelInputFormat, YoloModel};
use std::collections::BTreeMap;
use std::error::Error;
use std::io::{self, BufRead};
use std::path::PathBuf;

#[path = "support/view.rs"]
mod view;
use view::View;

fn staged(
    model: &mut YoloModel,
    frame: &CameraFrame,
    cfg: InferenceConfig,
) -> Result<Vec<Detection>, Box<dyn Error>> {
    let (dw, dh) = model.input_dimensions();
    let format = model.input_format();
    let mut input = vec![0; format.buffer_len(dw, dh)?];
    preprocess_frame(frame, &mut input, format, (dw, dh))?;
    let (w, h) = (i32::from(frame.width), i32::from(frame.height));
    Ok(match format {
        ModelInputFormat::RgbPlanar => model.infer_rgb_planar_timed(&input, w, h, cfg, None)?,
        _ => model.infer_yuv420_timed(&input, w, h, cfg, None)?,
    })
}

fn boxes(items: &[Detection]) -> String {
    items
        .iter()
        .map(|d| {
            let b = d.bbox;
            format!(
                "{}:{}:{}:{}:{}:{}:{}",
                b.x, b.y, b.w, b.h, d.score, d.cls, d.batch_idx
            )
        })
        .collect::<Vec<_>>()
        .join("|")
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 2 {
        return Err("usage: model_lab MODEL IMAGE_DIR <cases.csv".into());
    }
    let folder = PathBuf::from(&args[1]);
    let mut model = open_model(&args[0])?;
    let (w, h) = model.input_dimensions();
    println!("CVI_INPUT,{w},{h},{:?}", model.input_format());
    let mut images = BTreeMap::new();
    let mut runs = 0;
    for line in io::stdin().lock().lines() {
        let line = line?;
        let f: Vec<_> = line.split(',').collect();
        if f.len() != 10 || !f[1].ends_with(".jpg") || f[1].contains('/') || f[1].contains('\\') {
            return Err("expected ten fields and a JPEG filename".into());
        }
        let id: u32 = f[0].parse()?;
        let path = folder.join(f[1]);
        let cfg = InferenceConfig::default();
        let items = match f[2] {
            "photo" => model.image_detections(&std::fs::read(path)?, cfg)?,
            "direct" | "both" => {
                if !images.contains_key(f[1]) {
                    images.insert(f[1].to_owned(), image::open(path)?.into_rgb8());
                }
                let view = View::parse(&f[3..])?;
                let frame = view.render(&images[f[1]])?;
                let detections = model.infer(&frame, cfg)?;
                if f[2] == "both" && boxes(&detections) != boxes(&staged(&mut model, &frame, cfg)?)
                {
                    return Err(format!("direct/staged output mismatch on case {id}").into());
                }
                detections
            }
            _ => return Err("unknown mode".into()),
        };
        println!("CVI_BOXES,{id},{}", boxes(&items));
        runs += 1;
    }
    println!("CVI_DONE,{runs}");
    Ok(())
}
