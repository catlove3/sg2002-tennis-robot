//! Read JPEG files only. Run as qbg_detect --gate4 MODEL.cvimodel FILE.jpg ...
//! No camera, serial port, motor, or arm is opened by this program.

use akars::tpu::{InferenceConfig, YoloModel};
use std::error::Error;
use std::path::Path;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let usage = "usage: qbg_detect --gate4 MODEL.cvimodel IMAGE.jpg ...";
    if args.next().ok_or(usage)? != "--gate4" {
        return Err(usage.into());
    }
    let model_path = args.next().ok_or(usage)?;
    if args.len() == 0 {
        return Err(usage.into());
    }
    let mut model = YoloModel::open_gate4(Path::new(&model_path))?;
    for (i, path) in args.enumerate() {
        let jpeg = std::fs::read(path)?;
        let items = model.image_detections(&jpeg, InferenceConfig::default())?;
        let mut fields = vec!["GATE4".to_owned(), i.to_string(), items.len().to_string()];
        for d in items {
            let b = d.bbox;
            fields.push(format!("{}:{}:{}:{}:{}", b.x, b.y, b.w, b.h, d.score));
        }
        println!("{}", fields.join(","));
    }
    Ok(())
}
