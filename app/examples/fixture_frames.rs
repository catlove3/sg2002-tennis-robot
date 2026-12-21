//! Offline I422 fixtures and matching I420 bytes for the SG2002 ABI test.
//! Reads the same 10-field crop descriptions as model_lab. No device access.
use akars::tpu::{preprocess_frame, ModelInputFormat};
use std::error::Error;
use std::fs::{self, File};
use std::io::{self, BufRead, Write};
use std::path::PathBuf;

#[path = "support/view.rs"]
mod view;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let images = PathBuf::from(args.next().ok_or("expected image folder")?);
    let dir = PathBuf::from(args.next().ok_or("expected new output folder")?);
    if args.next().is_some() {
        return Err("unexpected argument".into());
    }
    fs::create_dir(&dir)?;
    let fmt = ModelInputFormat::Yuv420Planar;
    for line in io::stdin().lock().lines() {
        let line = line?;
        let f: Vec<_> = line.split(',').collect();
        if f.len() != 10 || !f[1].ends_with(".jpg") || f[1].contains(['/', '\\']) {
            return Err("expected ten fields and a JPEG filename".into());
        }
        let id = f[0].parse::<u32>()?;
        let img = image::open(images.join(f[1]))?.into_rgb8();
        let frame = view::View::parse(&f[3..])?.render(&img)?;
        let mut input = vec![0; fmt.buffer_len(640, 480)?];
        preprocess_frame(&frame, &mut input, fmt, (640, 480))?;
        File::create_new(dir.join(format!("{id}.i422")))?.write_all(&frame.pixels)?;
        File::create_new(dir.join(format!("{id}.input")))?.write_all(&input)?;
    }
    Ok(())
}
