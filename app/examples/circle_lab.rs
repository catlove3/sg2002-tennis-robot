//! Re-render the exact I422 views evaluated by model_lab. Use only the
//! supplied detector box to find a local circle. No model or device is opened.
#[path = "support/view.rs"]
mod view;

use akars::ball_circle::measure;
use akars::detector::{Box2d, Detection};
use std::collections::BTreeMap;
use std::error::Error;
use std::hint::black_box;
use std::io::{self, BufRead};
use std::path::PathBuf;
use std::time::Instant;

fn main() -> Result<(), Box<dyn Error>> {
    let folder = PathBuf::from(std::env::args_os().nth(1).ok_or("missing directory")?);
    let mut images = BTreeMap::new();
    for line in io::stdin().lock().lines() {
        let line = line?;
        let f: Vec<_> = line.split(',').collect();
        if f.len() != 12 || !f[1].ends_with(".jpg") || f[1].contains('/') || f[1].contains('\\') {
            return Err("bad row".into());
        }
        let id: usize = f[0].parse()?;
        let path = folder.join(f[1]);
        if !images.contains_key(f[1]) {
            images.insert(f[1].to_owned(), image::open(path)?.into_rgb8());
        }
        let view = view::View::parse(&f[3..10])?;
        let frame = view.render(&images[f[1]])?;
        let b: Vec<_> = f[10].split(':').collect();
        if b.len() != 7 {
            return Err("bad detection".into());
        }
        let d = Detection {
            bbox: Box2d {
                x: b[0].parse()?,
                y: b[1].parse()?,
                w: b[2].parse()?,
                h: b[3].parse()?,
            },
            score: b[4].parse()?,
            cls: b[5].parse()?,
            batch_idx: b[6].parse()?,
        };
        let start = Instant::now();
        let fit = measure(black_box(&frame), black_box(&d));
        let elapsed = start.elapsed().as_nanos();
        if let Some(c) = fit {
            let adjusted = c.calibrated(&frame, d, f[11].parse()?);
            let area = adjusted
                .map(|v| {
                    (v.bbox.w * v.bbox.h / (f32::from(frame.width) * f32::from(frame.height)))
                        .to_string()
                })
                .unwrap_or_default();
            println!(
                "{id},{},{},{},{},{},{},{area},{elapsed}",
                c.x, c.y, c.radius, c.support, c.rms_px, c.saturated
            );
        } else {
            println!("{id},,,,,,,,{elapsed}");
        }
    }
    Ok(())
}
