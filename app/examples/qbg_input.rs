//! Same YUV420 input as YoloModel::image_detections for the isolated QBG test.
//! Protocol: little-endian i32 JPEG length, JPEG bytes -> width, height, I420.
//! Does not open any camera, TPU or serial port.
use akars::image_bridge::ImagePreprocessor;
use akars::tpu::{preprocess_frame, ModelInputFormat};
use std::error::Error;
use std::io::{self, BufRead, Read, Write};

fn main() -> Result<(), Box<dyn Error>> {
    let fmt = ModelInputFormat::Yuv420Planar;
    let mut input = vec![0; fmt.buffer_len(640, 480)?];
    let mut rgb = ImagePreprocessor::new();
    let mut jpeg = Vec::new();
    let mut reader = io::stdin().lock();
    let mut writer = io::BufWriter::new(io::stdout().lock());
    while !reader.fill_buf()?.is_empty() {
        let mut size = [0; 4];
        reader.read_exact(&mut size)?;
        let size = i32::from_le_bytes(size);
        if !(1..=32 * 1024 * 1024).contains(&size) {
            return Err("invalid JPEG length".into());
        }
        jpeg.resize(size as usize, 0);
        reader.read_exact(&mut jpeg)?;
        let (frame, meta) = rgb.image_to_i422(&jpeg, 640, 480)?;
        preprocess_frame(&frame, &mut input, fmt, (640, 480))?;
        writer.write_all(&meta.src_w.to_le_bytes())?;
        writer.write_all(&meta.src_h.to_le_bytes())?;
        writer.write_all(&input)?;
        writer.flush()?;
    }
    Ok(())
}
