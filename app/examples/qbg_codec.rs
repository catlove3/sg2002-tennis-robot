//! Offline reader for a 640x480 YOLO gate4 export. Never opens hardware.
//! The FP32 input is LTRB/4 plus the original score, in channel-first order.
//! Each packed frame has 6300 candidate-major tuples padded by zeros, then
//! contiguous arrays of u4 pairs, f16-LE scales, and u8 zero points.
//! Both "restore" and "decode" emit ordinary planar pixel xywh and score.
//! Commands are stdin/stdout filters. Frame size and group are out-of-band.

use std::error::Error;
use std::io::{self, BufRead, Read, Write};

const N: usize = 6300;
const VALUES: usize = N * 5;
const F32_BYTES: usize = VALUES * 4;
type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn step_f32(raw: u16) -> Result<f32> {
    let exp = u32::from(raw >> 10);
    let mantissa = u32::from(raw & 1023);
    match exp {
        0 if mantissa != 0 => Ok(mantissa as f32 * (1. / 16_777_216.)),
        1..=30 => Ok(f32::from_bits(((exp + 112) << 23) | (mantissa << 13))),
        _ => Err("expected a finite positive FP16 scale".into()),
    }
}

/// Round a nonnegative FP32 value to binary16, ties to even. Underflow and
/// all-zero groups use a scale of exactly one, matching the reference encoder.
fn step_f16(x: f32) -> Result<u16> {
    if !x.is_finite() || !(0.0..65_520.0).contains(&x) {
        return Err("unrepresentable scale".into());
    }
    if x < 1. / 16_384. {
        let small = (x * 16_777_216.).round_ties_even() as u16;
        return Ok(if small == 0 { 0x3c00 } else { small });
    }
    let raw = x.to_bits();
    let biased = raw - (112 << 23);
    let rounded = biased + 0xfff + ((biased >> 13) & 1);
    Ok((rounded >> 13) as u16)
}

fn groups(g: usize) -> usize {
    VALUES.div_ceil(g)
}

fn total(g: usize) -> usize {
    groups(g) * (g / 2 + 3)
}

fn write_group(block: &[f32], dst: &mut [u8]) -> Result<(u16, u8)> {
    let (mut lo, mut hi) = (0.0_f32, 0.0_f32);
    for &v in block {
        if !v.is_finite() {
            return Err("non-finite value".into());
        }
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let scale = step_f16((hi - lo) / 15.)?;
    let unit = step_f32(scale)?;
    let zero = (-lo / unit).round_ties_even().clamp(0., 15.) as u8;
    let q = |x: f32| ((x / unit).round_ties_even() + f32::from(zero)).clamp(0., 15.) as u8;
    for (pair, byte) in block.chunks_exact(2).zip(dst) {
        *byte = q(pair[0]) | q(pair[1]) << 4;
    }
    Ok((scale, zero))
}

fn encode(values: &[f32], packed: &mut [u8], g: usize) -> Result<()> {
    let (codes, tail) = packed.split_at_mut(groups(g) * (g / 2));
    let (scales, zeros) = tail.split_at_mut(groups(g) * 2);
    let mut block = [0.; 128];
    for (i, dst) in codes.chunks_exact_mut(g / 2).enumerate() {
        for (j, slot) in block[..g].iter_mut().enumerate() {
            let t = i * g + j;
            *slot = if t < VALUES {
                values[t % 5 * N + t / 5]
            } else {
                0.
            };
        }
        let (step, zero) = write_group(&block[..g], dst)?;
        scales[2 * i..2 * i + 2].copy_from_slice(&step.to_le_bytes());
        zeros[i] = zero;
    }
    Ok(())
}

fn decode(packed: &[u8], values: &mut [f32], g: usize) -> Result<()> {
    let (codes, tail) = packed.split_at(groups(g) * (g / 2));
    let (scales, zeros) = tail.split_at(groups(g) * 2);
    for i in 0..groups(g) {
        let unit = step_f32(u16::from_le_bytes([scales[2 * i], scales[2 * i + 1]]))?;
        if zeros[i] > 15 {
            return Err("invalid zero point".into());
        }
        for t in i * g..(i + 1) * g {
            let q = (codes[t / 2] >> (4 * (t % 2))) & 15;
            if t >= VALUES {
                if q != zeros[i] {
                    return Err("nonzero padding".into());
                }
                continue;
            }
            values[t % 5 * N + t / 5] = (f32::from(q) - f32::from(zeros[i])) * unit;
        }
    }
    Ok(())
}

fn to_pixels(values: &mut [f32]) -> Result<()> {
    for i in 0..N {
        let (offset, width, stride) = match i {
            0..4800 => (0, 80, 8.),
            4800..6000 => (4800, 40, 16.),
            _ => (6000, 20, 32.),
        };
        let ax = ((i - offset) % width) as f32 + 0.5;
        let ay = ((i - offset) / width) as f32 + 0.5;
        let left = ax - 4. * values[i];
        let top = ay - 4. * values[N + i];
        let right = ax + 4. * values[2 * N + i];
        let bottom = ay + 4. * values[3 * N + i];
        values[i] = (left + right) * 0.5 * stride;
        values[N + i] = (top + bottom) * 0.5 * stride;
        values[2 * N + i] = (right - left) * stride;
        values[3 * N + i] = (bottom - top) * stride;
    }
    if !values.iter().all(|x| x.is_finite()) {
        return Err("non-finite restored output".into());
    }
    Ok(())
}

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1);
    let usage = "expected encode 32|128, decode 32|128, or restore";
    let mode = args.next().ok_or(usage)?;
    let g = match (mode.as_str(), args.next().as_deref()) {
        ("encode" | "decode", Some("32")) | ("restore", None) => 32,
        ("encode" | "decode", Some("128")) => 128,
        _ => return Err(usage.into()),
    };
    if args.next().is_some() {
        return Err(usage.into());
    }
    let mut input = io::stdin().lock();
    let mut out = io::BufWriter::new(io::stdout().lock());
    let mut packed = vec![0; total(g)];
    let mut raw = vec![0; F32_BYTES];
    let mut values = vec![0.; VALUES];
    while !input.fill_buf()?.is_empty() {
        if mode == "decode" {
            input.read_exact(&mut packed)?;
            decode(&packed, &mut values, g)?;
        } else {
            input.read_exact(&mut raw)?;
            for (x, bytes) in values.iter_mut().zip(raw.chunks_exact(4)) {
                *x = f32::from_le_bytes(bytes.try_into()?);
            }
        }
        if mode == "encode" {
            encode(&values, &mut packed, g)?;
            out.write_all(&packed)?;
        } else {
            to_pixels(&mut values)?;
            for (&v, dst) in values.iter().zip(raw.chunks_exact_mut(4)) {
                dst.copy_from_slice(&v.to_le_bytes());
            }
            out.write_all(&raw)?;
        }
        out.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_positive_finite_scale_and_rounding_boundaries() {
        for value in 1..0x7c00 {
            assert_eq!(step_f16(step_f32(value).unwrap()).unwrap(), value);
        }
        for value in [0, 0x8000, 0x7c00, 0x7fff, 0xffff] {
            assert!(step_f32(value).is_err());
        }
        assert_eq!(step_f16(1. + 1. / 2048.).unwrap(), 0x3c00);
        assert_eq!(step_f16(1. + 3. / 2048.).unwrap(), 0x3c02);
        assert_eq!(step_f16(0.).unwrap(), 0x3c00);
        assert_eq!(step_f16(1. / 33_554_432.).unwrap(), 0x3c00);
        assert_eq!(step_f16(3. / 33_554_432.).unwrap(), 2);
        assert!(step_f16(65520.).is_err());
    }

    #[test]
    fn order_zero_and_padding() {
        assert_eq!(total(32), 18715);
        assert_eq!(total(128), 16549);
        let mut data = vec![0.; VALUES];
        for t in 0..VALUES {
            data[t % 5 * N + t / 5] = (t % 16) as f32 - 4.;
        }
        for g in [32, 128] {
            let mut packet = vec![0; total(g)];
            let mut decoded = vec![0.; VALUES];
            encode(&data, &mut packet, g).unwrap();
            assert_eq!(packet[0], 0x10);
            decode(&packet, &mut decoded, g).unwrap();
            // The last, padded group has its own scale.
            for t in 0..(VALUES / g) * g {
                let index = t % 5 * N + t / 5;
                assert_eq!(data[index], decoded[index]);
            }
            packet[VALUES / 2] ^= 1;
            assert!(decode(&packet, &mut decoded, g).is_err());
            packet[VALUES / 2] ^= 1;
            *packet.last_mut().unwrap() = 16;
            assert!(decode(&packet, &mut decoded, g).is_err());
        }
    }

    #[test]
    fn known_scale_grid_and_score() {
        let mut values = vec![0.25; VALUES];
        values[4 * N..].fill(0.8125);
        to_pixels(&mut values).unwrap();
        for (i, x, y, diameter) in [
            (0, 4., 4., 16.),
            (4799, 636., 476., 16.),
            (4800, 8., 8., 32.),
            (5999, 632., 472., 32.),
            (6000, 16., 16., 64.),
            (6299, 624., 464., 64.),
        ] {
            assert_eq!(
                [
                    values[i],
                    values[N + i],
                    values[2 * N + i],
                    values[3 * N + i]
                ],
                [x, y, diameter, diameter]
            );
            assert_eq!(values[4 * N + i], 0.8125);
        }
        values[0] = f32::NAN;
        assert!(to_pixels(&mut values).is_err());
    }
}
