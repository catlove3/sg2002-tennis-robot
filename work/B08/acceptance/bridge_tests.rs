// Standalone program linked with each C implementation. Compare the complete
// output bytes across ISAs, including the unscaled red grid for resized frames.
#[allow(dead_code)]
#[path = "../fusion/akars_fused_bridge.rs"]
mod b08;
use b08::{prepare, Decode, Head};
use std::io::{self, Write};

fn main() {
    let mut seed = 925u32;
    let mut stdout = io::stdout().lock();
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
        (66, 10, 66, 10),
        (126, 10, 126, 10),
        (2, 2, 2, 2),
    ] {
        let mut frame: Vec<_> = (0..2 * w * h)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as u8
            })
            .collect();
        // Include entire low-V blocks to exercise the vector maximum fast path.
        frame[3 * w * h / 2..3 * w * h / 2 + w].fill(134);
        let mut v = vec![0xa5; dw * dh * 3 / 2];
        let mut plain = vec![0x5a; v.len()];
        let mut grid = vec![0xa5; w * h / 2];
        prepare(&frame, (w, h), &mut v, (dw, dh), Some(&mut grid)).unwrap();
        prepare(&frame, (w, h), &mut plain, (dw, dh), None).unwrap();
        assert!(v == plain && grid.iter().all(|&p| p <= 1));
        assert!(grid[..w].iter().all(|&p| p == 0));
        stdout.write_all(&v).unwrap();
        stdout.write_all(&grid).unwrap();
        assert!(prepare(&frame[1..], (w, h), &mut v, (dw, dh), None).is_err());
        assert!(prepare(&frame, (w, h), &mut v[1..], (dw, dh), None).is_err());
        assert!(prepare(&frame, (w, h), &mut v, (dw, dh), Some(&mut grid[1..])).is_err());
        assert!(prepare(&frame, (w + 1, h), &mut v, (dw, dh), None).is_err());
    }
    let mut d = Decode {
        head: Head::Raw,
        source: (32, 32),
        input: (32, 32),
        confidence: 0.5,
        iou: 0.5,
        iomin: 0.0,
    };
    assert!(d.run(&[], 0).is_err());
    assert!(d.run(&[0.; 105], 20).is_err());
    assert!(d.run(&[0.; 100], 20).is_err());
    for n in [21, 85] {
        let mut raw = vec![1.; n * 5];
        raw[4 * n..].fill(0.);
        raw[4 * n] = f32::INFINITY;
        raw[4 * n + 1] = f32::NAN;
        raw[4 * n + 2] = 2.;
        raw[2] = f32::NAN;
        assert_eq!(d.run(&raw, n).unwrap().1, 0);
        raw[5 * n - 1] = 16.;
        assert_eq!(d.run(&raw, n).unwrap().1, 1);
    }
    d.head = Head::Normalized;
    let valid = [0.5, 0.5, 0.25, 0.5, 0.75];
    assert_eq!(d.run(&valid, 1).unwrap().1, 1);
    d.confidence = f32::NAN;
    assert!(d.run(&valid, 1).is_err());
    assert_eq!(
        b08::decode_normdec_zero_alloc(&valid, 2, 32, 32, 32, 32, 0.5, 0.5, 0.).1,
        0
    );
}
