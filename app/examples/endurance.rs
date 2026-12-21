//! Host endurance check. No camera, TPU, serial ports, or motor commands.
//! cargo run --release --example endurance -- frames 1024
//! cargo run --release --example endurance -- seconds 17100
//! The paced run uses a 25 Hz host clock. CPU times below are host wall times.

use akars::bucket::detect_bucket;
use akars::camera::PlanarFormat;
use akars::detector::{Box2d, Detection};
use akars::image_bridge::yuv422p_to_yuv420p_scaled;
use akars::tracking::{largest, BallTracker};
use std::time::{Duration, Instant};

const PERIOD: Duration = Duration::from_millis(40);
const WINDOW: usize = 1500;

#[derive(Default)]
struct Stats {
    observations: usize,
    misses: usize,
    rejected: usize,
    raw_swaps: usize,
    filtered_swaps: usize,
    no_ball: usize,
    bucket_checks: usize,
    raw_error: f64,
    filtered_error: f64,
    deadlines: usize,
}

fn rss_kib() -> u64 {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines().find_map(|line| {
                line.strip_prefix("VmRSS:")?
                    .split_whitespace()
                    .next()?
                    .parse()
                    .ok()
            })
        })
        .unwrap_or(0)
}

fn detection(cx: f32, cy: f32, size: f32, score: f32) -> Detection {
    Detection {
        bbox: Box2d {
            x: cx,
            y: cy,
            w: size,
            h: size,
        },
        score,
        ..Default::default()
    }
}

fn observe(tracker: &mut BallTracker, i: u64, stamp: Duration, s: &mut Stats) {
    // One trajectory every 400 frames. Phase offsets vary across trajectories.
    let phase = (i % 400) as f32 / 400.0;
    let x = 320.0 + (phase * 12.0).sin() * 104.0;
    let size = 38.0 / (1.0 - 0.855 * phase);
    let noise = (i as f64 * 12.347).sin() as f32 * 5.0;
    let target = detection(x + noise, 240.0, size + noise * 0.4, 0.93);
    let decoy = detection(478.0, 142.0, 235.0, 0.78);
    let invalid = detection(f32::NAN, 100.0, 180.0, 0.88);
    let boxes = [target, decoy, invalid];
    let empty = i % 400 >= 396 || i % 59 == 20;
    let noisy = i % 53 == 23 || i % 53 == 24;
    let candidates = if empty {
        &boxes[..0]
    } else if noisy {
        &boxes[..]
    } else {
        &boxes[..1]
    };
    let sel = largest(candidates, 640, 480);
    let matched = tracker.observe(stamp, 640, 480, candidates);
    if empty {
        assert!(matched.is_none() && sel.is_none());
        s.no_ball += 1;
        return;
    }
    s.observations += 1;
    let raw = sel.unwrap();
    s.raw_swaps += usize::from(raw != 0);
    match matched {
        Some(e) => {
            assert!(e.index < candidates.len() && e.index < 2);
            assert!((0.0..=640.0).contains(&e.cx));
            assert!(e.area > 0.0 && e.area <= 1.0 && e.nis.is_finite() && e.hits > 0);
            assert!(e.range_rate.is_finite() && e.vx_px_s.is_finite());
            let preview = e.approach_area(PERIOD);
            assert!(preview <= e.area * 1.30 && preview >= e.area - 1e-6);
            s.filtered_swaps += usize::from(e.index != 0);
            s.filtered_error += f64::from(e.cx - x).powi(2);
            s.raw_error += f64::from(candidates[raw].bbox.x - x).powi(2);
        }
        None => {
            s.misses += 1;
            if noisy {
                s.rejected += 1;
            }
        }
    }
}

fn video(i: u64, frame: &mut Vec<u8>, tensor: &mut [u8], s: &mut Stats) {
    let (w, h) = match (i / 64) % 4 {
        0 => (640, 480),
        1 => (640, 360),
        2 => (800, 600),
        _ => (1280, 720),
    };
    let y = w * h;
    frame.resize(y * 2, 128);
    frame[..y].fill(105);
    frame[y..].fill(128);
    let blue = !i.is_multiple_of(16);
    let x = (i as usize % (w / 2 - 80)) * 2;
    if blue {
        for row in 60..180 {
            let chroma = row * (w / 2) + x / 2;
            frame[y + chroma..y + chroma + 80].fill(220);
            frame[y + y / 2 + chroma..y + y / 2 + chroma + 80].fill(85);
        }
    }
    // Isolated single-pixel components force repeated row compaction.
    // They never touch the rectangle and never meet the minimum area.
    if i % 48 == 8 || i % 48 == 16 {
        for row in 210..h {
            for col in (row % 2..w / 2).step_by(2) {
                let p = row * (w / 2) + col;
                frame[y + p] = 220;
                frame[y + y / 2 + p] = 85;
            }
        }
    }
    yuv422p_to_yuv420p_scaled(frame, tensor, w as i32, h as i32, 640, 480).unwrap();
    assert_eq!(tensor[240 * 640 + 320], 105);
    if (w, h) == (640, 360) {
        assert_eq!(tensor[59 * 640], 0);
        assert_eq!(tensor[60 * 640], 105);
        assert_eq!(tensor[420 * 640], 0);
        assert_eq!(tensor[640 * 480], 128);
    }
    if i.is_multiple_of(4) {
        let b = detect_bucket(frame, w as i32, h as i32, PlanarFormat::I422, 1000);
        if blue {
            let b = b.expect("missing test rectangle");
            assert_eq!((b.x, b.y, b.w, b.h), (x as i32, 60, 160, 120));
        } else {
            assert!(b.is_none());
        }
        s.bucket_checks += 1;
    }
    std::hint::black_box(tensor);
}

fn main() {
    let args: Vec<_> = std::env::args().collect();
    assert!(
        args.len() == 3 && matches!(args[1].as_str(), "frames" | "seconds"),
        "usage: endurance frames N | seconds N"
    );
    let n: u64 = args[2].parse().expect("positive integer length");
    assert!((1..=10_000_000).contains(&n));
    let paced = args[1] == "seconds";
    let duration = Duration::from_secs(n);
    let mut frame = Vec::with_capacity(1280 * 720 * 2);
    let mut tensor = vec![0; 640 * 480 * 3 / 2];
    let mut costs = Vec::with_capacity(WINDOW);
    let mut tracker = BallTracker::default();
    let mut s = Stats::default();
    println!("elapsed_s,total_frames,rss_kib,window_frames,observed,empty,rejected,rejected_with_decoy,raw_wrong,kf_wrong,raw_rmse_px,kf_rmse_px,bucket_checks,compute_p50_us,compute_p95_us,compute_max_us,overruns");
    let start = Instant::now();
    let mut next = start;
    for i in 0u64.. {
        if paced {
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
        let before = Instant::now();
        let stamp = if paced {
            before - start
        } else {
            Duration::from_millis(i * 40)
        };
        video(i, &mut frame, &mut tensor, &mut s);
        observe(&mut tracker, i, stamp, &mut s);
        costs.push(before.elapsed().as_micros());
        next += PERIOD;
        if paced && Instant::now() > next {
            next = Instant::now() + PERIOD;
            s.deadlines += 1;
        }
        let done = if paced {
            start.elapsed() >= duration
        } else {
            i + 1 >= n
        };
        if costs.len() == WINDOW || done {
            costs.sort_unstable();
            let k = costs.len();
            let pairs = (s.observations - s.misses).max(1) as f64;
            println!(
                "{:.3},{},{},{k},{},{},{},{},{},{},{:.4},{:.4},{},{},{},{},{}",
                start.elapsed().as_secs_f64(),
                i + 1,
                rss_kib(),
                s.observations,
                s.no_ball,
                s.misses,
                s.rejected,
                s.raw_swaps,
                s.filtered_swaps,
                (s.raw_error / pairs).sqrt(),
                (s.filtered_error / pairs).sqrt(),
                s.bucket_checks,
                costs[k / 2],
                costs[k * 95 / 100],
                costs[k - 1],
                s.deadlines
            );
            costs.clear();
            s = Stats::default();
        }
        if done {
            break;
        }
    }
}
