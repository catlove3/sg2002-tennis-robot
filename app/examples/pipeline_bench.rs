//! Synthetic frame benchmark. CPU work only, never a sensor or TPU FPS estimate.
//! Counts bytes requested from the Rust allocator, including reallocations.
//! Compare two binaries on the same host, checking the output digests first.

use akars::bucket::detect_bucket;
use akars::camera::PlanarFormat;
use akars::image_bridge::yuv422p_to_yuv420p_scaled;
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

static REQUESTED: AtomicU64 = AtomicU64::new(0);

struct Counting;
// SAFETY: no allocation is made by the counter. Every operation is
// forwarded with the exact pointer, alignment and size to System.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        REQUESTED.fetch_add(layout.size() as u64, Ordering::Relaxed);
        unsafe { System.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        REQUESTED.fetch_add(layout.size() as u64, Ordering::Relaxed);
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        REQUESTED.fetch_add(size as u64, Ordering::Relaxed);
        unsafe { System.realloc(ptr, layout, size) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

const W: usize = 640;
const H: usize = 480;

fn sample(h: usize, mode: &str) -> Vec<u8> {
    let n = W * h;
    let mut v = vec![128; n * 2];
    for (i, y) in v[..n].iter_mut().enumerate() {
        *y = 90 + ((i * 761 + i / W * 193) % 30) as u8;
    }
    for i in 0..n / 2 {
        let x = i % (W / 2);
        let y = i / (W / 2);
        let blue = match mode {
            "empty" => false,
            "sparse" => (100..185).contains(&x) && (146..287).contains(&y),
            "full" => true,
            "fragmented" => (x + y) % 2 == 0,
            _ => ((i * 31) ^ (i / 7 + 13579)) % 17 < 11,
        };
        if blue {
            v[n + i] = 220;
            v[n + n / 2 + i] = 85;
        }
    }
    v
}

fn measure(tag: &str, count: usize, mut f: impl FnMut() -> u64) {
    let base = f();
    let mut values = Vec::with_capacity(count);
    REQUESTED.store(0, Ordering::Relaxed);
    for _ in 0..count {
        let start = Instant::now();
        let check = black_box(f());
        values.push(start.elapsed().as_nanos());
        assert_eq!(check, base);
    }
    let per_call = REQUESTED.load(Ordering::Relaxed) / count as u64;
    values.sort_unstable();
    println!(
        "{tag},{count},{},{},{per_call},{base:016x}",
        values[count / 2],
        values[count * 95 / 100]
    );
}

fn main() {
    let count = std::env::args()
        .nth(1)
        .map(|n| n.parse().unwrap())
        .unwrap_or(80);
    assert!((1..=100000).contains(&count));
    println!("operation,n,median_ns,p95_ns,alloc_bytes_per_call,signature");
    for h in [480, 360] {
        let input = sample(h, "pattern");
        let mut scratch = vec![0; W * H * 3 / 2];
        let mut tensor = scratch.clone();
        for direct in [false, true] {
            let tag = format!("i422_{h}_{}", if direct { "direct" } else { "staged" });
            measure(&tag, count, || {
                let dest = if direct { &mut tensor } else { &mut scratch };
                yuv422p_to_yuv420p_scaled(
                    black_box(&input),
                    dest,
                    W as i32,
                    h as i32,
                    W as i32,
                    H as i32,
                )
                .unwrap();
                if !direct {
                    tensor.copy_from_slice(black_box(&scratch));
                }
                black_box(&tensor)
                    .iter()
                    .step_by(1021)
                    .fold(1u64, |s, &x| s.wrapping_mul(37) ^ u64::from(x))
            });
        }
    }
    for mode in ["empty", "sparse", "full", "pattern", "fragmented"] {
        let input = sample(H, mode);
        measure(&format!("bucket_{mode}"), count, || {
            let answer = detect_bucket(
                black_box(&input),
                W as i32,
                H as i32,
                PlanarFormat::I422,
                1000,
            );
            answer.map_or(0, |b| {
                [
                    b.cx,
                    b.cy,
                    b.x,
                    b.y,
                    b.w,
                    b.h,
                    b.area_ratio.to_bits() as i32,
                ]
                .iter()
                .fold(1u64, |s, &x| s.wrapping_mul(977) ^ x as u64)
            })
        });
    }
}
