//! Checked, allocation-free entry points for the B08 CPU/RVV kernels.
//! A raw head and a decoded YOLO head can have identical tensor dimensions.
//! Select the decoder from the model manifest, never from the dimensions alone.

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct FusedBox5 {
    pub x1: f32,
    pub y1: f32,
    pub x2: f32,
    pub y2: f32,
    pub score: f32,
}

unsafe extern "C" {
    /// Single-pass I422 -> I420 planar conversion + optional centered letterbox directly into TPU input buffer.
    pub fn fused_i422_to_i420_letterbox_rvv(
        src_y: *const u8,
        src_u: *const u8,
        src_v: *const u8,
        src_w: usize,
        src_h: usize,
        dst_i420: *mut u8,
        dst_w: usize,
        dst_h: usize,
    );

    /// Fused RVV 0.7.1 sparse score scan + inline letterbox inverse-projection + zero-alloc stack NMS.
    /// Expects standard YOLO `[5, N]` FP32 planar layout `[cx, cy, w, h, score]`.
    pub fn fused_yolo_postprocess_rvv(
        output_5xn: *const f32,
        num_anchors: core::ffi::c_int,
        src_w: core::ffi::c_int,
        src_h: core::ffi::c_int,
        dst_w: core::ffi::c_int,
        dst_h: core::ffi::c_int,
        conf_thr: f32,
        iou_thr: f32,
        out_boxes: *mut FusedBox5,
        max_out: core::ffi::c_int,
    ) -> core::ffi::c_int;

    /// Normalized xywh, with optional containment suppression.
    pub fn fused_yolo_postprocess_normdec_rvv(
        norm_5xn: *const f32,
        num_anchors: core::ffi::c_int,
        src_w: core::ffi::c_int,
        src_h: core::ffi::c_int,
        dst_w: core::ffi::c_int,
        dst_h: core::ffi::c_int,
        conf_thr: f32,
        iou_thr: f32,
        iomin_thr: f32,
        out_boxes: *mut FusedBox5,
        max_out: core::ffi::c_int,
    ) -> core::ffi::c_int;

    /// Legacy per-pixel mask, W * H bytes.
    pub fn fused_yuv422_red_bucket_mask_rvv(
        src_y: *const u8,
        src_u: *const u8,
        src_v: *const u8,
        width: usize,
        height: usize,
        out_mask: *mut u8,
    );

    /// FP32 [l,t,r,b,logit] from the raw-head export.
    pub fn fused_yolo_postprocess_rawhead_rvv(
        raw_5xn: *const f32,
        num_anchors: core::ffi::c_int,
        src_w: core::ffi::c_int,
        src_h: core::ffi::c_int,
        dst_w: core::ffi::c_int,
        dst_h: core::ffi::c_int,
        conf_thr: f32,
        iou_thr: f32,
        iomin_thr: f32,
        out_boxes: *mut FusedBox5,
        max_out: core::ffi::c_int,
    ) -> core::ffi::c_int;

    /// Legacy per-pixel mask, W * H bytes.
    pub fn fused_i422_to_i420_and_redmask_rvv(
        src_y: *const u8,
        src_u: *const u8,
        src_v: *const u8,
        width: usize,
        height: usize,
        dst_i420: *mut u8,
        out_red_mask: *mut u8,
    );
    /// Chroma-grid mask, W/2 * H bytes, one decision per I422 pair.
    pub fn fused_i422_to_i420_and_redgrid_rvv(
        y: *const u8,
        u: *const u8,
        v: *const u8,
        w: usize,
        h: usize,
        dst: *mut u8,
        grid: *mut u8,
    );
}

pub type Boxes = ([FusedBox5; 64], usize);

#[derive(Clone, Copy, Debug)]
pub enum Head {
    Normalized,
    Raw,
}

#[derive(Clone, Copy, Debug)]
pub struct Decode {
    pub head: Head,
    pub source: (u32, u32),
    pub input: (u32, u32),
    pub confidence: f32,
    pub iou: f32,
    pub iomin: f32,
}

impl Decode {
    pub fn run(&self, data: &[f32], n: usize) -> Result<Boxes, &'static str> {
        let (sw, sh) = self.source;
        let (dw, dh) = self.input;
        if n == 0 || n > i32::MAX as usize / 5 || n.checked_mul(5) != Some(data.len()) {
            return Err("wrong size for planar [5,N] output");
        }
        if [sw, sh, dw, dh]
            .iter()
            .any(|&d| d == 0 || d > i32::MAX as u32)
            || (dw | dh) & 1 != 0
            || !(0.0..1.0).contains(&self.confidence)
            || !(0.0..=1.0).contains(&self.iou)
            || !self.iomin.is_finite()
            || self.iomin > 1.0
        {
            return Err("bad frame, canvas or threshold");
        }
        if let Head::Raw = self.head {
            let blocks = u64::from(dw / 32) * u64::from(dh / 32);
            if (dw | dh) % 32 != 0 || (n as u64 != blocks * 21 && n as u64 != blocks * 85) {
                return Err("invalid raw grid for strides 8/16/32 or 4/8/16/32");
            }
        }
        let kernel = match self.head {
            Head::Normalized => fused_yolo_postprocess_normdec_rvv,
            Head::Raw => fused_yolo_postprocess_rawhead_rvv,
        };
        let mut buf = [FusedBox5::default(); 64];
        // SAFETY: the checked slice holds exactly five rows. Output is disjoint
        // and capped at the number of initialized Box5 slots.
        let count = unsafe {
            kernel(
                data.as_ptr(),
                n as i32,
                sw as i32,
                sh as i32,
                dw as i32,
                dh as i32,
                self.confidence,
                self.iou,
                self.iomin,
                buf.as_mut_ptr(),
                buf.len() as i32,
            )
        };
        if !(0..=buf.len() as i32).contains(&count) {
            return Err("bad output count");
        }
        Ok((buf, count as usize))
    }
}

/// Preserve the original API. Invalid input fails closed. Use Decode for errors.
#[allow(clippy::too_many_arguments)]
pub fn decode_normdec_zero_alloc(
    data: &[f32],
    n: usize,
    sw: u32,
    sh: u32,
    dw: u32,
    dh: u32,
    confidence: f32,
    iou: f32,
    iomin: f32,
) -> Boxes {
    Decode {
        head: Head::Normalized,
        source: (sw, sh),
        input: (dw, dh),
        confidence,
        iou,
        iomin,
    }
    .run(data, n)
    .unwrap_or(([FusedBox5::default(); 64], 0))
}

fn pixels((w, h): (usize, usize)) -> Result<usize, &'static str> {
    if w == 0 || h == 0 || (w | h) & 1 != 0 || w.max(h) > i32::MAX as usize {
        return Err("I422/I420 needs positive even frame dimensions");
    }
    w.checked_mul(h)
        .filter(|&n| n <= usize::MAX / 2)
        .ok_or("frame too large")
}

/// Tightly packed I422 to I420. Optional red grid stays in original camera coordinates.
pub fn prepare(
    frame: &[u8],
    source: (usize, usize),
    dst: &mut [u8],
    input: (usize, usize),
    grid: Option<&mut [u8]>,
) -> Result<(), &'static str> {
    let n = pixels(source)?;
    let m = pixels(input)?;
    if frame.len() != 2 * n
        || dst.len() != m + m / 2
        || grid.as_ref().is_some_and(|g| g.len() != n / 2)
    {
        return Err("wrong I422, I420 or red grid length");
    }
    let (y, uv) = frame.split_at(n);
    let (u, v) = uv.split_at(n / 2);
    let (w, h) = source;
    // SAFETY: plane sizes and even dimensions are checked. All writes are to
    // distinct borrowed slices. With scaling the grid-only pass takes a null dst.
    unsafe {
        if let Some(red) = grid {
            let out = if source == input {
                dst.as_mut_ptr()
            } else {
                core::ptr::null_mut()
            };
            fused_i422_to_i420_and_redgrid_rvv(
                y.as_ptr(),
                u.as_ptr(),
                v.as_ptr(),
                w,
                h,
                out,
                red.as_mut_ptr(),
            );
            if source == input {
                return Ok(());
            }
        }
        fused_i422_to_i420_letterbox_rvv(
            y.as_ptr(),
            u.as_ptr(),
            v.as_ptr(),
            w,
            h,
            dst.as_mut_ptr(),
            input.0,
            input.1,
        );
    }
    Ok(())
}
