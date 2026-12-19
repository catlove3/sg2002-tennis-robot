/// B08's red mask has one sample for each pair of adjacent I422 pixels.
pub(crate) fn red_components(
    mask: &[u8],
    w: i32,
    h: i32,
    min_area: i32,
    regions: &mut Vec<BucketResult>,
) -> Option<BucketResult> {
    regions.clear();
    if !valid_shape(w, h, PlanarFormat::I422) {
        return None;
    }
    let layout = ChromaLayout::for_format(PlanarFormat::I422, w, h);
    if mask.len() != layout.sample_count() {
        return None;
    }
    let fullres = |b: BucketBox| BucketResult {
        area_ratio: b.area as f32 / mask.len() as f32,
        x: b.x * 2,
        y: b.y,
        w: b.w * 2,
        h: b.h,
        cx: b.x * 2 + b.w,
        cy: b.y + b.h / 2,
    };
    components::visit_components(
        layout.cw as usize,
        layout.ch as usize,
        layout.min_area_chroma(min_area),
        |x, y| mask[y * layout.cw as usize + x] != 0,
        |b| regions.push(fullres(b)),
    )
    .map(fullres)
}

/// Reuse the same B08 red-only path used during inspection on scaled inputs.
/// Neither colour conversion to I420 nor the tennis network is needed on return.
pub(crate) fn scan_red(i422: &[u8], grid: &mut [u8], w: i32, h: i32) -> std::io::Result<()> {
    if w != 640 || !matches!(h, 360 | 480) {
        return Err(std::io::Error::other("red frame size"));
    }
    let n = (w * h) as usize;
    if i422.len() != 2 * n || grid.len() != n / 2 {
        return Err(std::io::Error::other("red frame length"));
    }
    let (y, uv) = i422.split_at(n);
    let (u, v) = uv.split_at(n / 2);
    // SAFETY: tight Y, U, V slices cover N, N/2, N/2 bytes. Output is a
    // disjoint N/2 byte grid. A null I420 destination selects mask-only.
    unsafe {
        crate::b08::fused_i422_to_i420_and_redgrid_rvv(
            y.as_ptr(),
            u.as_ptr(),
            v.as_ptr(),
            w as usize,
            h as usize,
            std::ptr::null_mut(),
            grid.as_mut_ptr(),
        );
    }
    Ok(())
}
