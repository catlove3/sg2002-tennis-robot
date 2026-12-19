//! Compile with rustc --test in the patched BSP's src/jpu directory.
mod regs {
    pub const JPU_DRAM_PHYSICAL_SIZE: usize = 0x10_0000;
    pub const VMEM_PAGE_SIZE: usize = 16 * 1024;
}
mod mem;

#[test]
fn decoder_can_fetch_past_an_aligned_eoi() {
    const CAP: usize = 0x40000;
    mem::init_jpu_memory();
    let stream = mem::jpu_alloc(CAP + 256).unwrap();
    let frame = mem::jpu_alloc(640 * 480 * 2).unwrap();
    let mut src = vec![0xa5; CAP];
    for n in (256..=CAP).step_by(256) {
        for len in [n - 1, n, n + 1].into_iter().filter(|&len| len <= CAP) {
            src[len - 2..len].copy_from_slice(&[0xff, 0xd9]);
            let used = mem::copy_to_phys(stream, &src[..len]);
            let fetch = used.next_multiple_of(256);
            assert_eq!(fetch, (len / 256 + 1) * 256);
            assert!(fetch <= stream.size);
            let dst = mem::phys_slice(stream.addr, fetch);
            assert_eq!(&dst[..len], &src[..len]);
            assert!(dst[len..].iter().all(|&b| b == 0));
        }
    }
    mem::jpu_free(frame);
    mem::jpu_free(stream);
}
