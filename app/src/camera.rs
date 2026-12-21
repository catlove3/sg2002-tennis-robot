use crate::linux;
use std::fs::File;
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;

const CVI_CAMERA_IOCTL_INIT: u64 = 1;
const CVI_CAMERA_IOCTL_GET_INFO: u64 = 2;
// cmd 4: kernel returns a raw YUV422 planar (I422) frame instead of MJPEG.
// StarryOS' ioctl 3 returns JPEG. Ioctl 4 copies the decoded JPU planes.
const CVI_CAMERA_IOCTL_GET_YUV_FRAME: u64 = 4;
// This ABI has no buffer-length argument. The pinned BSP uses a 1 MiB DMA
// pool (sg200x-bsp/src/jpu/regs.rs, JPU_DRAM_PHYSICAL_SIZE). Reserve the
// whole upper bound even if the UVC stream renegotiates after a reconnect.
const MAX_JPU_BYTES: usize = 1 << 20;
// I422 (YUV422 planar) frame layout: full-size Y plane + U and V planes each
// subsampled horizontally (w/2 × h), i.e. `width * height * 2` bytes.
// The concrete size is derived in `get_frame` from the resolution the kernel
// actually negotiated (reported by GET_INFO) instead of a hardcoded 640×480, so
// cameras without a 640×480 mode (e.g. b349:b182 → 640×360) also work while a
// 640×480 camera is unaffected.
const YUV_BYTES_PER_PIXEL: usize = 2;
const JPEG_MARKER_START: [u8; 2] = [0xFF, 0xD8];
const JPEG_MARKER_END: [u8; 2] = [0xFF, 0xD9];

#[repr(C, packed)]
#[derive(Clone, Copy, Default)]
struct RawCameraInfo {
    width: u16,
    height: u16,
    format: u8,
    connected: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct CameraInfo {
    pub width: u16,
    pub height: u16,
    pub format: u8,
    pub connected: bool,
}

impl RawCameraInfo {
    fn unpack(&self) -> CameraInfo {
        let width = unsafe { std::ptr::addr_of!(self.width).read_unaligned() };
        let height = unsafe { std::ptr::addr_of!(self.height).read_unaligned() };
        CameraInfo {
            width,
            height,
            format: self.format,
            connected: self.connected != 0,
        }
    }
}

/// 帧的平面格式。本分支的取帧路径固定返回 YUV422 planar,即 `I422`;
/// `I420` 仅用于让 `bucket` 的策略代码能表达两种布局。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlanarFormat {
    /// YUV420 planar: 640×480×1.5 = 460800 字节。
    I420,
    /// YUV422 planar: 640×480×2 = 614400 字节。
    I422,
}

#[derive(Debug, Default)]
pub struct CameraFrame {
    /// Raw YUV422 planar (I422) pixels: Y plane, then U plane, then V plane.
    pub pixels: Vec<u8>,
    pub width: u16,
    pub height: u16,
}

pub struct UsbCamera {
    file: File,
    info: CameraInfo,
}

impl UsbCamera {
    pub fn open<P: AsRef<Path>>(path: P) -> io::Result<Self> {
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(linux::O_NOCTTY)
            .open(path.as_ref())?;

        ioctl_no_arg(file.as_raw_fd(), CVI_CAMERA_IOCTL_INIT)?;

        let mut raw = RawCameraInfo::default();
        ioctl_ptr(
            file.as_raw_fd(),
            CVI_CAMERA_IOCTL_GET_INFO,
            &mut raw as *mut RawCameraInfo,
        )?;
        let info = raw.unpack();
        if !info.connected {
            return Err(io::Error::new(
                io::ErrorKind::NotConnected,
                "camera reports disconnected",
            ));
        }
        if info.format != 1 {
            eprintln!(
                "[camera] warning: camera format {} is not MJPEG(1)",
                info.format
            );
        }
        packed_i422_len(info)?;
        Ok(Self { file, info })
    }

    pub fn info(&self) -> CameraInfo {
        self.info
    }

    pub fn get_frame(&mut self) -> io::Result<CameraFrame> {
        // Size the buffer from the negotiated resolution reported at open time.
        // The kernel decodes MJPEG to I422 (`width * height * 2` bytes) at that
        // resolution, so a 640×480 camera keeps the old 614400-byte path while a
        // 640×360 camera (no 640×480 mode) gets a correctly-sized 460800-byte frame.
        let mut frame = CameraFrame::default();
        self.get_frame_into(&mut frame)?;
        Ok(frame)
    }

    /// Reuse the allocation across frames. A caller must not consume a frame
    /// after an error, even if its pixels still contain a previous image.
    pub fn get_frame_into(&mut self, frame: &mut CameraFrame) -> io::Result<()> {
        let expected = packed_i422_len(self.info)?;
        frame.width = 0;
        frame.height = 0;
        if frame.pixels.capacity() < MAX_JPU_BYTES {
            frame.pixels = Vec::with_capacity(MAX_JPU_BYTES);
        }
        frame.pixels.resize(expected, 0);
        // SAFETY: the buffer has MAX_JPU_BYTES of writable capacity, including
        // the spare tail. No slice of that tail is created or exposed.
        let ret = unsafe {
            linux::ioctl(
                self.file.as_raw_fd(),
                CVI_CAMERA_IOCTL_GET_YUV_FRAME as _,
                frame.pixels.as_mut_ptr(),
            )
        };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        check_frame_len(ret as usize, expected)?;
        frame.width = self.info.width;
        frame.height = self.info.height;
        Ok(())
    }
}

fn packed_i422_len(info: CameraInfo) -> io::Result<usize> {
    let (w, h) = (usize::from(info.width), usize::from(info.height));
    // In the pinned BSP, JPU I422 strides are aligned to 16 columns and 8
    // rows. Reject layouts with implicit padding instead of shifting U and V.
    if w == 0
        || h == 0
        || w % 16 != 0
        || h % 8 != 0
        || w * h > MAX_JPU_BYTES / YUV_BYTES_PER_PIXEL
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!(
                "unsupported MJPEG/I422 geometry: {w}x{h} format {}",
                info.format
            ),
        ));
    }
    Ok(w * h * YUV_BYTES_PER_PIXEL)
}

fn check_frame_len(actual: usize, expected: usize) -> io::Result<()> {
    if actual == 0 || actual >= expected {
        Ok(())
    } else {
        Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("JPU returned {actual} bytes, expected {expected} for packed I422"),
        ))
    }
}

fn ioctl_no_arg(fd: i32, request: u64) -> io::Result<()> {
    let ret = unsafe { linux::ioctl(fd, request as _, 0usize) };
    if ret < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

fn ioctl_ptr<T>(fd: i32, request: u64, ptr: *mut T) -> io::Result<()> {
    let ret = unsafe { linux::ioctl(fd, request as _, ptr) };
    if ret < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

pub fn is_valid_jpeg(data: &[u8]) -> bool {
    data.len() >= 4 && data.starts_with(&JPEG_MARKER_START) && data.ends_with(&JPEG_MARKER_END)
}

#[cfg(test)]
mod tests {
    use super::{check_frame_len, is_valid_jpeg, packed_i422_len, CameraInfo};

    #[test]
    fn only_consume_full_packed_frames() {
        let mut info = CameraInfo {
            width: 640,
            height: 480,
            format: 1,
            connected: true,
        };
        assert_eq!(packed_i422_len(info).unwrap(), 614400);
        info.height = 360;
        assert_eq!(packed_i422_len(info).unwrap(), 460800);
        info.width = 638;
        assert!(packed_i422_len(info).is_err());
        info.width = 1920;
        assert!(packed_i422_len(info).is_err());
        assert!(check_frame_len(0, 614400).is_ok());
        assert!(check_frame_len(460800, 614400).is_err());
        assert!(check_frame_len(614401, 614400).is_ok());
        assert!(check_frame_len(614400, 614400).is_ok());
    }

    #[test]
    fn checks_jpeg_markers() {
        assert!(is_valid_jpeg(&[0xFF, 0xD8, 1, 2, 0xFF, 0xD9]));
        assert!(!is_valid_jpeg(&[0x00, 0xD8, 1, 2, 0xFF, 0xD9]));
        assert!(!is_valid_jpeg(&[0xFF, 0xD8, 1]));
    }
}
