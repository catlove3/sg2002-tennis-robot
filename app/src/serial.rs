use crate::linux;
use std::fs::File;
use std::io::{self, Read, Write};
use std::mem::MaybeUninit;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};

pub struct SerialPort {
    file: File,
}

impl SerialPort {
    pub fn open<P: AsRef<Path>>(path: P, baudrate: i32, nonblocking: bool) -> io::Result<Self> {
        let mut flags = linux::O_NOCTTY;
        if nonblocking {
            flags |= linux::O_NONBLOCK;
        }
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(flags)
            .open(path)?;
        configure(file.as_raw_fd(), baudrate)?;
        Ok(Self { file })
    }

    pub fn write_all_drain(&self, data: &[u8]) -> io::Result<()> {
        (&self.file).write_all(data)?;
        let ret = unsafe { linux::tcdrain(self.file.as_raw_fd()) };
        if ret < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    pub fn read_byte(&self, timeout: Duration) -> io::Result<Option<u8>> {
        let deadline = Instant::now() + timeout;
        let mut byte = [0u8; 1];
        loop {
            match (&self.file).read(&mut byte) {
                Ok(1) => return Ok(Some(byte[0])),
                Ok(_) => {}
                Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
                Err(err) if err.kind() == io::ErrorKind::WouldBlock => {}
                Err(err) => return Err(err),
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Ok(None);
            }
            thread::sleep(remaining.min(Duration::from_millis(1)));
            if Instant::now() >= deadline {
                return Ok(None);
            }
        }
    }

    pub fn flush(&self) {
        unsafe {
            linux::tcflush(self.file.as_raw_fd(), linux::TCIOFLUSH);
        }
    }

    /// The Starry tty may not implement TCFLSH. VMIN/VTIME are both zero,
    /// so also drain a bounded amount of already buffered input ourselves.
    pub fn discard_input(&self) -> io::Result<()> {
        let mut buf = [0; 64];
        for _ in 0..8 {
            match (&self.file).read(&mut buf) {
                Ok(0) => return Ok(()),
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return Ok(()),
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
        Err(io::Error::other("UART receive buffer did not become idle"))
    }
}

fn configure(fd: i32, baudrate: i32) -> io::Result<()> {
    // Some libc/kernel pairs only fill the leading fields of this C struct.
    let mut termios = MaybeUninit::<linux::Termios>::zeroed();
    let ret = unsafe { linux::tcgetattr(fd, termios.as_mut_ptr()) };
    if ret < 0 {
        return Err(io::Error::last_os_error());
    }
    let mut tty = unsafe { termios.assume_init() };

    let speed = baud_to_speed(baudrate);
    if unsafe { linux::cfsetispeed(&mut tty, speed) } < 0 {
        return Err(io::Error::last_os_error());
    }
    if unsafe { linux::cfsetospeed(&mut tty, speed) } < 0 {
        return Err(io::Error::last_os_error());
    }

    tty.c_cflag &= !linux::PARENB;
    tty.c_cflag &= !linux::PARODD;
    tty.c_cflag &= !linux::CSTOPB;
    tty.c_cflag &= !linux::CSIZE;
    tty.c_cflag |= linux::CS8;
    tty.c_cflag &= !linux::CRTSCTS;
    tty.c_cflag |= linux::CLOCAL | linux::CREAD;

    tty.c_iflag &= !(linux::IXON
        | linux::IXOFF
        | linux::IXANY
        | linux::IGNBRK
        | linux::BRKINT
        | linux::PARMRK
        | linux::ISTRIP
        | linux::INLCR
        | linux::IGNCR
        | linux::ICRNL);
    tty.c_oflag &= !linux::OPOST;
    tty.c_lflag = 0;
    tty.c_cc[6] = 0;
    tty.c_cc[5] = 0;

    unsafe {
        linux::tcflush(fd, linux::TCIOFLUSH);
    }
    if unsafe { linux::tcsetattr(fd, linux::TCSANOW, &tty) } < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

fn baud_to_speed(baudrate: i32) -> linux::speed_t {
    match baudrate {
        9600 => linux::B9600,
        57600 => linux::B57600,
        230400 => linux::B230400,
        _ => linux::B115200,
    }
}
