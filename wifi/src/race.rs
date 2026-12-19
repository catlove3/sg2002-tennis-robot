//! Optional autonomous attempt on power-up, then synchronous, paired debug runs.
//! The only persisted counter is a run number, never an instruction to run.
use super::*;
use std::io::{BufRead, BufReader, Seek, SeekFrom};
use std::process::{Child, ExitStatus};

const APP: &str = "/usr/bin/prelim";
const PARAMS: &str = "race.toml";
const COUNT: &str = "race.count";
const MODE: &str = "race.mode";
const TEMP: &str = "race.stage";
const LOG: &str = "/tmp/race.log";
const LEGACY_LOG: &str = "race.log";
const ZERO: &str = "0000000000000000000000000000000000000000000000000000000000000000";

// The AP may acquire its local address after the boot hook has run.
// Retry only the bind, never the boot task or a client request.
pub(super) fn wait_for_ap<T>(
    endpoint: &str,
    mut bind: impl FnMut() -> io::Result<T>,
    mut sleep: impl FnMut(Duration),
) -> io::Result<T> {
    let mut waiting = false;
    loop {
        match bind() {
            Err(e)
                if endpoint == ADDRESS
                    && (e.kind() == io::ErrorKind::AddrNotAvailable
                        || matches!(e.raw_os_error(), Some(6 | 19 | 100 | 101))) =>
            {
                if !waiting {
                    eprintln!("P2_WIFI_WAIT bind {endpoint}: {e}");
                    waiting = true;
                }
                sleep(Duration::from_millis(250));
            }
            result => return result,
        }
    }
}

pub(super) fn persist() -> Result<()> {
    File::open(".")?.sync_all()?;
    // StarryOS 0.1.0 does not provide Linux-style periodic writeback.
    #[cfg(not(test))]
    {
        unsafe extern "C" {
            fn sync();
        }
        unsafe { sync() };
    }
    Ok(())
}
fn commit(name: &str, data: &[u8]) -> Result<()> {
    let mut f = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .mode(0o600)
        .open(TEMP)?;
    f.write_all(data)?;
    f.sync_all()?;
    drop(f);
    need(fs::read(TEMP)? == data, "incomplete staging")?;
    if name == PARAMS {
        let (rc, text) = diagnostic("--check-stage")?;
        need(
            rc == 0 && text.starts_with("R09_CONFIG "),
            "invalid parameters",
        )?;
    }
    fs::rename(TEMP, name)?;
    persist()?;
    need(fs::read(name)? == data, "bad commit")
}

fn count() -> Result<u64> {
    match fs::read_to_string(COUNT) {
        Ok(text) => Ok(text.parse()?),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(0),
        Err(e) => Err(e.into()),
    }
}
fn boot_mode() -> &'static str {
    match fs::read(MODE).as_deref() {
        Ok(b"auto") => "auto",
        _ => "manual",
    }
}
fn debug_mode(body: &[u8], current: u64) -> Result<&'static str> {
    for mode in ["approach", "race"] {
        if body == format!("{mode} {current}").as_bytes() {
            return Ok(mode);
        }
    }
    Err("stale or invalid debug request".into())
}
fn diagnostic(flag: &'static str) -> Result<(i32, String)> {
    let mut cmd = Command::new(APP);
    cmd.arg(flag);
    let (rc, out) = observe::bounded(cmd)?;
    Ok((rc, String::from_utf8(out)?))
}
pub fn request(conn: &mut impl Read, action: u8, key: &str, size: usize) -> Result<String> {
    need(
        match action {
            b'T' => (32..=4096).contains(&size),
            b'D' => (6..=29).contains(&size),
            b'K' => matches!(size, 4 | 6),
            b'J' => size == 4,
            _ => size == 0,
        },
        "size",
    )?;
    if action == b'I' {
        need(key == ZERO, "status key")?;
        return Ok(format!(
            "R09 {} {} {}\n{}",
            sha_file(PARAMS)?,
            count()?,
            boot_mode(),
            fs::read_to_string(PARAMS)?
        ));
    }
    need(key == sha_file(PARAMS)?, "config changed")?;
    let mut buf = vec![0; size];
    conn.read_exact(&mut buf)?;
    match action {
        b'K' => {
            need(matches!(buf.as_slice(), b"manual" | b"auto"), "boot mode")?;
            commit(MODE, &buf)?;
            Ok(format!("boot={}\n", boot_mode()))
        }
        b'T' => {
            need(buf.is_ascii() && !buf.contains(&0), "ASCII only")?;
            commit(PARAMS, &buf)?;
            Ok(format!("updated={}\n", sha_file(PARAMS)?))
        }
        b'O' | b'U' => {
            let (code, text) = diagnostic(if action == b'O' { "--look" } else { "--probe" })?;
            Ok(format!("exit={code}\n{text}"))
        }
        b'D' => {
            // Only the already authenticated, single-threaded maintenance
            // service gets here. Respond only after the controller has stopped.
            let mode = debug_mode(&buf, count()?)?;
            let (code, text) = diagnostic("--check")?;
            need(
                code == 0 && text.starts_with("R09_CONFIG "),
                "invalid setup",
            )?;
            let (id, ok) = execute(mode, false)?;
            Ok(format!("finished={id} ok={}\n", u8::from(ok)))
        }
        b'J' => {
            let off = u32::from_be_bytes(buf.try_into().unwrap()) as u64;
            let mut f = File::open(LOG).or_else(|_| File::open(LEGACY_LOG))?;
            let len = f.metadata()?.len();
            need(off <= len && len <= 2_097_152, "log bounds")?;
            f.seek(SeekFrom::Start(off))?;
            let mut data = format!("{len} {off}\n");
            f.take(32000).read_to_string(&mut data)?;
            Ok(data)
        }
        _ => Err("unknown operation".into()),
    }
}

// The fixed R09 controller writes both streams directly to race.log. Follow
// that file from the waiting parent so a slow console cannot fill a pipe to
// the control loop. Both launch paths inherit the diagnostic switches.
#[derive(Default)]
struct Console {
    servo: bool,
    bucket: bool,
    returning: bool,
    partial: Vec<u8>,
}

impl Console {
    fn from_env() -> Self {
        Self {
            servo: env::var("AKARS_SERVO_LOG").as_deref() == Ok("1"),
            bucket: env::var("AKARS_BUCKET_LOG").as_deref() == Ok("1"),
            ..Self::default()
        }
    }
    fn enabled(&self) -> bool {
        self.servo || self.bucket
    }
    fn line(&mut self, s: &str, out: &mut impl Write) -> io::Result<()> {
        if !self.enabled() || !s.bytes().all(|b| b.is_ascii_graphic() || b == b' ') {
            return Ok(());
        }
        match s.split(' ').next().unwrap_or("") {
            "F" => {
                // Same columns as pit.py. The final action may contain spaces.
                let f: Vec<_> = s.splitn(26, ' ').collect();
                if f.len() != 26 {
                    return Ok(());
                }
                match f[8] {
                    "ball" => self.returning = false,
                    "bin" => self.returning = true,
                    _ => return Ok(()),
                }
                if self.returning && self.bucket {
                    writeln!(
                        out,
                        "[bucket] us={} cx={} area={} err_deg={} rpm={},{} {}",
                        f[1], f[17], f[18], f[24], f[19], f[20], f[25]
                    )?;
                } else if !self.returning && self.servo {
                    writeln!(
                        out,
                        "[servo] us={} n={} x={} area={} pred={} rpm={},{} {}",
                        f[1], f[9], f[10], f[15], f[16], f[19], f[20], f[25]
                    )?;
                }
            }
            "TRIAL" | "INIT" | "CAPTURE_BRAKE" | "CAPTURE_RECOVERED" | "R09_ERROR" | "EXIT" => {
                writeln!(out, "[R09] {s}")?
            }
            "REACH" | "CLOSE" | "LIFT" | "APPROACH_DONE" if self.servo => {
                writeln!(out, "[servo] {s}")?
            }
            "GRIP" if !self.returning && self.servo => writeln!(out, "[servo] {s}")?,
            "GRIP" if self.returning && self.bucket => writeln!(out, "[bucket] {s}")?,
            "OPEN" | "OPEN_READ" | "RELEASE_CYCLE" if self.bucket => writeln!(out, "[bucket] {s}")?,
            _ => (),
        }
        Ok(())
    }
    fn drain(&mut self, src: &mut impl BufRead, out: &mut impl Write) -> io::Result<()> {
        let mut pending = std::mem::take(&mut self.partial);
        while src.read_until(b'\n', &mut pending)? != 0 {
            if pending.len() > 4096 {
                return Err(io::Error::other("oversized diagnostic"));
            }
            if pending.last() == Some(&b'\n') {
                if let Ok(line) = std::str::from_utf8(&pending[..pending.len() - 1]) {
                    self.line(line, out)?;
                }
                pending.clear();
            }
        }
        self.partial = pending;
        Ok(())
    }
    fn wait(&mut self, mut child: Child) -> io::Result<ExitStatus> {
        if !self.enabled() {
            return child.wait();
        }
        let Ok(log) = File::open(LOG) else {
            return child.wait();
        };
        let mut reader = BufReader::new(log.take(2_097_152));
        let mut out = io::stdout();
        loop {
            let done = match child.try_wait() {
                Ok(status) => status,
                Err(_) => return child.wait(),
            };
            // A failed mirror must never end supervision of a live child.
            let failed = self.drain(&mut reader, &mut out).is_err();
            if let Some(status) = done {
                return Ok(status);
            }
            if failed {
                return child.wait();
            }
            std::thread::sleep(Duration::from_millis(40));
        }
    }
}

pub fn boot() -> Result<()> {
    env::set_current_dir(BOX)?;
    if boot_mode() == "manual" {
        println!("R09_MANUAL waiting for paired Wi-Fi");
        return Ok(());
    }
    let (_, ok) = execute("race", true)?;
    need(ok, "boot attempt stopped")
}

fn execute(mode: &str, boot: bool) -> Result<(String, bool)> {
    need(matches!(mode, "race" | "approach"), "invalid run mode")?;
    let key = sha_file(PARAMS)?;
    let next = count()?.checked_add(1).ok_or("counter overflow")?;
    let id = format!("{}-{next:08}", if boot { "boot" } else { "debug" });
    // Auto-boot runs keep ext4 strictly read-only: no temp-file inode churn in
    // block 69 and no sync() stall before launching the mission. Interactive
    // Wi-Fi debug runs still advance race.count for anti-replay protection.
    if !boot {
        commit(COUNT, next.to_string().as_bytes())?;
    }
    let token = format!("{mode} {id} {key}");
    let mut console = Console::from_env();
    if console.enabled() {
        let _ = writeln!(
            io::stdout(),
            "R09_UART servo={} bucket={}",
            console.servo as u8,
            console.bucket as u8
        );
    }
    let mut f = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .mode(0o600)
        .open(LOG)?;
    writeln!(f, "TRIAL {token}")?;
    // No service while running. The executable and arguments are fixed.
    let result = Command::new(APP)
        .arg(if mode == "race" {
            "--once-race"
        } else {
            "--once-approach"
        })
        .env_clear()
        .stdin(Stdio::null())
        .stdout(f.try_clone()?)
        .stderr(f.try_clone()?)
        .spawn()
        .and_then(|child| console.wait(child));
    writeln!(f, "EXIT {result:?}")?;
    if console.enabled() {
        let _ = writeln!(io::stdout(), "[R09] EXIT {result:?}");
    }
    let _ = f.flush();
    Ok((id, result?.success()))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn delayed_interface_retries_only_the_board_listener() {
        let mut sequence = [6, 19, 99, 100, 101].into_iter();
        let mut waits = 0;
        let ok = wait_for_ap(
            ADDRESS,
            || match sequence.next() {
                Some(n) => Err(io::Error::from_raw_os_error(n)),
                None => Ok(123),
            },
            |_| waits += 1,
        );
        assert_eq!((ok.unwrap(), waits), (123, 5));
        for (addr, code) in [(ADDRESS, 98), (ADDRESS, 13), ("127.0.0.1:0", 6)] {
            let err = wait_for_ap::<()>(
                addr,
                || Err(io::Error::from_raw_os_error(code)),
                |_| panic!(),
            );
            assert_eq!(err.unwrap_err().raw_os_error(), Some(code));
        }
    }
    const BALL: &str = "F 51000 87000 1000 2000 30000 500 0 ball 1 320.0 182.0 100 120 0.9 0.10 0.12 -1 0 31 -30 1 0 0 0 Drive(32, 31)";
    const BIN: &str =
        "F 74000 78000 800 0 0 0 1180 bin 0 0 0 0 0 0 0 0 312 0.91 0 0 50 20 180 -1.2 Release";

    #[test]
    fn independent_console_switches_and_split_writes() {
        for (servo, bucket) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut c = Console {
                servo,
                bucket,
                ..Default::default()
            };
            let mut out = Vec::new();
            c.drain(&mut &BALL.as_bytes()[..16], &mut out).unwrap();
            assert!(out.is_empty());
            let tail = format!(
                "{}\nGRIP 1 Held\n{BIN}\nGRIP 2 Held\nOPEN 3\nR09_ERROR test\n",
                &BALL[16..]
            );
            c.drain(&mut tail.as_bytes(), &mut out).unwrap();
            let s = String::from_utf8(out).unwrap();
            assert_eq!(
                s.contains(
                    "[servo] us=51000 n=1 x=320.0 area=0.10 pred=0.12 rpm=31,-30 Drive(32, 31)"
                ),
                servo
            );
            assert_eq!(
                s.contains("[bucket] us=74000 cx=312 area=0.91 err_deg=-1.2 rpm=0,0 Release"),
                bucket
            );
            assert_eq!(s.contains("[servo] GRIP 1"), servo);
            assert_eq!(s.contains("[bucket] GRIP 2"), bucket);
            assert_eq!(s.contains("[bucket] OPEN 3"), bucket);
            assert_eq!(s.contains("[R09] R09_ERROR test"), servo || bucket);
            assert_eq!(s.is_empty(), !servo && !bucket);
        }
    }
    #[test]
    fn ignore_unknown_or_malformed_console_lines() {
        let mut c = Console {
            servo: true,
            bucket: true,
            ..Default::default()
        };
        let mut out = Vec::new();
        c.drain(
            &mut &b"F bad\nSECRET hidden\nINIT \x1b[31m\nOPEN \xff\n"[..],
            &mut out,
        )
        .unwrap();
        assert!(out.is_empty());
    }
    #[test]
    fn only_current_debug_command_is_accepted() {
        assert_eq!(debug_mode(b"race 42", 42).unwrap(), "race");
        assert_eq!(debug_mode(b"approach 42", 42).unwrap(), "approach");
        for command in [
            "race 41",
            "race 43",
            "race 042",
            "race 42\n",
            "shell 42",
            "race ../path",
            "race 42 extra",
        ] {
            assert!(debug_mode(command.as_bytes(), 42).is_err());
        }
    }
    #[test]
    fn no_staged_motion_commands() {
        for op in [b'N', b'X'] {
            assert!(request(&mut io::empty(), op, ZERO, 20).is_err());
        }
        assert_eq!(LOG, "/tmp/race.log");
    }
}
