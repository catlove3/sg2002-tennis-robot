//! Fixed stationary checks. The uploaded application has no executable role.
use super::*;
const BIN: &str = "/usr/bin/vision22";
const EXPECTED: &str = "0e51b7969d0290be7013adc76d1e84d2c13668d21a23f5dcd3fe6863eebc4129";
const FLAGS: [&str; 5] = ["--serial", "--parallel", "--latest", "--audit", "--region"];
const ROUTE: &str = "/usr/bin/route120";
const ROUTE_HASH: &str = "0f2d93d1a9c09cf29701d1ce666abdc7d9331d518c84cdad0c1376ce98d78583";
const REPORT_HASH: &str = "09f966dafc625d4bac6b26ee1acca067656dda0d804b443b5a1dfe5adcd067bc";

pub fn routes() -> Result<String> {
    need(
        sha_file(ROUTE)? == ROUTE_HASH,
        "unexpected route executable",
    )?;
    let (exit, out) = bounded(Command::new(ROUTE))?;
    need(
        exit == 0 && slots::hex(ring::digest::digest(&SHA256, &out).as_ref()) == REPORT_HASH,
        "route check failed",
    )?;
    Ok(String::from_utf8(out)?)
}

pub fn collect([index, count]: [u8; 2]) -> Result<String> {
    let flag = FLAGS.get(index as usize).ok_or("unsupported observer")?;
    need((2..=32).contains(&count), "frame limit")?;
    need(sha_file(BIN)? == EXPECTED, "observer hash")?;
    let mut cmd = Command::new(BIN);
    cmd.arg(flag).arg(count.to_string());
    let (exit, out) = bounded(cmd)?;
    report(exit, &out)
}
pub(super) fn bounded(mut cmd: Command) -> Result<(i32, Vec<u8>)> {
    let mut child = cmd
        .current_dir("/")
        .env_clear()
        .stdin(Stdio::null())
        .stderr(Stdio::null())
        .stdout(Stdio::piped())
        .spawn()?;
    let pipe = child.stdout.take().ok_or("no observer output")?;
    let reader = match std::thread::Builder::new()
        .stack_size(128 * 1024)
        .spawn(move || {
            let mut out = Vec::new();
            pipe.take(LIMIT as u64).read_to_end(&mut out).map(|_| out)
        }) {
        Ok(t) => t,
        Err(e) => {
            let _ = child.kill();
            let _ = child.wait();
            return Err(e.into());
        }
    };
    let begin = Instant::now();
    let end = loop {
        match child.try_wait() {
            Ok(Some(s)) => break s,
            Ok(None) if begin.elapsed() < Duration::from_secs(30) => {
                std::thread::sleep(Duration::from_millis(25))
            }
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                let _ = reader.join();
                return Err("observer timeout".into());
            }
        }
    };
    let out = reader.join().map_err(|_| "reader failed")??;
    need(out.len() < LIMIT, "observer report overflow")?;
    Ok((end.code().unwrap_or(-1), out))
}
fn report(exit: i32, out: &[u8]) -> Result<String> {
    let mut report = format!("observer_exit={exit}\n");
    for line in std::str::from_utf8(out)?.lines() {
        if matches!(
            line.split_whitespace().next(),
            Some(
                "V18_TIME" | "SHAPE22" | "RUN22" | "C22" | "F22" | "B22" | "R22" | "P22" | "END22"
            )
        ) {
            need(line.is_ascii() && line.len() <= 512, "observer format")?;
            report.push_str(line);
            report.push('\n');
        }
    }
    need(report.len() < LIMIT, "observer output size")?;
    Ok(report)
}
