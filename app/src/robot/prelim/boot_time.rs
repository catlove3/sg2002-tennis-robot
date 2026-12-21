//! Read-only boot observations on the paired R09 image. The sync daemon
//! writes its PID once, after R09_MANUAL, independently of the login shell.
use std::{fs, io, os::unix::fs::MetadataExt};

fn nanos(id: libc::clockid_t) -> io::Result<i128> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: ts is writable for the duration of clock_gettime.
    if unsafe { libc::clock_gettime(id, &mut ts) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(ts.tv_sec as i128 * 1_000_000_000 + ts.tv_nsec as i128)
}

// StarryOS wall_time = monotonic_time + a fixed RTC offset, possibly zero.
// Bracket the realtime sample and carry both bounds through the conversion.
fn bounds(mtime: i128, t0: i128, wall: i128, t1: i128) -> Option<(i128, i128)> {
    let lo = mtime - wall + t0;
    let hi = mtime - wall + t1;
    (mtime > 0 && lo > 0 && lo <= hi && hi <= t1 && t1 - t0 <= 5_000_000)
        .then_some((lo / 1000, (hi + 999) / 1000))
}

fn report_inner() -> io::Result<()> {
    let mounts = fs::read_to_string("/proc/mounts")?;
    if !mounts
        .lines()
        .any(|l| l.split_whitespace().skip(1).take(2).eq(["/run", "tmpfs"]))
    {
        return Err(io::Error::other("/run is not tmpfs"));
    }
    let pid: u32 = fs::read_to_string("/run/sync-daemon.pid")?
        .trim()
        .parse()
        .map_err(|_| io::Error::other("invalid daemon PID"))?;
    let cmd = fs::read(format!("/proc/{pid}/cmdline"))?;
    if !cmd
        .split(|&b| b == 0)
        .any(|s| s == b"/usr/bin/sync-daemon.sh")
    {
        return Err(io::Error::other("daemon mismatch"));
    }
    let mut best = (0, 0, i128::MAX);
    for _ in 0..5 {
        let t0 = nanos(libc::CLOCK_MONOTONIC)?;
        let wall = nanos(libc::CLOCK_REALTIME)?;
        let t1 = nanos(libc::CLOCK_MONOTONIC)?;
        if t1 >= t0 && t1 - t0 < best.2 - best.0 {
            best = (t0, wall, t1);
        }
    }
    let (t0, wall, t1) = best;
    if t1 - t0 > 5_000_000 {
        return Err(io::Error::other("clock sampling gap"));
    }
    println!(
        "R09_CLOCK uptime_us={} span_ns={} pid={pid}",
        t1 / 1000,
        t1 - t0
    );
    for (phase, path) in [
        ("udev_begin", "/run/udev/data/c226:0"),
        ("udev_end", "/run/udev/data/c13:71"),
        ("sync_pid", "/run/sync-daemon.pid"),
        ("pre_prompt", "/run/p2-pre-prompt"),
    ] {
        let Ok(m) = fs::symlink_metadata(path) else {
            continue;
        };
        if !m.is_file() {
            continue;
        }
        let stamp = m.mtime() as i128 * 1_000_000_000 + m.mtime_nsec() as i128;
        if let Some((lo, hi)) = bounds(stamp, t0, wall, t1) {
            println!("R09_BOOT phase={phase} lo_us={lo} hi_us={hi}");
        }
    }
    Ok(())
}

fn kernel_times(line: &str) -> Option<[u64; 9]> {
    let mut parts = line.split_ascii_whitespace();
    if parts.next()? != "v1" {
        return None;
    }
    let mut us = [0; 9];
    let phases = [
        "entry", "probe", "drivers", "fs", "net", "init", "prompt", "hook", "wifi",
    ];
    for (slot, key) in us.iter_mut().zip(phases) {
        let (k, v) = parts.next()?.split_once('=')?;
        if k != key {
            return None;
        }
        *slot = v.parse().ok()?;
    }
    if parts.next().is_some()
        || us[0] == 0
        || !us[..6].windows(2).all(|p| p[0] <= p[1])
        || us[6..].iter().any(|&v| v != 0 && v < us[5])
        || (us[8] != 0 && us[8] < us[7])
    {
        return None;
    }
    Some(us)
}

pub(super) fn report() {
    if let Ok(line) = fs::read_to_string("/proc/p2_boot_us") {
        if let Some(us) = kernel_times(&line) {
            println!("R09_STAGES {}", line.trim());
            if us[6] != 0 {
                println!("R09_SHELL kernel_us={} counter_us={}", us[6] - us[0], us[6]);
            }
        }
    }
    if let Err(e) = report_inner() {
        println!("R09_CLOCK unavailable={e}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn no_invented_prompt_or_network_times() {
        let line = "v1 entry=3 probe=5 drivers=7 fs=8 net=9 init=10 prompt=17 hook=14 wifi=0\n";
        assert_eq!(kernel_times(line), Some([3, 5, 7, 8, 9, 10, 17, 14, 0]));
        assert!(kernel_times(&line.replace("prompt=17", "prompt=0")).is_some());
        assert!(kernel_times(&line.replace("prompt=17", "prompt=6")).is_none());
        assert!(kernel_times(&line.replace("probe=5", "probe=8")).is_none());
        assert!(kernel_times(&line.replace("wifi=0", "wifi=11")).is_none());
        assert!(kernel_times(&line.replace("wifi=0", "other=15")).is_none());
        assert!(kernel_times(&(line.to_owned() + "bad")).is_none());
    }
    #[test]
    fn bound_sampling_error_with_or_without_rtc() {
        for offset in [0_i128, 1_797_594_000_000_000_000] {
            assert_eq!(
                bounds(
                    offset + 1_882_111_500,
                    8_000_000_000,
                    offset + 8_000_001_000,
                    8_000_003_000
                ),
                Some((1_882_110, 1_882_114))
            );
        }
    }
    #[test]
    fn reject_unset_future_stale_and_preempted_samples() {
        assert_eq!(bounds(0, 50, 50, 51), None);
        assert_eq!(bounds(52, 50, 50, 51), None);
        assert_eq!(bounds(10, 50, 150, 51), None);
        assert_eq!(bounds(5, 50, 50, 5_000_051), None);
        assert_eq!(bounds(20, 51, 50, 50), None);
    }
}
