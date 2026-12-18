"""Check the virtual USB port, the boot mode gate and archived timings offline."""

from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DATA = HERE / "release/camera"
sys.path.insert(0, str(ROOT / "work/finals"))
sys.path.insert(0, str(ROOT / "work/prelim"))
from boot_times import parse  # noqa: E402
from camera_times import sample  # noqa: E402


def test_camera_install():
    receipt = json.loads((DATA / "install.json").read_text())
    prior = json.loads((DATA / receipt["prior_install"]).read_text())
    assert receipt["confirmed_backup_sha256"] == prior["timing_install"]["kernel_readback_sha256"]
    assert receipt["unchanged_fip_sha256"] == prior["countdown_install"]["readback_sha256"]
    assert receipt["verified_byte_for_byte"] and receipt["safe_eject"]
    assert not receipt["root_partition_written"] and not receipt["mode_change_requested"]
    assert not receipt["motion_requested"]
    assert sha256((HERE / receipt["tool"]).read_bytes()).hexdigest() == receipt["tool_sha256"]
    image = (DATA / receipt["changed_file"]).read_bytes()
    smoke = json.loads((DATA / "smoke.json").read_text())
    assert len(image) == receipt["readback_bytes"]
    assert sha256(image).hexdigest() == receipt["readback_sha256"] == smoke["board_fit"]
    assert smoke["app"] == prior["timing_install"]["app_sha256"]


def test_stationary_observations():
    receipt = json.loads((DATA / "install.json").read_text())
    prior = json.loads((DATA / receipt["prior_install"]).read_text())["timing_install"]
    boots = []
    observed = []
    for name in [receipt["baseline"], *receipt["after"]]:
        path = DATA / name
        row = json.loads(path.read_text())
        boot = row["boot"]
        assert not row["motion_requested"] and not boot["motion_requested"]
        assert boot["mode"] == "manual" and boot["unchanged_state"]
        assert boot["count"] == prior["trial_count"] and boot["revision"] == prior["app_revision"]
        assert boot["app_sha256"] == prior["app_sha256"]
        timing = parse("\n".join(boot["raw"]))
        assert all(boot[k] == v for k, v in timing.items())
        assert boot["counter_us"] not in boots
        boots.append(boot["counter_us"])
        assert len(row["observations"]) == 2
        observed.append(row["observations"][0]["camera_us"])
        for run in row["observations"]:
            assert (run["model"], run["width"], run["height"]) == (7, 640, 360)
            frames = run["frame_times_us"]
            assert len(frames) == run["frames"] == 16
            assert min(run["camera_us"], run["model_us"]) > 0
            assert max(run["camera_us"], run["model_us"]) <= frames[0][0]
            assert all(a <= b for a, b in frames)
            assert all(a[1] < b[0] for a, b in zip(frames, frames[1:]))
            assert frames[0] == [run["first_frame_us"], run["first_result_us"]]
            assert frames[1][1] == run["second_result_us"]
    assert len(boots) >= 2
    assert max(b["hook"] for b in boots[1:]) == receipt["max_standby_us"] < 5_000_000
    assert min(b["hook"] for b in boots) > 0
    mean = sum(observed[1:]) / (len(observed) - 1)
    assert mean == receipt["mean_first_camera_us"]
    assert observed[0] - mean == receipt["saved_first_camera_us"] > 0
    assert receipt["race_first_motion_us"] is None


def additions():
    return "\n".join(
        line[1:]
        for line in (HERE / "camera-kernel.patch").read_text().splitlines()
        if line.startswith("+") and not line.startswith("+++")
    )


PORT = r"""
use std::time::Duration;
use std::cell::Cell;
thread_local! {
    static NOW: Cell<u64> = const { Cell::new(0) };
    static PORT: Cell<fn(u64)->u32> = Cell::new(|_| 0);
}
fn monotonic_time() -> Duration { Duration::from_millis(NOW.get()) }
mod usb {
    #[derive(Debug, PartialEq)]
    pub enum UsbError { Timeout }
    pub type UsbResult<T> = Result<T, UsbError>;
}
mod dwc2 {
    pub unsafe fn dwc2_hprt0_read() -> u32 { super::PORT.get()(super::NOW.get()) }
    pub fn hprt_connsts(port: u32) -> bool { port & 1 != 0 }
    pub fn clear_port_connect_detect() {}
}
mod ax_task {
    pub fn sleep(d: std::time::Duration) {
        super::NOW.set(super::NOW.get() + d.as_millis() as u64);
        assert!(super::NOW.get() <= 2110, "missing timeout");
    }
}

fn scenario(port: fn(u64) -> u32, success: bool, elapsed: u64) {
    NOW.set(0);
    PORT.set(port);
    assert_eq!(wait_for_root().is_ok(), success);
    assert_eq!(NOW.get(), elapsed);
}

fn main() {
    scenario(|_| 1, true, 100);
    scenario(|t| if t < 470 {0} else {1}, true, 570);
    scenario(|t| if t == 90 {3} else {1}, true, 190);
    scenario(|t| if t == 90 {0} else {1}, true, 200);
    scenario(|t| if t < 1990 {0} else {1}, true, 2090);
    scenario(|_| 0, false, 2000);
    scenario(|_| 3, false, 2100);
    NOW.set(0);
    delay_ms(60);
    delay_ms(80);
    assert_eq!(NOW.get(), 140);
}
"""


def test_real_attach_loop(tmp_path):
    added = additions()
    driver = added[added.index("const POWER_BUDGET:") : added.index("    self.power_time = Some")].strip()
    src = tmp_path / "port.rs"
    src.write_text(PORT + driver)
    out = tmp_path / "test-port"
    subprocess.run(["rustc", "+stable", "--edition=2024", "-Dwarnings", src, "-o", out], check=True)
    subprocess.run([out], check=True, timeout=5)


@pytest.mark.parametrize("mode", [b"manual", b"auto", b"auto\n", b"auto\0", b"", b"automatic", None])
def test_only_auto_primes_camera(tmp_path, mode):
    source = additions()
    start = source.index("if [ -c /dev/cvi-usb-camera0")
    branch = source[start : source.index("        fi", start) + len("        fi")]
    if mode is not None:
        (tmp_path / "mode").write_bytes(mode)
    branch = branch.replace("/root/phase2-inbox/race.mode", "mode")
    branch = branch.replace("[ -c /dev/cvi-usb-camera0 ]", "[ -c /dev/null ]")
    branch = branch.replace("/dev/cvi-tpu0", "/dev/null").replace("> /dev/cvi-usb-camera0", "> observed")
    assert "cvi-usb-camera" not in branch
    subprocess.run(["/bin/sh", "-c", branch + "\nwait"], cwd=tmp_path, check=True, timeout=3)
    out = tmp_path / "observed"
    if mode == b"auto":
        assert out.read_bytes() == b"p2-warmup\n"
    else:
        assert not out.exists()


def test_stationary_timings():
    text = "exit=0\nINIT model=7 width=640 height=360 camera_us=337000 model_us=591000\n"
    for n in range(16):
        text += f"F {601000 + n * 40000} {633000 + n * 40000}" + " 0" * 22 + " Brake\n"
    text += "R09_LOOK_DONE no_uart\n"
    row = sample(text)
    assert row["camera_us"] == 337000 and row["second_result_us"] == 673000
    for broken in [text.replace("no_uart", ""), text.replace("601000", "580000"), text.replace("F ", "", 1)]:
        with pytest.raises(ValueError):
            sample(broken)
