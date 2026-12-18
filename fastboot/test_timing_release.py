"""Recheck the recorded, paired boots without a card, a Wi-Fi link or a serial cable."""

from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean
import sys

HERE = Path(__file__).resolve().parent
DATA = HERE / "release/timing"
WORK = HERE.parent / "work"
sys.path.insert(0, str(WORK / "prelim"))
from boot_times import parse  # noqa: E402


def read(name):
    return json.loads((DATA / name).read_text())


def test_timing_artifacts():
    install = read("install.json")
    staged = read("staged.json")
    timing = install["timing_install"]
    app = (WORK / "finals/release/timing/prelim").read_bytes()
    assert sha256(app).hexdigest() == timing["app_sha256"] == staged["app"]
    assert app[-16:-8] == b"AKARSR09" and int.from_bytes(app[-8:], "big") == timing["app_revision"]
    kernel = (DATA / "starryos.uimg").read_bytes()
    assert sha256(kernel).hexdigest() == timing["kernel_readback_sha256"] == staged["board_fit"]
    assert staged["new_root"] == timing["root_readback_sha256"]
    assert staged["original_root"] == timing["root_backup_sha256"]
    assert all(abs(row["internal_us"] - row["console_us"]) < 1000 for row in staged["qemu"])
    fip = read("bootdelay.json")
    change = install["countdown_install"]
    assert change["backup_sha256"] == fip["original"]
    assert change["readback_sha256"] == fip["candidate"]
    assert len(fip["changed_offsets"]) == 1 and fip["inverse_byte_exact"] and fip["fsbl_roundtrip"]
    assert fip["before"] == "bootdelay=1" and fip["after"] == "bootdelay=0"


def test_separate_boots_in_standby():
    install = read("install.json")
    app = install["timing_install"]
    report = install["measurement"]
    samples = [read(name) for name in [report["before"], *report["after"]]]
    counters = []
    previous = None
    for row in samples:
        assert row["mode"] == "manual" and row["count"] == app["trial_count"]
        assert row["unchanged_state"] and not row["motion_requested"]
        assert row["app_sha256"] == app["app_sha256"] and row["revision"] == app["app_revision"]
        parsed = parse("\n".join(row["raw"]))
        assert all(row[key] == value for key, value in parsed.items())
        # Repeating P in a single boot changes uptime, but not its stage timestamps.
        times = parsed["counter_us"]
        assert times not in counters and min(times.values()) > 0
        now = datetime.fromisoformat(row["date"])
        if previous is not None:
            assert (now - previous).total_seconds() > parsed["uptime_us"] / 1e6
        previous = now
        counters.append(times)
    before, *after = counters
    assert len(after) >= 2
    assert mean(t["hook"] for t in after) == report["mean_hook_us"]
    assert before["hook"] - report["mean_hook_us"] == report["mean_hook_saved_us"]
    assert max(t["hook"] for t in after) == report["max_hook_us"] < 5_000_000
    assert max(t["prompt"] - t["entry"] for t in after) == report["max_kernel_prompt_us"]
    assert all(t["prompt"] < 5_000_000 < t["wifi"] for t in after)
    assert report["physical_power_to_hook_us"] is None
