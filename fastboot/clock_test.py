"""Verify the timing extension on a disposable copy of the paired ten-ball system."""

import json
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fastboot import bench as b  # noqa: E402
from work.finals.stage import APP, fs, sha  # noqa: E402

DISK = "d71a8dabe6a8b08215a35fdb83cb6227f62815db1dea15b97627968112da2474"
PREVIOUS = "9b610a7c0dc4e5cf90631e2a0c6d981333d60375a7e784db4c7aed0657fe59b5"
PROBE = (
    b"sleep 4; /usr/bin/prelim --check; /usr/bin/prelim --probe; sleep 1; "
    b'/usr/bin/prelim --probe; (cd /root/phase2-inbox && test "$(cat race.mode)" = manual && '
    b'test "$(cat race.count)" = 22 && test ! -s race.log); echo GUEST_RC=$?\n'
)


def verify(job, marker=False):
    src = b.CACHE / "ten-race/root.ext4"
    b.require(b.digest(src) == DISK and sha(fs(src, "cat " + APP)) == PREVIOUS, "unexpected snapshot")
    elf = job / "out/prelim"
    data = elf.read_bytes()
    b.require(
        data[:7] == b"\x7fELF\x02\x01\x01"
        and data[18:20] == b"\xf3\0"
        and data[-16:-8] == b"AKARSR09"
        and 4096 <= len(data) <= 4194304
        and b"/lib/ld-musl-riscv64-prelim-r09.so.1\0" in data
        and b"TEN_START" in data
        and b"R09_BOOT" in data,
        "unexpected program",
    )
    b.VM.kernel = b.CACHE / "fast.bin"
    with tempfile.TemporaryDirectory(dir=b.CACHE) as x:
        d = Path(x)
        disk = d / "disk.img"
        shutil.copyfile(src, disk)
        fs(disk, "rm " + APP, True)
        fs(disk, f"write {elf} {APP}", True)
        fs(disk, "sif " + APP + " mode 0100700", True)
        b.require(fs(disk, "cat " + APP) == data, "program readback")
        if marker:
            test = d / "profile"
            test.write_text('if [ "$$" = 1 ]; then echo "$$" > /run/p2-pre-prompt; fi\n')
            fs(disk, f"write {test} /root/.profile", True)
        log = d / "console.jsonl"
        with log.open("x", buffering=1) as f:
            rec = b.Recorder(f, "QEMU C906 ten-ball timing, no devices", case="timing")
            b.run_terminal(b.VM, d, rec, PROBE, cpu="c906fdv")
        h, raw = b.analyze(log)
        raw = b.ANSI.sub(b"", raw).replace(b"\r", b"")
        summary = re.findall(rb"(?m)^R09_(?:CLOCK|BOOT|CONFIG|ERROR).*", raw)
        print(b"\n".join(summary).decode("ascii", "replace"))
        b.require(
            b"\nGUEST_RC=0\n" in raw
            and b"TRIAL " not in raw
            and b"TEN_START" not in raw
            and b"R09_MANUAL" in raw
            and b"P2_WIFI_WAIT bind" in raw
            and b" ten field=1 rule=Split" in raw,
            "standby, configuration or startup",
        )
        stamps = {}
        for name, a, z in re.findall(rb"(?m)^R09_BOOT phase=(\w+) lo_us=(\d+) hi_us=(\d+)$", raw):
            stamps.setdefault(name.decode(), []).append([int(a), int(z)])
        b.require(len(stamps.get("sync_pid", [])) == 2, "missing timing samples")
        b.require(not marker or len(stamps.get("pre_prompt", [])) == 2, "missing profile samples")
        for rows in stamps.values():
            b.require(
                len(rows) == 2 and max(r[0] for r in rows) <= min(r[1] for r in rows),
                "timestamp changed between reads",
            )
        return {
            "target": "QEMU C906",
            "app_sha256": sha(data),
            "disk_source": DISK,
            "kernel_to_prompt_s": h["kernel_to_shell_seconds"],
            "time_bounds_us": stamps,
            "profile_in_simulator_only": marker,
            "mode": "manual",
            "count": 22,
        }


if __name__ == "__main__":
    os.umask(0o077)
    job = b.CACHE / ("ten-" + sys.argv[1])
    b.require(job.resolve().parent == b.CACHE and job.is_dir(), "not a build")
    marker = "--marker" in sys.argv[2:]
    result = verify(job, marker)
    print(result)
    (job / ("profile-check.json" if marker else "clock-check.json")).write_text(
        json.dumps(result, indent=2) + "\n"
    )
