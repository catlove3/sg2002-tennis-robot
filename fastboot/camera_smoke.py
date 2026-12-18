"""Check the camera release on C906 QEMU with isolated copies of the M-mode card."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import check_auto
import stage_timing as stage

b = stage.b


def check_modes(out):
    # Run the real BusyBox condition inside Starry. Simulate only the two device
    # presence tests and redirect the warm-up request to a file in guest RAM.
    source = (out / "kernel/os/StarryOS/starryos/src/init.sh").read_text()
    start = source.index("if [ -c /dev/cvi-usb-camera0")
    branch = source[start : source.index("        fi", start) + len("        fi")]
    branch = branch.replace("/root/phase2-inbox/race.mode", "/run/test.mode")
    branch = branch.replace("[ -c /dev/cvi-usb-camera0 ]", "[ -c /dev/null ]")
    branch = branch.replace("/dev/cvi-tpu0", "/dev/null").replace("> /dev/cvi-usb-camera0", "> /run/request")
    script = (
        """#!/bin/sh
set -e
verify() {
"""
        + branch
        + """
    wait
}
verify
test ! -f /run/request
printf manual >/run/test.mode
verify
test ! -f /run/request
echo auto >/run/test.mode
verify
test ! -f /run/request
printf auto >/run/test.mode
verify
echo p2-warmup >/run/expected
cmp /run/request /run/expected
echo MODES_OK
"""
    )
    with tempfile.TemporaryDirectory(dir=out) as d:
        td = Path(d)
        disk = td / "disk.img"
        shutil.copyfile(stage.AFTER, disk)
        (td / "modes").write_text(script)
        stage.fs(disk, f"write {td / 'modes'} /root/modes", True)
        log = out / "modes.jsonl"
        b.VM.kernel = out / "fast.bin"
        with log.open("w") as f:
            rec = b.Recorder(f, "Virtual BusyBox gate, mock USB and TPU nodes", kernel=b.digest(b.VM.kernel))
            raw = b.run_terminal(b.VM, td, rec, b"sh /root/modes; echo GUEST_RC=$?\n", cpu="c906fdv")
        text = b.ANSI.sub(b"", raw).replace(b"\r", b"")
        b.require(
            b"\nMODES_OK\n" in text and b"\nGUEST_RC=0\n" in text and b"panicked" not in text,
            repr(text[-480:]),
        )
        return b.digest(log)


def main(out):
    os.umask(0o077)
    source = json.loads((stage.OUT / "staged.json").read_text())
    b.require(b.digest(stage.AFTER) == source["new_root"], "wrong source")
    b.require(stage.payload(stage.AFTER, stage.INBOX + "race.mode") == b"manual", "source must be manual")
    for name in ("board.bin", "fast.bin"):
        image = (out / name).read_bytes()
        b.require(
            b"printf auto | cmp -s - /root/phase2-inbox/race.mode" in image and b"p2-warmup" in image,
            "gate missing from image",
        )
    # LLVM folds the final two bytes into immediate 0x0a70 on the C906.
    # Match the source and linked handlers, not a presumed literal in .rodata.
    driver = (out / "kernel/os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs").read_bytes()
    symbols = subprocess.check_output(["nm", "-C", out / "board.elf"])
    b.require(
        b'if buf == b"p2-warmup\\n"' in driver
        and b"cvi_usb_camera::wait_for_root" in symbols
        and b"enumerate::enumerate_with_timing" in symbols
        and any(
            b"cvi_usb_camera::CviCamera" in line and b"::write_at" in line for line in symbols.splitlines()
        ),
        "missing camera handlers",
    )
    stage.OUT = out
    check_auto.OUT = out
    (out / "staged.json").write_text(json.dumps(source))
    report = dict(
        qemu_only=True,
        source_root=source["new_root"],
        app=source["app"],
        board_fit=b.digest(out / "starryos.uimg"),
        virtual_kernel=b.digest(out / "fast.bin"),
    )
    report["mock_gate_log"] = check_modes(out)
    with tempfile.TemporaryDirectory(dir=out) as d:
        disk = Path(d) / "disk.img"
        shutil.copyfile(stage.AFTER, disk)
        report["manual"] = [stage.trial(disk, i) for i in (1, 2)]
    check_auto.main()
    report["auto"] = json.loads((out / "auto-test.json").read_text())
    b.require(b.digest(stage.AFTER) == source["new_root"], "source changed")
    (out / "smoke.json").write_text(json.dumps(report, indent=2) + "\n")
    print("CAMERA_SMOKE_OK")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(strict=True) if len(sys.argv) > 1 else b.CACHE / "camera")
