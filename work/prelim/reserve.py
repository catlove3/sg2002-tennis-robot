"""Cold-start fallback using an already compiled, local akars. No compilation or device access."""

import json
import os
import re
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

from stage import (
    ROOT,
    CARD,
    HERE,
    SIX,
    BASE,
    R07,
    AGENT,
    HOOK,
    KEEP,
    digest,
    dump,
    names,
    need,
    prune,
    rootfs,
    run,
    sha,
    verify_elf,
    windows,
    write_checked,
)
from card import mkdir
from control import edit_config
from bootlog import Recorder, ANSI
from starry_smoke import run_terminal

TARGET = "/root/single"
APP = ROOT / "akars/target/riscv64gc-unknown-linux-musl/release/akars"
PARENT_CONFIG = CARD / "wifi02/candidate/akars.toml"
CHANGES = [
    "chassis.chase_speed_far=48",
    "chassis.chase_speed_mid=32",
    "grab.grab_confirm_ms=160",
    "arm.grab_move_time_ms=900",
    "arm.grab_settle_pre_close_ms=1080",
    "arm.grab_settle_lift_ms=1050",
    "bucket.approach_speed=42",
    "bucket.brake_ms=260",
    "bucket.deposit_ms=950",
    "bucket.deposit_backoff_ms=0",
]
BOOT = b"""#!/bin/sh
echo 'P2_START R07S'
/bin/sh /root/single/reserve.sh boot </dev/null
echo 'P2_MANUAL_DEBUG R07S'
/etc/init.d/starry-sync
/usr/bin/p2wifi --serve </dev/null &
"""


def create(out):
    old = BASE / "aka-wifi.img"
    meta = json.loads((BASE / "manifest.json").read_text())
    need(digest(old) == meta["image_sha256"] == R07, "parent")
    need(digest(APP) == meta["application"] and digest(PARENT_CONFIG) == meta["configuration"], "R07 files")
    verify_elf(APP.read_bytes())
    config, changes = edit_config(PARENT_CONFIG.read_text(), CHANGES)
    files = {
        HOOK: (BOOT, 0o755),
        TARGET + "/akars": (APP.read_bytes(), 0o755),
        TARGET + "/single.toml": (config.encode(), 0o600),
        TARGET + "/reserve.sh": ((HERE / "reserve.sh").read_bytes(), 0o700),
    }
    out.mkdir(mode=0o700, exist_ok=False)
    with tempfile.TemporaryDirectory(dir=out) as d:
        td = Path(d)
        root = td / "root.ext4"
        start, size = rootfs(old, root)
        need(digest(root) == meta["root_sha256"], "root")
        need(
            dump(td, HOOK, "hook") == (SIX / "startup.sh").read_bytes().replace(b"DEBUG R06", b"DEBUG R07"),
            "startup",
        )
        prune(td, HOOK)
        mkdir(td, TARGET)
        for name, (payload, mode) in files.items():
            write_checked(td, name, payload, mode)
        need({n for n, _ in names(td, TARGET)} == {"akars", "single.toml", "reserve.sh"}, "must be unarmed")
        check = run(td, "e2fsck", "-fn", "root.ext4").splitlines()[-1]
        raw = old.read_bytes()
        data = raw[:start] + root.read_bytes() + raw[start + size :]
        need(len(data) == len(raw) and sha(data[:start]) == meta["boot_sha256"], "layout")
        need(data[95125504:95133696] == raw[95125504:95133696], "service pin")
        image = out / "aka-wifi.img"
        with image.open("xb") as fp:
            fp.write(data)
            fp.flush()
            os.fsync(fp.fileno())
        reread = td / "check"
        reread.mkdir()
        rootfs(image, reread / "root.ext4")
        need(
            digest(image) == sha(data) and digest(root) == digest(reread / "root.ext4"), "image verification"
        )
        expected = {path: sha(blob) for path, (blob, _) in files.items()}
        for i, (name, h) in enumerate({**KEEP, AGENT: meta["agent"], **expected}.items()):
            need(sha(dump(reread, name, f"item{i}")) == h, name)
        meta.update(
            release="R07S",
            parent_sha256=R07,
            root_sha256=digest(root),
            image_sha256=sha(data),
            files=expected,
            changes=changes,
            default_next="off",
            check=check,
        )
        (out / "manifest.json").write_text(json.dumps(meta, indent=2) + "\n")
        windows(out, meta, raw)
        old_hash = digest(out / "Upgrade-R08.ps1")
        for filename in ["Upgrade-R08.ps1", "Finish-R08.ps1", "Install-R08.cmd"]:
            path = out / filename
            updated = path.read_bytes().replace(b"R08", b"R07S").replace(b"wifi-r08-", b"wifi-r07s-")
            if filename.startswith("Finish"):
                updated = updated.replace(old_hash.encode(), digest(out / "Upgrade-R07S.ps1").encode())
            (out / filename.replace("R08", "R07S")).write_bytes(updated)
            path.unlink()
        (out / "Wifi-R08.ps1").unlink()
        (out / "windows-folder.txt").write_text("wifi-r07s-" + meta["image_sha256"][:8] + "\n")
    print("RESERVE_VERIFIED", out, meta["image_sha256"], check, flush=True)


def smoke(out):
    # No camera or network devices in the guest. Keep the guest disk across
    # three independent boots. A failed launch must consume its marker too.
    args = SimpleNamespace(
        qemu=ROOT / ".local/qemu-xthead-system/bin/qemu-system-riscv64",
        kernel=ROOT / ".local/kernel-c906/starryos.bin",
        bios=ROOT / ".local/xuantie-qemu/pc-bios/opensbi-riscv64-generic-fw_dynamic.bin",
        timeout=92,
    )
    seq = [
        b"sh reserve.sh status && sh reserve.sh once dryrun01 && ! sh reserve.sh once repeat && "
        b"sh reserve.sh cancel && test ! -e next && sh reserve.sh once dryrun02",
        b"test ! -e next && test -e used && cat dryrun02.log && ! sh reserve.sh once dryrun02",
        b"test ! -e next && test -e used && sh reserve.sh status",
    ]
    expect = [
        [
            "No pending run",
            "grip_verify=true release_verify=true",
            "R07S_NEXT_BOOT dryrun01",
            "Expected once TRIAL_ID",
            "R07S_OFF",
            "R07S_NEXT_BOOT dryrun02",
        ],
        ["R07S_ONCE dryrun02", "[hunt] camera /dev/cvi-usb-camera0", "R07S_EXIT 1", "Use a fresh trial ID"],
        ["No pending run", "grip_verify=true release_verify=true"],
    ]
    with tempfile.TemporaryDirectory(dir=out) as d:
        td = Path(d)
        rootfs(out / "aka-wifi.img", td / "disk.img")
        for i, command in enumerate(seq):
            with (out / f"guest{i}.jsonl").open("x") as log:
                writer = Recorder(
                    log,
                    "StarryOS R07S disposable test",
                    kernel_sha256=digest(args.kernel),
                    image_sha256=digest(out / "aka-wifi.img"),
                )
                cmd = b"sleep 3; (cd /root/single && " + command + b"); echo GUEST_RC=$?\n"
                raw = run_terminal(args, td, writer, cmd, cpu="c906fdv")
                text = ANSI.sub(b"", raw).replace(b"\r", b"").decode(errors="replace")
                print(text[-1060:], flush=True)
                for marker in ["P2_MANUAL_DEBUG R07S", "P2_WIFI_CHECK_OK", "\nGUEST_RC=0\n"] + expect[i]:
                    need(marker in text, marker)
                need(
                    text.count("R07S_ONCE") == int(i == 1) and "[dbg][motor]" not in text,
                    "repetition or actuation",
                )
    print("PASS R07S no camera, one failed run, no repeat")


if __name__ == "__main__":
    os.umask(0o077)
    need(len(sys.argv) == 2 and re.fullmatch("[a-z0-9-]+", sys.argv[1]), "new id required")
    out = CARD / ("reserve-" + sys.argv[1])
    create(out)
    smoke(out)
