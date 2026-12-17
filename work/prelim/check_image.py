"""Check three production boots, TLS, and simulated race telemetry in disposable guests."""

import os
import sys
import json
import re
import tempfile
from pathlib import Path
from types import SimpleNamespace
from stage import HERE, ROOT, CARD, GUEST, AGENT, APP, digest, need, rootfs, write_checked, run
from card import fs
from bootlog import Recorder, ANSI
from starry_smoke import run_terminal
from pairing import generate, private_test_material
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey


def auto_for_test(td):
    # Only disposable simulation disks use automatic motion on the first boot.
    fs(td, "rm "+GUEST+"/race.mode",write=True)
    write_checked(td,GUEST+"/race.mode",b"auto",0o600)



UART = "R09_UART servo=1 bucket=1"


def simulator():
    return SimpleNamespace(
        qemu=ROOT / ".local/qemu-xthead-system/bin/qemu-system-riscv64",
        kernel=ROOT / ".local/kernel-c906/starryos.bin",
        bios=ROOT / ".local/xuantie-qemu/pc-bios/opensbi-riscv64-generic-fw_dynamic.bin",
        timeout=240,
    )


def telemetry(folder):
    """Feed representative R09 log lines without any actual hardware code."""
    image = folder / "aka-wifi.img"
    meta = json.loads((folder / "manifest.json").read_text())
    need(digest(image) == meta["image_sha256"], "unexpected image")
    key = meta["files"][GUEST + "/race.toml"]
    args = simulator()
    demo = b"""#!/bin/sh
echo 'F 51000 87000 1000 2000 30000 500 0 ball 1 320.0 182.0 100 120 0.9 0.10 0.12 -1 0 31 -30 1 0 0 0 Drive(32, 31)'
echo 'CLOSE 61100'
sleep 1
echo 'F 74000 78000 800 0 0 0 1180 bin 0 0 0 0 0 0 0 0 312 0.91 0 0 50 20 180 -1.2 Release'
echo 'OPEN 81000'
"""
    with tempfile.TemporaryDirectory(dir=folder) as temp, (folder / "uart.jsonl").open("x") as out:
        td = Path(temp)
        disk = td / "root.ext4"
        rootfs(image, disk)
        need(digest(disk) == meta["root_sha256"], "unexpected root")
        auto_for_test(td)
        fs(td, "rm " + APP, write=True)
        write_checked(td, APP, demo, 0o755)
        run(td, "e2fsck", "-n", "-f", "root.ext4")
        disk.rename(td / "disk.img")
        writer = Recorder(
            out,
            "R09 UART synthetic frames only",
            kernel_sha256=digest(args.kernel),
            image_sha256=digest(image),
        )
        command = b"sleep 2; (cd /root/phase2-inbox && test ! -e race.next && cat race.log); echo GUEST_RC=$?\n"
        raw = run_terminal(args, td, writer, command, cpu="c906fdv")
        text = ANSI.sub(b"", raw).replace(b"\r", b"").decode(errors="replace")
        print(text[-1500:], flush=True)
        boot, boundary, later = text.partition("P2_DEBUG_READY R09")
        need(boundary and UART in boot, "no boot console")
        for marker in (
            "[servo] us=51000 n=1 x=320.0 area=0.10 pred=0.12 rpm=31,-30 Drive(32, 31)",
            "[servo] CLOSE 61100",
            "[bucket] us=74000 cx=312 area=0.91 err_deg=-1.2 rpm=0,0 Release",
            "[bucket] OPEN 81000",
            "[R09] EXIT Ok(",
        ):
            need(boot.count(marker) == 1 and marker not in later, "bad serial output " + marker)
        for marker in ("\nF 51000 ", "\nF 74000 ", "\nGUEST_RC=0\n"):
            need(marker in later, "lost log " + marker)
        print("PASS uart", flush=True)


def guest(folder, tls):
    image = folder / "aka-wifi.img"
    meta = json.loads((folder / "manifest.json").read_text())
    build = HERE / "runs" / meta["build"]
    need(meta["release"] == "R09" and digest(image) == meta["image_sha256"], "unexpected image")
    args = simulator()
    name = "tls" if tls else "cold"
    with tempfile.TemporaryDirectory(dir=folder) as temp, (folder / f"{name}.jsonl").open("x") as out:
        td = Path(temp)
        disk = td / "root.ext4"
        rootfs(image, disk)
        need(digest(disk) == meta["root_sha256"], "unexpected root")
        auto_for_test(td)
        key = meta["files"][GUEST + "/race.toml"]
        seq = b"sleep 3; (cd /root/phase2-inbox && test ! -e race.next && cat race.log && /usr/bin/prelim --check); echo GUEST_RC=$?\n"
        if tls:
            keypair=Ed25519PrivateKey.generate()
            fs(td,"rm "+GUEST+"/.tls/prelim.pub",write=True)
            write_checked(td,GUEST+"/.tls/prelim.pub",keypair.public_key().public_bytes_raw(),0o600)
            write_checked(td,GUEST+"/.tls/test-signing-seed",keypair.private_bytes_raw(),0o600)
            fs(td, "rm " + AGENT, write=True)
            write_checked(td, AGENT, (build / "out/guest").read_bytes(), 0o755)
            for k, data in generate(td / "temp-keys").items():
                path = GUEST + "/.tls/" + k
                fs(td, "rm " + path, write=True)
                write_checked(td, path, data, 0o600)
            for k, data in private_test_material(td / "temp-keys").items():
                write_checked(td, GUEST + "/.tls/" + k, data, 0o600)
            run(td, "e2fsck", "-n", "-f", "root.ext4")
            seq = b"sleep 4; /usr/bin/p2wifi --guest-client; echo GUEST_RC=$?\n"
        disk.rename(td / "disk.img")
        writer = Recorder(
            out, "R09 virt, no network devices", kernel_sha256=digest(args.kernel), image_sha256=digest(image)
        )
        raw = run_terminal(args, td, writer, seq, cpu="c906fdv")
        text = ANSI.sub(b"", raw).replace(b"\r", b"").decode(errors="replace")
        print(text[-2350:])
        required = ["P2_START R09", UART, "P2_DEBUG_READY R09", "P2_WIFI_CHECK_OK", "\nGUEST_RC=0\n"]
        if tls:
            required.extend(
                [
                    "P2_WIFI_READY 127.0.0.1:9443",
                    "GUEST_TLS_OK",
                    "GUEST_MODELS_OK",
                    "GUEST_PRELIM_OK",
                    "GUEST_DIRECT_OK", "GUEST_MODE_OK", "GUEST_UPDATE_OK",
                    "GUEST_ROUTES_OK",
                    "GUEST_OBSERVER_OK",
                    "GUEST_RESTORE_OK",
                ]
            )
        else:
            required.extend(["R09_CONFIG model=", "P2_WIFI_WAIT bind 192.168.50.1:9443: No such device or address"])
            need("P2_WIFI_FAIL bind" not in text, "listener exited before AP started")
        for signal in required:
            need(signal in text, signal)
        need("[dbg][motor]" not in text and "RELEASE_CYCLE" not in text, "unexpected motion path")
        print("PASS", name, flush=True)
        if not tls:
            need(f"TRIAL race boot-00000001 {key}" in text, "first automatic start")
            need("\nR09_ERROR missing /dev/cvi-tpu0\n" in text, "clean missing TPU exit")
            for label, extra in [
                ("again", b"cat race.log && cp race.log saved.log && printf manual > race.mode && sync"),
                ("manual", b"cmp race.log saved.log && echo UNCHANGED_LOG"),
            ]:
                with (folder / f"{label}.jsonl").open("x") as log:
                    writer = Recorder(log, "R09 cold boot, no hardware", kernel_sha256=digest(args.kernel),
                                      image_sha256=digest(image))
                    command = (b"sleep 3; (cd /root/phase2-inbox && test ! -e race.next && "
                               b"test ! -e race.used && " + extra + b"); echo GUEST_RC=$?\n")
                    raw = run_terminal(args, td, writer, command, cpu="c906fdv")
                    text = ANSI.sub(b"", raw).replace(b"\r", b"").decode(errors="replace")
                    print(text[-950:], flush=True)
                    for signal in ("P2_START R09", "P2_DEBUG_READY R09", "P2_WIFI_CHECK_OK", "\nGUEST_RC=0\n"):
                        need(signal in text, signal)
                    need("[dbg][motor]" not in text and "RELEASE_CYCLE" not in text, "motion attempted")
                    if label == "again":
                        boot = text.split("P2_DEBUG_READY R09")[0]
                        need(UART in boot and "[R09] R09_ERROR missing /dev/cvi-tpu0" in boot, "console")
                        need(f"TRIAL race boot-00000002 {key}" in text and "EXIT " in text, "missing trial")
                    else:
                        need("\nUNCHANGED_LOG\n" in text and "TRIAL race" not in text, "unexpected rerun")
                        need("R09_MANUAL" in text and UART not in text, "not manual")
                    print("PASS", label, flush=True)


if __name__ == "__main__":
    os.umask(0o077)
    need(len(sys.argv) == 2 and re.fullmatch("[a-z0-9-]+", sys.argv[1]), "expected build id")
    path = CARD / ("r09-" + sys.argv[1])
    guest(path, False)
    guest(path, True)
    telemetry(path)
