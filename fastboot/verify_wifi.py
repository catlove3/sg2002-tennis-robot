"""Compare startup checks on isolated SG2002 filesystem copies. No network or board."""

import json
import os
from pathlib import Path
from statistics import median
import tempfile
import shutil

from stage_timing import AFTER, OUT, INBOX, b, fs, payload, sha

EXP = OUT.parent / "check-once"
WIFI = "/usr/bin/p2wifi"
VALIDATOR = "/usr/bin/p2pair"


def exercise(case):
    with tempfile.TemporaryDirectory(dir=EXP) as t:
        td = Path(t)
        disk = td / "disk.img"
        shutil.copyfile(AFTER, disk)
        if case != "reference":
            fs(disk, "rm " + WIFI, True)
            fs(disk, f"write {EXP / 'p2wifi'} {WIFI}", True)
            fs(disk, "sif " + WIFI + " mode 0100755", True)
            b.require(payload(disk, WIFI) == (EXP / "p2wifi").read_bytes(), "agent image")
        k = payload(disk, INBOX + "selected").decode()
        fault = {
            "program": INBOX + "pair-" + k + "/akars",
            "config": INBOX + "pair-" + k + "/akars.toml",
            "identity": INBOX + "source.sha256",
            "validator": VALIDATOR,
            "manifest": INBOX + "pair-" + k + "/header.bin",
        }
        if case in fault:
            name = fault[case]
            buf = bytearray(payload(disk, name))
            # Damage a byte at the end, without changing name, size or permissions.
            block = int(fs(disk, "blocks " + name).split()[-1])
            buf[-1] ^= 1
            with disk.open("r+b") as f:
                f.seek(block * 4096 + (len(buf) - 1) % 4096)
                f.write(buf[-1:])
            b.require(bytes(buf) == payload(disk, name), "wrong fault")
        log = td / "trace.jsonl"
        with log.open("x") as f:
            rec = b.Recorder(f, "QEMU C906 offline validation", case=case)
            b.run_terminal(
                b.VM,
                td,
                rec,
                b'sleep 5; (cd /root/phase2-inbox && test "$(cat race.mode)" = manual && test "$(cat race.count)" = 22 && test ! -s race.log); echo GUEST_RC=$?\n',
                cpu="c906fdv",
            )
        info, raw = b.analyze(log)
        raw = b.ANSI.sub(b"", raw).replace(b"\r", b"")
        b.require(
            b"\nGUEST_RC=0\n" in raw
            and b"R09_MANUAL" in raw
            and b"TRIAL " not in raw
            and b"panicked" not in raw
            and b"P2_WIFI_READY" not in raw,
            "standby",
        )
        if case in fault:
            b.require(
                b"P2_WIFI_FAIL" in raw and b"P2_WIFI_CHECK_OK" not in raw and b"P2_WIFI_WAIT" not in raw,
                "invalid package accepted: " + case,
            )
            return "rejected"
        b.require(
            b"P2_WIFI_CHECK_OK" in raw and b"P2_WIFI_WAIT" in raw and b"P2_WIFI_FAIL" not in raw,
            "valid package failed",
        )
        ns = b.events(
            log, {"start": b"P2_WIFI_CHECK\n", "passed": b"P2_WIFI_CHECK_OK", "bind": b"P2_WIFI_WAIT"}
        )
        return {
            "verify_ms": round((ns["passed"] - ns["start"]) / 1e6, 3),
            "bind_attempt_ms": round((ns["bind"] - info["kernel_ns"]) / 1e6, 3),
        }


def main():
    os.umask(0o077)
    b.VM.kernel = OUT / "fast.bin"
    b.require(b.digest(AFTER) == json.loads((OUT / "staged.json").read_text())["new_root"], "changed fixture")
    report = {
        "qemu_only": True,
        "reference": [],
        "candidate": [],
        "faults": {},
        "reference_sha256": sha(payload(AFTER, WIFI)),
        "candidate_sha256": b.digest(EXP / "p2wifi"),
    }
    for i in range(3):
        for k in ["reference", "candidate"][:: 1 if i % 2 == 0 else -1]:
            r = exercise(k)
            print(k, r, flush=True)
            report[k].append(r)
    for k in ("program", "config", "identity", "manifest", "validator"):
        report["faults"][k] = exercise(k)
        print(k, report["faults"][k], flush=True)
    for k in ("reference", "candidate"):
        report[k + "_median_ms"] = median(r["verify_ms"] for r in report[k])
    (EXP / "result.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
