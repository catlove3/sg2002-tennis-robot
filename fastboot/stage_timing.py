"""Build and twice boot a private copy of the vehicle's R09 manual-mode filesystem."""

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fastboot import bench as b  # noqa: E402
from work.finals.stage import APP, fs, sha  # noqa: E402

sys.path.insert(0, str(ROOT / "work/prelim"))
from release import private_key  # noqa: E402

OUT = b.CACHE / "clock-kernel"
JOB = b.CACHE / "ten-clock2"
BEFORE = OUT / "before.ext4"
AFTER = OUT / "after.ext4"
ORIGINAL = "e69deb7a9859aeabba8b28ca12f5c120118c007176dec8b21917e51f0f293420"
PREVIOUS = "9b610a7c0dc4e5cf90631e2a0c6d981333d60375a7e784db4c7aed0657fe59b5"
INBOX = "/root/phase2-inbox/"
TLS = INBOX + ".tls/"
PUB = TLS + "prelim.pub"
BLOCK = 4096


def check(image):
    p = subprocess.run(
        ["e2fsck", "-fn", image],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env={**os.environ, "LC_ALL": "C"},
    )
    print(p.stdout.decode()[-600:])
    b.require(p.returncode == 0, "unexpected filesystem warning in staged image")


def payload(image, name):
    return fs(image, "cat " + name)


def blocks(image, name):
    return set(map(int, fs(image, "blocks " + name).split()))


def prepare():
    b.require(b.digest(BEFORE) == ORIGINAL and BEFORE.stat().st_size == 100 * 1024**2, "wrong card")
    old = payload(BEFORE, APP)
    b.require(
        sha(old) == PREVIOUS
        and old == (ROOT / "work/finals/release/prelim").read_bytes()
        and payload(BEFORE, INBOX + "race.mode") == b"manual"
        and payload(BEFORE, INBOX + "race.count") == b"22",
        "wrong app or not in standby",
    )
    b.require(b"prelim.pub" not in fs(BEFORE, "ls -p " + TLS), "public key already present")
    pub = private_key().public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)
    b.require(len(pub) == 32 and pub == payload(b.CACHE / "link01.ext4", PUB), "not the original pubkey")
    app = JOB / "out/prelim"
    data = app.read_bytes()
    b.require(
        data[:7] == b"\x7fELF\x02\x01\x01"
        and data[18:20] == b"\xf3\0"
        and data[-16:-8] == b"AKARSR09"
        and int.from_bytes(data[-8:], "big") > int.from_bytes(old[-8:], "big")
        and b"/lib/ld-musl-riscv64-prelim-r09.so.1\0" in data
        and b"TEN_START" in data
        and b"R09_STAGES" in data
        and len(data) <= 4194304,
        "bad controller",
    )
    b.require(sha(data) == (JOB / "out/bin.sha256").read_text().split()[0], "stale build")

    def manifest(path):
        return {name: h for h, name in (r.split("  ", 1) for r in path.read_text().splitlines())}

    a, z = (manifest(p / "src.sha256") for p in [b.CACHE / "ten-race", JOB])
    b.require(
        {k for k in a.keys() | z.keys() if a.get(k) != z.get(k)}
        == {"app/src/robot/prelim/boot_time.rs", "app/src/robot/prelim.rs", "app/Cargo.toml"},
        "unrelated source change",
    )
    with tempfile.TemporaryDirectory(dir=OUT) as t:
        key = Path(t) / "prelim.pub"
        key.write_bytes(pub)
        disk = Path(t) / "stage.ext4"
        shutil.copyfile(BEFORE, disk)
        fs(disk, "rm " + APP, True)
        for f, n, mode in [(app, APP, "0100755"), (key, PUB, "0100600")]:
            fs(disk, f"write {f} {n}", True)
            fs(disk, f"sif {n} mode {mode}", True)
            b.require(payload(disk, n) == f.read_bytes(), "readback " + n)
        check(disk)
        for n in [
            "/usr/bin/p2wifi",
            "/usr/bin/starry-run-case-tests",
            "/root/run.sh",
            "/root/p2_07_near_cal.cvimodel",
            "/lib/ld-musl-riscv64-prelim-r09.so.1",
            *[
                INBOX + x
                for x in ("race.mode", "race.count", "race.log", "pilot.toml", "race.toml", "selected")
            ],
            *[TLS + x for x in ("board.der", "ca.der", "board.key", "entropy")],
        ]:
            b.require(payload(disk, n) == payload(BEFORE, n), "changed " + n)
        before, after = BEFORE.read_bytes(), disk.read_bytes()
        changed = {
            i // BLOCK for i in range(0, len(after), BLOCK) if before[i : i + BLOCK] != after[i : i + BLOCK]
        }
        meta = sorted(k for k in changed if k < 1646)
        print("meta", meta, "changed", len(changed), "tls", blocks(disk, TLS), "pub", blocks(disk, PUB))
        b.require(set(meta) <= {0, 1, 14, 30, 53, 55, 59, 69} and 1 < len(changed) < 500, "metadata")
        others = (
            changed
            - set(meta)
            - blocks(BEFORE, APP)
            - blocks(disk, APP)
            - blocks(disk, PUB)
            - blocks(disk, TLS)
            - blocks(disk, "/usr/bin")
        )
        b.require(not others, f"unexpected blocks {others}")
        for num in range(1, 25601):
            start = 46 * BLOCK + (num - 1) * 256
            if before[start : start + 256] != after[start : start + 256]:
                b.require(num in [115, 147, 208, 380], f"unrelated inode {num}")
        b.require(before[:1024] == after[:1024], "boot area")
        disk.replace(AFTER)
    return dict(
        original_root=ORIGINAL,
        new_root=b.digest(AFTER),
        app=sha(data),
        previous=sha(old),
        changed_blocks=len(changed),
        meta=meta,
        mode="manual",
        count=22,
        pubkey_matches_link01=True,
        ext4_read_only_check="clean",
    )


def trial(disk, i):
    log = OUT / f"trial{i}.jsonl"
    b.VM.kernel = OUT / "fast.bin"
    cmd = (
        b"sleep 4; /usr/bin/prelim --check; /usr/bin/prelim --probe; cat /proc/p2_boot_us; "
        b"cat /proc/uptime; (cd /root/phase2-inbox && test -s .tls/prelim.pub && "
        b'test "$(cat race.mode)" = manual && test "$(cat race.count)" = 22 && test ! -s race.log); '
        b"echo GUEST_RC=$?\n"
    )
    with log.open("w", buffering=1) as f:
        rec = b.Recorder(
            f, "C906 QEMU no TPU, network or actuators", case="timing", kernel=b.digest(b.VM.kernel)
        )
        b.run_terminal(b.VM, disk.parent, rec, cmd, cpu="c906fdv")
    h, raw = b.analyze(log)
    raw = b.ANSI.sub(b"", raw).replace(b"\r", b"")
    lines = re.findall(rb"(?m)^R09_(?:SHELL|STAGES|CLOCK|BOOT|CONFIG).*", raw)
    print(b"\n".join(lines).decode(), flush=True)
    b.require(
        b"\nGUEST_RC=0\n" in raw
        and raw.count(b"R09_MANUAL") == 1
        and b"TRIAL " not in raw
        and b"TEN_START" not in raw
        and b" ten field=1 rule=Split" in raw
        and b"P2_WIFI_WAIT bind" in raw
        and b"panicked" not in raw,
        "boot or standby failed",
    )
    s = re.findall(rb"(?m)^R09_STAGES (v1 .*)$", raw)
    b.require(len(s) == 1 and raw.count(s[0]) == 2, "timestamp changed")
    stages = {k.decode(): int(v) for k, v in re.findall(rb"(\w+)=(\d+)", s[0])}
    shell = stages["prompt"] - stages["entry"]
    external = round(h["kernel_to_shell_seconds"] * 1e6)
    b.require(
        stages["hook"] > 0
        and stages["wifi"] == 0
        and b"phase=sync_pid" in raw
        and 0 < shell < 5_000_000
        and abs(external - shell) < 50_000,
        "counter calibration",
    )
    for n in [PUB, APP, INBOX + "race.mode", INBOX + "race.count", INBOX + "race.toml", INBOX + "pilot.toml"]:
        b.require(payload(disk, n) == payload(AFTER, n), "changed on boot " + n)
    check(disk)
    return dict(stages_us=stages, internal_us=shell, console_us=external, log=b.digest(log))


if __name__ == "__main__":
    os.umask(0o077)
    result = prepare()
    with tempfile.TemporaryDirectory(dir=OUT) as d:
        disk = Path(d) / "disk.img"
        shutil.copyfile(AFTER, disk)
        result["qemu"] = [trial(disk, i) for i in (1, 2)]
    result["board_fit"] = b.digest(OUT / "starryos.uimg")
    (OUT / "staged.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result)
