"""Build and audit one private ext4 copy. No device handles and no fsck repairs."""

import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from fastboot import bench as b  # noqa: E402

APP = "/usr/bin/prelim"
INBOX = "/root/phase2-inbox/"
OLD = "42d8714185764993dbbcc9159ad933d92d6e2d96c780cf3264c9502da2a328e3"
BLOCK = 4096


def sha(data):
    return hashlib.sha256(data).hexdigest()


def fs(image, cmd, write=False):
    r = subprocess.run(
        ["debugfs", *(["-w"] if write else []), "-R", cmd, str(image)],
        capture_output=True,
        check=True,
        env={**os.environ, "LC_ALL": "C"},
    )
    b.require(len(r.stderr.splitlines()) == 1, repr(r.stderr))
    return r.stdout


def check(image):
    r = subprocess.run(["e2fsck", "-fn", str(image)], capture_output=True, env={**os.environ, "LC_ALL": "C"})
    b.require(
        r.returncode == 4 and b"Inode 380 was part of the orphaned inode list" in r.stdout,
        "unexpected filesystem health",
    )
    return r.stdout.split(b"rootfs: 379/")[0]


def blocks(image):
    return set(map(int, fs(image, "blocks " + APP).split()))


def stage(job):
    before = b.CACHE / "standby.ext4"
    after = job / "root.ext4"
    old = before.read_bytes()
    b.require(sha(old) == b.STANDBY_HASH and len(old) == 100 * 1024**2, "wrong snapshot")
    backup = fs(before, "cat " + APP)
    b.require(
        sha(backup) == OLD and fs(before, "cat " + INBOX + "race.mode") == b"manual",
        "unexpected controller or mode",
    )
    binary = job / "out/prelim"
    data = binary.read_bytes()
    b.require(
        data[:7] == b"\x7fELF\x02\x01\x01"
        and data[18:20] == b"\xf3\0"
        and data[-16:-8] == b"AKARSR09"
        and b"TEN_START" in data,
        "wrong ELF or tag",
    )
    b.require(b"/lib/ld-musl-riscv64-prelim-r09.so.1\0" in data, "wrong interpreter")
    with (job / "prelim.original").open("xb") as out:
        out.write(backup)
    with after.open("xb") as out:
        out.write(old)
    fs(after, "rm " + APP, True)
    fs(after, f"write {binary} {APP}", True)
    fs(after, "sif " + APP + " mode 0100755", True)
    b.require(
        b"Inode: 147 " in fs(after, "stat " + APP) and b"Mode:  0755" in fs(after, "stat " + APP),
        "unexpected inode or mode",
    )
    b.require(fs(after, "cat " + APP) == data, "controller bytes")
    new = after.read_bytes()
    changed = {i // BLOCK for i in range(0, len(old), BLOCK) if old[i : i + BLOCK] != new[i : i + BLOCK]}
    metadata = {0, 1, 14, 55, 15576}
    other = changed - metadata - blocks(after) - blocks(before)
    b.require(not other, f"unexpected block changes {other}")
    # Prove inode table neighbors and original directory entries untouched.
    table = 55 * BLOCK
    inode = table + 512
    b.require(
        new[table:inode] == old[table:inode]
        and new[inode + 256 : table + BLOCK] == old[inode + 256 : table + BLOCK],
        "unrelated inode",
    )
    for name in ["/usr/bin", "/root", INBOX, INBOX + ".tls"]:
        b.require(
            sorted(fs(before, "ls -p " + name).splitlines())
            == sorted(fs(after, "ls -p " + name).splitlines())
            if name != "/usr/bin"
            else fs(before, "ls -p " + name).replace(
                b"/prelim/951488/", b"/prelim/" + str(len(data)).encode() + b"/"
            )
            == fs(after, "ls -p " + name),
            "directory changes " + name,
        )
    for name in [
        "/usr/bin/p2wifi",
        "/root/p2_07_near_cal.cvimodel",
        "/lib/ld-musl-riscv64-prelim-r09.so.1",
        "/root/run.sh",
        *(INBOX + s for s in ["race.mode", "pilot.toml", "race.toml", "race.count"]),
    ]:
        original = fs(before, "cat " + name)
        b.require(original and original == fs(after, "cat " + name), "changed " + name)
    b.require(check(before) == check(after), "fsck diagnostic changed")
    return dict(
        app=APP,
        old_sha256=OLD,
        sha256=sha(data),
        size=len(data),
        original_root=sha(old),
        new_root=sha(new),
        original_mode="manual",
        mode="manual",
        changed_blocks=len(changed),
        meta_blocks=sorted(changed & metadata),
        tests="offline root verified, same inode 380 warning",
    )


def boot(job, case="test", kernel="fast"):
    vm = b.VM
    b.require(kernel in ("reference", "fast"), "invalid virtual kernel")
    vm.kernel = b.CACHE / (kernel + ".bin")
    log = job / (case + ".jsonl")
    command = b.HELLO + b.CHECK.replace(
        b"echo GUEST_RC=$?",
        (
            b'(cd /root/phase2-inbox && test "$(cat race.mode)" = manual '
            b'&& test "$(cat race.count)" = 22 && test ! -s race.log && echo STILL_IDLE); '
            b"/usr/bin/prelim --once-race; test $? = 1; echo GUEST_RC=$?"
        ),
    )
    with tempfile.TemporaryDirectory(dir=b.CACHE) as d:
        td = Path(d)
        (td / "disk.img").write_bytes((job / "root.ext4").read_bytes())
        with log.open("x") as out:
            rec = b.Recorder(
                out,
                "QEMU C906 with ten, no USB, UART controller, NIC or TPU",
                case="standby",
                kernel_sha256=b.digest(vm.kernel),
                disk_sha256=b.digest(td / "disk.img"),
            )
            b.run_terminal(vm, td, rec, command, cpu="c906fdv")
    _, raw = b.analyze(log)
    lines = b.ANSI.sub(b"", raw).replace(b"\r", b"")
    b.require(
        lines.count(b"\nTEN_START field=") == 1
        and b"balls=10" in lines
        and b"R09_ERROR missing /dev/cvi-tpu0" in lines
        and b"TEN_STAGE" not in lines
        and lines.count(b" ten field=") == 4,
        "unexpected ten entry or absent device handling",
    )
    report = b.measure(log)
    report["controller"] = re.search(rb"(?m)^TEN_START .*", lines)[0].decode()
    return report


if __name__ == "__main__":
    os.umask(0o077)
    job = b.CACHE / ("ten-" + sys.argv[1])
    b.require(job.resolve().parent == b.CACHE and job.is_dir(), "not a local job")
    dest = job / "offline.json"
    if len(sys.argv) == 2:
        result = stage(job)
        print(result, flush=True)
        dest.write_text(json.dumps(result, indent=2) + "\n")
    else:
        result = json.loads(dest.read_text())
    b.require(b.digest(job / "root.ext4") == result["new_root"], "changed copy")
    result["boot"] = boot(job, *sys.argv[2:])
    dest.write_text(json.dumps(result, indent=2) + "\n")
    print(result["boot"])
