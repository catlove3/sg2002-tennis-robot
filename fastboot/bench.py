"""A/B boots of disposable R09 disks, single-hart XuanTie C906 QEMU only."""

import argparse
import base64
import json
import os
from pathlib import Path
import re
import shutil
from statistics import median
import sys
import tempfile
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from bootlog import ANSI, Recorder, analyze
from prepare_image import fs, rootfs, run, write_checked
from starry_smoke import check_transcript, digest, run_terminal

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".local/fastboot"

ROOT_HASH = "23cdf269737a8ec55a3775a94b106846d6a69f69f0c4278156f2cfbf27e48052"
CARD_HASH = "649ba1bfb579cf927388787e3a47a813dddccf3448129d03dae74e14e74fbff2"
STANDBY_HASH = "00071f53b43225fce26badc1946a8883bd358cacc9097de50d4ec54a236c6d89"
VM = SimpleNamespace(
    qemu=ROOT / ".local/qemu-xthead-system/bin/qemu-system-riscv64",
    bios=ROOT / ".local/xuantie-qemu/pc-bios/opensbi-riscv64-generic-fw_dynamic.bin",
    timeout=90,
)

# The echo of a command must never satisfy the response marker. Start the
# workload after the background service has settled, including on slow hosts.
HELLO = b"printf '\\nP2_%s\\n' ANSWER; "
CHECK = (
    b"sleep 4; echo BENCH_BEGIN; "
    b"for n in 1 2 3 4; do /usr/bin/prelim --check || break; done; "
    b"echo BENCH_END; cat /proc/diskstats; cat /proc/meminfo; "
    b"echo GUEST_RC=$?\n"
)
PROBE = (
    b"sleep 2; /root/probe /root --io && /root/vec && /root/csr && "
    b"head -n 2 /proc/kallsyms && wc -c /proc/kallsyms && cat /proc/mounts && "
    b"ls /run/udev/data && cat /run/sync-daemon.pid && echo; echo GUEST_RC=$?\n"
)


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def events(log, markers):
    # Timestamp the final byte of each marker even when split across reads.
    tail = b""
    found = {}
    with log.open() as stream:
        next(stream)
        for line in stream:
            ns, data = json.loads(line)
            tail = ANSI.sub(b"", tail + base64.b64decode(data)).replace(b"\r", b"")
            for name, marker in markers.items():
                if name not in found and marker in tail:
                    found[name] = ns
            tail = tail[-256:]
    require(found.keys() == markers.keys(), str(markers.keys() - found.keys()))
    return found


def boot(kernel, log, kind):
    VM.kernel = kernel
    with tempfile.TemporaryDirectory(dir=CACHE) as temp:
        td = Path(temp)
        disk = td / "root.ext4"
        if kind in ("card", "standby"):
            # Preserve the original bytes, including the pre-existing deleted
            # inode warning. No fsck repair, no modification of the real card.
            snapshot, expected = (
                ("standby.ext4", STANDBY_HASH) if kind == "standby" else ("inserted.ext4", CARD_HASH)
            )
            shutil.copyfile(CACHE / snapshot, disk)
            require(digest(disk) == expected, "unexpected card snapshot")
        else:
            source = next((ROOT / ".local/private-cards").glob("*/r09-link01/aka-wifi.img"))
            rootfs(source, disk)
            require(digest(disk) == ROOT_HASH, "unexpected root filesystem")
        command = HELLO + CHECK
        if kind == "probe":
            for name in ("probe", "vec", "csr"):
                write_checked(td, "/root/" + name, (CACHE / name).read_bytes(), 0o755)
            command = HELLO + PROBE
        if kind == "auto":
            mode = "/root/phase2-inbox/race.mode"
            fs(td, "rm " + mode, write=True)
            write_checked(td, mode, b"auto", 0o600)
            command = HELLO + b"sleep 7; cat /root/phase2-inbox/race.log; echo GUEST_RC=$?\n"
        if kind == "standby":
            command = HELLO + CHECK.replace(
                b"echo GUEST_RC=$?",
                (
                    b'(cd /root/phase2-inbox && test "$(cat race.mode)" = manual '
                    b'&& test "$(cat race.count)" = 22 && test ! -s race.log && echo STILL_IDLE); echo GUEST_RC=$?'
                ),
            )
        if kind not in ("card", "standby"):
            run(td, "e2fsck", "-fn", "root.ext4")
        disk.rename(td / "disk.img")
        with log.open("x") as out:
            recorder = Recorder(
                out,
                "QEMU virt C906, no NIC/USB/TPU",
                case=kind,
                kernel_sha256=digest(kernel),
                disk_sha256=digest(td / "disk.img"),
            )
            run_terminal(VM, td, recorder, command, cpu="c906fdv")
    return measure(log)


def measure(log):
    info, raw = analyze(log)
    lines = ANSI.sub(b"", raw).replace(b"\r", b"")
    require(b"\nGUEST_RC=0\n" in lines and b"panicked" not in lines, "guest failure")
    require(
        lines.count(b"P2_START R09") == 1 and lines.count(b"P2_DEBUG_READY R09") == 1,
        "startup hook did not complete exactly once",
    )
    require(b"P2_WIFI_CHECK_OK" in lines and b"P2_WIFI_WAIT bind" in lines, "missing Wi-Fi listener retry")
    kind = info["case"]
    if kind == "standby":
        require(
            b"\nSTILL_IDLE\n" in lines and b"R09_UART" not in lines and b"LOADER_RETRY" not in lines,
            "standby altered the run counter/log or entered a movement path",
        )
    markers = {
        "answer": b"\nP2_ANSWER\n",
        "hook": b"P2_START R09",
        "service": b"P2_WIFI_CHECK_OK",
        "bind": b"P2_WIFI_WAIT bind",
    }
    if kind in ("auto", "card"):
        trial = b"00000023" if kind == "card" else b"00000001"
        require(
            lines.count(b"[R09] TRIAL race boot-" + trial + b" ") == 1
            and b"R09_ERROR missing /dev/cvi-tpu0" in lines,
            "automatic mode did not fail safely on absent TPU",
        )
        require(
            lines.count(b"R09_UART servo=1 bucket=1") == 1 and b"R09_MANUAL" not in lines,
            "wrong number of automatic runs",
        )
        markers["controller"] = b"[R09] R09_ERROR missing /dev/cvi-tpu0"
        markers["trial"] = b"[R09] TRIAL race boot-" + trial
    else:
        require(lines.count(b"R09_MANUAL") == 1 and b"TRIAL race" not in lines, "not manual")
    if kind in ("manual", "card", "standby"):
        configs = re.findall(rb"(?m)^R09_CONFIG model=7 .*", lines)
        require(len(configs) == 4 and len(set(configs)) == 1, "controller checks did not agree")
        markers.update(begin=b"\nBENCH_BEGIN\n", end=b"\nBENCH_END\n")
    ns = events(log, markers)
    row = dict(
        log=log.name,
        kernel=info["kernel_sha256"],
        case=kind,
        launch_shell_ms=info["shell_ns"] / 1e6,
        shell_ms=(info["shell_ns"] - info["kernel_ns"]) / 1e6,
        **{k + "_ms": (t - info["kernel_ns"]) / 1e6 for k, t in ns.items()},
    )
    if kind in ("manual", "card", "standby"):
        require(ns["bind"] < ns["begin"], "benchmark overlapped service startup")
        row["four_exec_ms"] = (ns["end"] - ns["begin"]) / 1e6
        row["free_kib"] = int(re.search(rb"MemFree:\s+(\d+)", lines)[1])
        row["diskstats"] = re.search(rb"(?m)^\s*\d+\s+\d+ vda .*", lines)[0].strip().decode()
    if kind == "probe":
        row["io"] = check_transcript(raw)
        for test in ("VEC23", "CSR26"):
            cases = re.findall(
                test.encode() + rb" mode=\d threads=\d n=(\d+) wrong=(\d+) length=(\d+) bytes=(\d+)", lines
            )
            require(len(cases) == 6 and sum(int(x[0]) for x in cases) == 1920, "probe incomplete")
            row[test] = [sum(int(x[i]) for x in cases) for i in range(4)]
        for node in [b"c226:0", b"c29:0"] + [b"c13:%d" % n for n in range(64, 72)]:
            require(node in lines, "missing device marker")
        require(int(re.search(rb"(?m)^ *(\d+) +/proc/kallsyms$", lines)[1]) > 100000, "empty symbol table")
        row["run_tmpfs"] = b"tmpfs /run tmpfs" in lines
        row["noatime"] = b"/ ext4 rw,noatime" in lines
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--kind", choices=("manual", "probe", "auto", "card", "standby"), default="manual")
    parser.add_argument("--pairs", type=int, default=1)
    parser.add_argument("--kernel", type=Path, help="run just this kernel")
    args = parser.parse_args()
    require(args.pairs > 0, "expected one or more pairs")
    os.umask(0o077)
    args.output.mkdir(parents=True)
    kernels = [args.kernel] if args.kernel else [CACHE / "reference.bin", CACHE / "fast.bin"]
    rows = []
    for n in range(args.pairs):
        for kernel in kernels[:: 1 if n % 2 == 0 else -1]:
            log = args.output / f"{n:02}-{kernel.stem}.jsonl"
            row = boot(kernel, log, args.kind)
            print(json.dumps(row), flush=True)
            rows.append(row)
            (args.output / "runs.json").write_text(json.dumps(rows, indent=2) + "\n")
    for kernel in kernels:
        subset = [r for r in rows if r["kernel"] == digest(kernel)]
        print(
            kernel.name,
            {k: round(median(r[k] for r in subset), 3) for k in subset[0] if k.endswith(("_ms", "_kib"))},
        )
        if kernel.name == "fast.bin":
            require(
                all(max(r["shell_ms"], r["answer_ms"]) < 5000 for r in subset),
                "candidate missed the 5 second VM budget",
            )
            if args.kind == "probe":
                require(
                    all(
                        r["run_tmpfs"] and r["noatime"] and r["VEC23"] == r["CSR26"] == [1920, 0, 0, 0]
                        for r in subset
                    ),
                    "candidate failed regression tests",
                )


if __name__ == "__main__":
    main()
