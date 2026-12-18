"""Aggregate A/B timings or read a real boot from scripts/board-console.ps1."""

import argparse
import base64
import json
from pathlib import Path
from statistics import median
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from bootlog import ANSI, analyze
from starry_smoke import digest

CACHE = Path(__file__).resolve().parents[1] / ".local/fastboot"


def physical(path):
    info, raw = analyze(path)
    if info.get("receiver") != "windows-rx-only" or info.get("baud") != 115200:
        raise ValueError("expected a Windows hardware capture at 115200 baud")
    if info["start"] != "RISC-V64 SBI kernel entry." or info["end"] != "root@starry:/root # ":
        raise ValueError("unexpected boundaries")
    data = ANSI.sub(b"", raw).replace(b"\r", b"")
    if data.count(info["start"].encode()) != 1 or b"panicked at" in data:
        raise ValueError("reboot or panic, inspect the capture")
    # Never equate a USB serial receiver opening or the first received byte
    # with electrical power. These are separate observable milestones.
    first = None
    milestones = {
        "u_boot": b"U-Boot ",
        "fit_lz4": b"lz4 compressed",
        "hook": b"P2_START R09",
        "manual": b"R09_MANUAL",
        "wifi_check": b"P2_WIFI_CHECK_OK",
        "wifi_listener": b"P2_WIFI_READY ",
    }
    seen = {}
    tail = b""
    with path.open() as stream:
        next(stream)
        for ns, encoded in map(json.loads, stream):
            block = base64.b64decode(encoded)
            if first is None and block.strip(b"\x00\xff\r\n "):
                first = ns
            block = ANSI.sub(b"", tail + block).replace(b"\r", b"")
            for name, marker in milestones.items():
                if marker in block:
                    seen.setdefault(name, ns)
            tail = block[-256:]
    if first is None or first > info["kernel_ns"]:
        raise ValueError("no valid serial data before the kernel")
    candidate = b"Starry OS / Phase 2" in data
    before_shell = info["shell_ns"] - info["kernel_ns"]
    return {
        "capture_sha256": digest(path),
        "opened_utc": info["opened_utc"],
        "source": info["source"],
        "candidate_marker": candidate,
        "candidate_kernel_shell_under_5s": candidate and 0 < before_shell < 5_000_000_000,
        "first_serial_data_kernel_ms": round((info["kernel_ns"] - first) / 1e6, 3),
        "ms_from_first_serial_data": {name: round((ns - first) / 1e6, 3) for name, ns in seen.items()},
        "ms_from_kernel": {
            name: round((ns - info["kernel_ns"]) / 1e6, 3)
            for name, ns in seen.items()
            if ns >= info["kernel_ns"]
        },
        "kernel_shell_ms": round(info["kernel_to_shell_seconds"] * 1e3, 3),
        "first_serial_data_shell_ms": round((info["shell_ns"] - first) / 1e6, 3),
        "power_shell_ms": None,
        "r09_seen": b"P2_START R09" in data,
        "manual_seen": b"R09_MANUAL" in data,
        "automatic_seen": b"[R09] TRIAL race boot-" in data,
        "wifi_listener_seen": b"P2_WIFI_READY " in data,
    }


def summary(folder):
    from bench import measure

    samples = {"reference": [], "fast": []}
    for log in sorted(folder.glob("*.jsonl")):
        name = log.stem.split("-")[-1]
        row = measure(log)
        if name not in samples or row["kernel"] != digest(CACHE / (name + ".bin")):
            raise ValueError("wrong kernel in " + log.name)
        out = {k: round(v, 3) for k, v in row.items() if k.endswith(("_ms", "_kib"))}
        if "diskstats" in row:
            disk = row["diskstats"].split()
            out.update(read_requests=int(disk[3]), write_requests=int(disk[7]))
        for k, v in row.get("io", {}).items():
            if k.endswith("_ns"):
                out[k[:-3] + "_ms"] = round(v / 1e6, 3)
        if "VEC23" in row:
            out.update(vector_errors=row["VEC23"][1], csr_errors=row["CSR26"][1])
            if name == "fast" and not (
                row["VEC23"] == row["CSR26"] == [1920, 0, 0, 0] and row["run_tmpfs"] and row["noatime"]
            ):
                raise ValueError("failed candidate checks")
        if name == "fast" and max(row["shell_ms"], row["answer_ms"]) >= 5000:
            raise ValueError("candidate over budget")
        samples[name].append(dict(log=log.name, sha256=digest(log), **out))
    if not samples["fast"] or len(samples["fast"]) != len(samples["reference"]):
        raise ValueError("incomplete A/B samples")
    result = {}
    for name, group in samples.items():
        med = {
            key: round(median(r[key] for r in group), 3)
            for key, val in group[0].items()
            if isinstance(val, (float, int))
        }
        result[name] = dict(
            kernel_sha256=digest(CACHE / (name + ".bin")),
            medians=med,
            max_shell_ms=max(r["shell_ms"] for r in group),
            runs=group,
        )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", type=Path)
    parser.add_argument("folders", type=Path, nargs="*")
    args = parser.parse_args()
    if args.serial and not args.folders:
        result = physical(args.serial)
    elif args.folders and not args.serial:
        result = {d.name: summary(d) for d in args.folders}
    else:
        parser.error("supply A/B directories or --serial <jsonl>")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
