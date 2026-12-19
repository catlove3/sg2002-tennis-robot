"""Read fixed boot counters through the paired R09 status check. Never send a run, mode or update request."""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import re
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "prelim"))
from pit import CARD, Connection, require, state  # noqa: E402
from release import version  # noqa: E402
from boot_times import display, parse  # noqa: E402

# Pin the installed controller independently of future candidate builds.
TARGET = "ef7efeb6c0dd4db4f66f375d0e7d8beed39791aa087401decfb4cc8f64e211b9"
LOGS = CARD / "r09-trials"


def inspect(c):
    before = state(c, False)
    key, count, mode, _ = before
    require(mode == "manual", "非待机模式，未发诊断请求")
    revision, base = version(c)
    print("已配对", mode, count, base, flush=True)
    require(base == TARGET, "车上程序与 12 月 19 日仅返桶直道提速版不一致")
    # Desktop P maps to U on the wire. The program prints timing first, then
    # uses the existing chassis GET_STATUS and servo position queries only.
    text = c.request("U", key)
    lines = [
        s for s in text.splitlines() if s.startswith(("R09_CLOCK ", "R09_BOOT ", "R09_STAGES ", "R09_SHELL "))
    ]
    print(*lines, sep="\n", flush=True)
    require(state(c, False) == before and version(c) == (revision, base), "程序、模式、参数或轮次改变")
    return dict(
        app_sha256=base,
        revision=revision,
        mode=mode,
        count=count,
        raw=lines,
        motion_requested=False,
        unchanged_state=True,
        **parse(text),
    )


def verify_cost(c):
    """Time the same read-only check invoked by slots::recover, after boot."""
    before = state(c, False)
    require(before[2] == "manual", "非待机模式，未发请求")
    revision, base = version(c)
    require(base == TARGET, "车上程序与 12 月 19 日仅返桶直道提速版不一致")
    info = c.request("S")
    m = re.search(r"(?m)^selected=([0-9a-f]{64})$", info)
    require(m and "versions=" + m[1] in info.splitlines(), "配对程序不唯一")
    report = {"status_ms": [], "validation_ms": [], "mode": before[2], "count": before[1]}
    for op in "SCSCS":
        start = time.monotonic_ns()
        value = c.request("C", m[1]) if op == "C" else c.request("S")
        ms = round((time.monotonic_ns() - start) / 1e6, 3)
        require(value == (f"checked={m[1]}\n" if op == "C" else info), "回读不匹配")
        report["validation_ms" if op == "C" else "status_ms"].append(ms)
        print(op, ms, "ms", flush=True)
    require(state(c, False) == before and version(c) == (revision, base), "诊断后状态变化")
    return dict(report, unchanged_state=True, motion_requested=False, app_sha256=base)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-cost", action="store_true")
    args = parser.parse_args()
    os.umask(0o077)
    now = datetime.now().astimezone()
    LOGS.mkdir(mode=0o700, exist_ok=True)
    c = Connection(CARD / "wifi02/pc")
    if args.verify_cost:
        report = verify_cost(c)
        suffix = "-validation.json"
    else:
        report = inspect(c)
        display(report)
        suffix = "-timing.json"
    report["date"] = now.isoformat()
    file = LOGS / (now.strftime("%Y%m%d-%H%M%S-%f") + suffix)
    with file.open("x") as f:
        json.dump(report, f, indent=2)
        f.write("\n")
    print(file.name)


if __name__ == "__main__":
    try:
        main()
    except (OSError, EOFError, ValueError) as exc:
        sys.exit(str(exc))
