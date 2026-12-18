"""Alternate the unchanged reference and instrumented C906 with the same disposable system."""

import json
import os
from pathlib import Path
import shutil
import tempfile

import bench as b
import report


def main():
    os.umask(0o077)
    out = b.CACHE / "clock-kernel"
    files = out / "paired"
    files.mkdir()
    image = out / "after.ext4"
    target = json.loads((out / "staged.json").read_text())["new_root"]
    b.require(b.digest(image) == target, "changed image")
    shutil.copyfile(b.CACHE / "reference.bin", out / "reference.bin")
    report.CACHE = out
    for n in range(4):
        for name in ["reference", "fast"][:: 1 if n % 2 == 0 else -1]:
            vm = b.VM
            vm.kernel = out / (name + ".bin")
            log = files / f"{n:02}-{name}.jsonl"
            with tempfile.TemporaryDirectory(dir=out) as td:
                d = Path(td)
                shutil.copyfile(image, d / "disk.img")
                cmd = b.HELLO + b.CHECK.replace(
                    b"echo GUEST_RC=$?",
                    (
                        b'(cd /root/phase2-inbox && test "$(cat race.mode)" = manual '
                        b'&& test "$(cat race.count)" = 22 && test -s .tls/prelim.pub '
                        b"&& test ! -s race.log && echo STILL_IDLE); echo GUEST_RC=$?"
                    ),
                )
                with log.open("x") as f:
                    rec = b.Recorder(
                        f,
                        "C906 QEMU timed version",
                        case="standby",
                        kernel_sha256=b.digest(vm.kernel),
                        disk_sha256=target,
                    )
                    b.run_terminal(vm, d, rec, cmd, cpu="c906fdv")
            row = b.measure(log)
            print(name, row["shell_ms"], row["answer_ms"], flush=True)
    stats = report.summary(files)
    for name, table in stats.items():
        print(name, table["medians"])
    (out / "benchmark.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    main()
