"""Run paired boots on disposable copies of the actual ten-ball candidate."""

import json
import os
import sys
from pathlib import Path

from stage import b, boot

if __name__ == "__main__":
    os.umask(0o077)
    job = b.CACHE / ("ten-" + sys.argv[1])
    b.require(job.resolve().parent == b.CACHE and job.is_dir(), "invalid job")
    info = json.loads((job / "offline.json").read_text())
    b.require(b.digest(job / "root.ext4") == info["new_root"], "changed image")
    runs = job / "paired"
    runs.mkdir()
    for n in range(4):
        for k in ["reference", "fast"][:: 1 if n % 2 == 0 else -1]:
            row = boot(job, str(Path("paired") / f"{n:02}-{k}"), k)
            b.require(row["controller"] == info["boot"]["controller"], "wrong controller")
            print(k, row["shell_ms"], row["answer_ms"], flush=True)
