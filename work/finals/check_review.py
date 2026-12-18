"""Verify the local ten-ball review package against the installed baseline."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from work.finals import check_candidate as baseline  # noqa: E402
from work.finals.check_candidate import hashes, require  # noqa: E402

INSTALLED = HERE / "candidate"
REVIEW = HERE / "review"
DECISION = HERE.parent / "B07/kalman/decision"


def verify():
    old = hashes(INSTALLED / "src.sha256")
    new = hashes(REVIEW / "src.sha256")
    expected = {f"core/src/{name}.rs" for name in ("coast", "control", "grasp", "tracking_tests", "verified")}
    expected.add("app/src/robot/prelim/finals.rs")
    changed = {k for k in old.keys() | new.keys() if old.get(k) != new.get(k)}
    require(old.keys() == new.keys() and changed == expected, "unexpected source changes")
    for name, digest in new.items():
        if name == "app/src/robot/prelim/finals.rs":
            source = HERE / "finals.rs"
        elif name == "core/src/arm.rs":
            source = DECISION / "ten/arm.rs"
        elif name.startswith("core/"):
            source = DECISION / name
        else:
            continue
        require(sha256(source.read_bytes()).hexdigest() == digest, "stale source " + name)
    install = json.loads((INSTALLED / "install.json").read_text())
    prior = (INSTALLED / "prelim").read_bytes()
    require(sha256(prior).hexdigest() == install["app_sha256"], "installed package mismatch")
    require((INSTALLED / "app.lock").read_bytes() == (REVIEW / "app.lock").read_bytes(), "dependency change")
    manifest = hashes(REVIEW / "bin.sha256")
    require(set(manifest) == {"prelim", "app.lock"}, "invalid package")
    for name, digest in manifest.items():
        require(sha256((REVIEW / name).read_bytes()).hexdigest() == digest, "checksum " + name)
    app = (REVIEW / "prelim").read_bytes()
    require(app[:7] == b"\x7fELF\x02\x01\x01" and app[18:20] == b"\xf3\0", "wrong target")
    require(b"/lib/ld-musl-riscv64-prelim-r09.so.1\0" in app, "wrong loader")
    require(app[-16:-8] == b"AKARSR09" and app[-8:] > prior[-8:], "invalid revision")
    return manifest["prelim"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", action="store_true", help="use the private local snapshot and cached kernel")
    args = parser.parse_args()
    os.umask(0o077)
    digest = verify()
    if args.qemu:
        baseline.CANDIDATE = REVIEW
        baseline.boots(digest)
    print("REVIEW_OK", digest)
