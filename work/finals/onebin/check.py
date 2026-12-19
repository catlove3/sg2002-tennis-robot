"""Validate the single left bucket build relative to the installed two-bucket program."""

import csv
from hashlib import sha256
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from work.finals import check_review  # noqa: E402
from work.finals.check_candidate import hashes, require  # noqa: E402

BASE = check_review.REVIEW
DATA = check_review.DECISION / "core/data"
ENTRY = "app/src/robot/prelim/release.rs"


def verify():
    check_review.verify()
    old, new = (hashes(folder / "src.sha256") for folder in (BASE, HERE))
    require(old.keys() == new.keys() and [p for p in new if old[p] != new[p]] == [ENTRY], "source drift")
    entry = (HERE / "release.rs").read_bytes()
    require(sha256(entry).hexdigest() == new[ENTRY], "wrong entry")
    split = entry.replace(b"Rule::Left;", b"Rule::Split;").replace(b'"33133.csv"', b'"15109.csv"')
    require(sha256(split).hexdigest() == old[ENTRY], "only rule and chart may change")
    for name in ("field1.map", "33133.csv"):
        require(sha256((DATA / name).read_bytes()).hexdigest() == new["core/data/" + name], name)
    with (DATA / "33133.csv").open() as chart:
        legs = list(csv.DictReader(chart))
    require(len(legs) == 20, "unexpected extra leg")
    picks = []
    for i, leg in enumerate(legs):
        require(leg["via"] == "0" and int(leg["seq"]) == 1 + i // 2, "wrong leg order")
        if i % 2:
            require(leg["phase"] == "drop" and leg["object"] == "0", "unexpected bucket")
        else:
            require(leg["phase"] == "pickup", "missing pickup")
            picks.append(int(leg["object"]))
    require(sorted(picks) == list(range(10)), "missing or repeated ball")

    manifest = hashes(HERE / "bin.sha256")
    require(set(manifest) == {"app.lock", "prelim"}, "wrong package")
    for name, digest in manifest.items():
        require(sha256((HERE / name).read_bytes()).hexdigest() == digest, "checksum " + name)
    require((HERE / "app.lock").read_bytes() == (BASE / "app.lock").read_bytes(), "dependencies changed")
    app = (HERE / "prelim").read_bytes()
    require(app[:7] == b"\x7fELF\x02\x01\x01" and app[18:20] == b"\xf3\0", "wrong target")
    require(b"/lib/ld-musl-riscv64-prelim-r09.so.1\0" in app, "wrong loader")
    require(app[-16:-8] == b"AKARSR09" and app[-8:] > (BASE / "prelim").read_bytes()[-8:], "revision")
    return manifest["prelim"]


if __name__ == "__main__":
    print("ONEBIN_OK field=1 rule=Left chart=33133.csv drops=10,0", verify())
