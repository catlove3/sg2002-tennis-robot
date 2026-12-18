"""Check paired runs from retest.sh against the development controls and the built application."""

import hashlib
from pathlib import Path
import sys

from summary import HERE, aggregate, key, read, save, validate


def hashes(path):
    return {name: h for h, name in (line.split() for line in path.read_text().splitlines())}


def compare(src, reference, manifest, dest):
    assert (src / "status").read_text().strip() == "0"
    run = hashes(src / "run.sha256")
    for f in ("retest.sh", "prepare.py", "run.sh", "stride.rs"):
        assert run[f] == hashlib.sha256((HERE / f).read_bytes()).hexdigest()
    assert hashes(src / "core.sha256") == {
        name.removeprefix("core/"): h for name, h in hashes(manifest).items() if name.startswith("core/src/")
    }
    stats = []
    seen = set()
    for sample in ("fixed360", "fresh360", "repeat360", "fresh480", "fresh_lens"):
        scenes = read(src / f"input-{sample}.csv.gz")
        seeds = {r["seed"] for r in scenes}
        assert len(scenes) == len(seeds) == 512
        if sample in ("fixed360", "fresh360", "repeat360"):
            assert not seeds.intersection(seen)
            seen.update(seeds)
        else:
            assert scenes == read(src / "input-fresh360.csv.gz")
        expected = {key(r) for r in read(src / f"baseline-{sample}.csv.gz")}
        assert len(expected) == 2048
        assert {k[0] for k in expected} == seeds
        for p in ("baseline", "filtered", "revised", "normal_brake"):
            path = f"{p}-{sample}.csv.gz"
            rows = read(src / path)
            validate(rows, expected, None)
            if sample == "fixed360" and p in ("baseline", "filtered"):
                assert rows == read(reference / path)
            route = [r for r in rows if r["field"] == "1" and r["side"] == "1" and r["route"] == "15109"]
            assert len(route) == 256
            for label, group in (
                ("all", rows),
                ("15109", route),
                ("15109_combined", [r for r in route if r["group"] == "combined"]),
            ):
                stats.append(dict(sample=sample, route=label, policy=p, **aggregate(group)))
    save(dest / "retest.csv", stats)


if __name__ == "__main__":
    compare(*(Path(p) for p in sys.argv[1:]))
