"""Verify that adding trace events did not change a single simulated command or outcome."""

from collections import Counter
from pathlib import Path
import sys

from summary import aggregate, key, read, save, validate


def main(reference, study, dest):
    stats, counts = [], []
    for sample in ("fixed360", "extra", "fixed480"):
        base = read(reference / f"filtered-{sample}.csv.gz")
        expected = {key(r) for r in base}
        assert len(expected) == 2048
        for policy in ("bearing", "steer", "feed", "observed"):
            rows = read(study / f"case_{policy}-{sample}.csv.gz")
            validate(rows, expected, None)
            if policy == "observed":
                for row, old in zip(rows, base, strict=True):
                    assert {k: v for k, v in row.items() if k != "jaw_trace"} == old
            for route in ("15109", "all"):
                group = [r for r in rows if route == "all" or r["route"] == route]
                stats.append(dict(sample=sample, route=route, policy=policy, **aggregate(group)))
                if policy != "observed":
                    continue
                traces = [r["jaw_trace"] for r in group if r["outcome"] == "no_jaw"]
                frames = Counter(c for t in traces for c in t if c.islower())
                counts.append(
                    dict(
                        sample=sample,
                        route=route,
                        failed=len(traces),
                        moving_ge9=sum(t.count("m") >= 9 for t in traces),
                        moving_ge9_last_aligned=sum(t.count("m") >= 9 and t.endswith("h") for t in traces),
                        reached_feed=sum("F" in t for t in traces),
                        frames=frames.total(),
                        moving=frames["m"],
                        aligned=frames["h"],
                        no_box=frames["n"],
                        ambiguous_or_distant=frames["a"],
                        edge=frames["e"],
                        unmatched=frames["x"],
                        high_sigma=frames["s"],
                        disagreement=sum(frames[c] for c in "pvd"),
                        can_trim=frames["t"],
                        outside_trim=frames["r"],
                    )
                )
    save(dest / "isolation.csv", stats)
    save(dest / "reasons.csv", counts)


if __name__ == "__main__":
    main(*(Path(p) for p in sys.argv[1:]))
