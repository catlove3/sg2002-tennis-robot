"""Validate every replay pair and report ten-ball results for the two builds."""

from collections import Counter
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sys

from compare_retest import hashes
from summary import DECISION, HERE, aggregate, compare, key, read, save, validate

REPEAT = "e15366276b913e18061bb94bb75d2b2460e10e0213eca473143dd76453b842a3"


def check_builds(src):
    assert (src / "status").read_text().strip() == "0"
    manifest = hashes(src / "run.sha256")
    for path in [DECISION / "bench/Decision.json", *(HERE / f for f in (
        "prepare.py", "run.sh", "review.sh", "card_profile.py", "stride.rs"
    ))]:
        assert sha256(path.read_bytes()).hexdigest() == manifest[path.name], path
    for slot in ("candidate", "review"):
        expected = hashes(HERE.parent / slot / "src.sha256")
        assert hashes(src / f"{slot}.sha256") == {
            name[5:]: h for name, h in expected.items() if name.startswith("core/src/")
        }
    with gzip.open(src / "installed-repeat360.csv.gz") as f:
        assert sha256(f.read()).hexdigest() == REPEAT, "previous retest did not reproduce"


def stats(rows):
    counts = Counter(r["outcome"] for r in rows)
    return {
        **aggregate(rows),
        "contact_stage5": sum(r["stage"] == "5" and int(r["contact"]) > 0 for r in rows),
        "miss_grip": counts["miss_grip"],
        "miss_release": counts["miss_release"],
    }


def report(src, dest):
    if not __debug__:
        raise RuntimeError("Run with assertions enabled")
    check_builds(src)
    charts = json.loads((DECISION / "bench/Decision.json").read_text())["charts"]
    policies = ("installed", "proposed")
    seen, samples = set(), {}
    for batch, n, modes in (
        ("repeat", 64, ["360"]),
        ("fresh", 128, ["360", "480", "cap", "fixed", "feedback"]),
        ("second", 128, ["360", "cap", "fixed", "feedback"]),
    ):
        scenes = read(src / f"input-{batch}.csv.gz")
        seeds = {r["seed"] for r in scenes}
        assert len(seeds) == len(scenes) == n * 8 and not seeds.intersection(seen)
        seen.update(seeds)
        expected = {
            (r["seed"], r["field"], r["group"], r["episode"], Path(c["chart"]).stem, str(c["slot"] % 4))
            for r in scenes for c in charts if str(c["field"]) == r["field"]
        }
        assert len(expected) == n * 32
        for mode in modes:
            name = batch + mode
            assert read(src / f"input-{name}.csv.gz") == scenes
            samples[name] = {}
            for policy in policies:
                # The proposed run with feedback is already the capped candidate.
                trial = batch + "cap" if mode == "feedback" and policy == "proposed" else name
                rows = read(src / f"{policy}-{trial}.csv.gz")
                validate(rows, expected, None)
                samples[name][policy] = rows
    for mode in ("360", "cap", "fixed", "feedback"):
        samples["new" + mode] = {
            p: samples["fresh" + mode][p] + samples["second" + mode][p] for p in policies
        }
    totals, pairs = [], []
    for sample, runs in samples.items():
        for group in ("all", "15109", "15109_combined"):
            subset = {}
            for policy, rows in runs.items():
                filtered = [r for r in rows if group == "all" or (
                    r["route"] == "15109" and (group == "15109" or r["group"] == "combined")
                )]
                assert len(rows) == len(filtered) * {"all": 1, "15109": 8, "15109_combined": 32}[group]
                totals.append(dict(sample=sample, route=group, policy=policy, **stats(filtered)))
                subset[policy] = filtered
            pairs.append(dict(sample=sample, route=group, **compare(subset["installed"], subset["proposed"])))
    save(dest / "review.csv", totals)
    save(dest / "review_pairs.csv", pairs)


if __name__ == "__main__":
    report(Path(sys.argv[1]), Path(sys.argv[2]))
