"""Check pairings and judge output, then build the compact development reports."""

from collections import Counter
import csv
import gzip
import hashlib
import json
from pathlib import Path
from statistics import mean
import sys

HERE = Path(__file__).resolve().parent
DECISION = HERE.parents[1] / "B07/kalman/decision"
MAIN = ("baseline", "filtered", "preopen", "quick")
MORE = ("oldjaw", "nogap", "tolerance", "drive_old", "drive_new", "drive_mix")
KEY = ("seed", "field", "group", "episode", "route", "side")


def key(row):
    return tuple(row[k] for k in KEY)


def read(path):
    with gzip.open(path, "rt") as f:
        return list(csv.DictReader(f))


def validate(rows, expected, archive):
    assert len(rows) == len(expected) and {key(r) for r in rows} == expected
    for r in rows:
        assert r["disagree"] == "0" and float(r["dt_max"]) < 1e-8
        hits = [float(r[f"hit{i}"]) for i in range(1, 11)]
        assert sum(0 < t < 90 for t in hits) == int(r["score"])
        assert (float(r["ten"]) > 0) == (r["outcome"] == "none") == (hits[-1] > 0)
        if hits[-1] > 0:
            assert hits[-1] == float(r["ten"]) and int(r["checks"]) == 10
        if archive is not None:
            for name in ("outcome", "arm", "contact", "ten"):
                assert r[name] == archive[key(r)]["new_" + name], (key(r), name)


def aggregate(rows):
    times = [float(r["ten"]) for r in rows if float(r["ten"]) > 0]
    counts = Counter(r["outcome"] for r in rows)
    return {
        "n": len(rows),
        "ten": len(times),
        "ten_lt90": sum(t < 90 for t in times),
        "ten_lt120": sum(t < 120 for t in times),
        "mean_score90": round(mean(int(r["score"]) for r in rows), 4),
        "mean_ten_s": round(mean(times), 4) if times else "",
        "contact": sum(int(r["contact"]) > 0 for r in rows),
        "first_no_jaw": sum(r["outcome"] == "no_jaw" and r["stage"] == "0" for r in rows),
        **{name: counts[name] for name in ("no_jaw", "unconfirmed", "no_rim", "driver_4", "driver_5")},
    }


def compare(first, second):
    a = {key(r): float(r["ten"]) for r in first if float(r["ten"]) > 0}
    b = {key(r): float(r["ten"]) for r in second if float(r["ten"]) > 0}
    both = a.keys() & b.keys()
    return {
        "both": len(both),
        "only_first": len(a) - len(both),
        "only_second": len(b) - len(both),
        "second_minus_first_s": round(mean(b[k] - a[k] for k in both), 4) if both else "",
    }


def save(path, records):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=records[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def main(src, dest):
    if not __debug__:
        raise RuntimeError("Run with assertions enabled")
    assert (src / "status").read_text().strip() == "0"
    hashes = {
        name: digest
        for digest, name in (line.split() for line in (src / "run.sha256").read_text().splitlines())
    }
    for path in (HERE / "run.sh", HERE / "prepare.py", HERE / "stride.rs", DECISION / "bench/Decision.json"):
        assert hashlib.sha256(path.read_bytes()).hexdigest() == hashes[path.name], path
    with (DECISION / "ten/paired.csv").open() as f:
        archive = {key(r): r for r in csv.DictReader(f)}
    assert len(archive) == 256
    decision = json.loads((DECISION / "bench/Decision.json").read_text())
    # Slots span both fields. The simulator numbers sides 0..3 within each field.
    charts = {(str(c["field"]), str(c["slot"] % 4)): Path(c["chart"]).stem for c in decision["charts"]}
    assert charts["1", "1"] == "15109"
    results, pairs = [], []
    for sample in ("original", "extra", "fixed360", "fixed480"):
        inputs = read(src / f"input-{sample}.csv.gz")
        if sample.startswith("fixed"):
            assert inputs == read(src / "input-extra.csv.gz")
        assert len(inputs) == len({r["seed"] for r in inputs}) == (64 if sample == "original" else 512)
        expected = {
            key(dict(r, route=route, side=side))
            for r in inputs
            for (field, side), route in charts.items()
            if field == r["field"]
        }
        assert len(expected) == 4 * len(inputs)
        if sample == "original":
            assert expected == archive.keys()
        policies = ("historical",) + MAIN if sample == "original" else MAIN + MORE
        data = {}
        for policy in policies:
            rows = read(src / f"{policy}-{sample}.csv.gz")
            validate(rows, expected, archive if policy == "historical" else None)
            data[policy] = rows
        for route in ("all", "15109"):
            group = {
                p: [r for r in rows if route == "all" or r["route"] == route] for p, rows in data.items()
            }
            for p, rows in group.items():
                results.append(dict(sample=sample, route=route, policy=p, **aggregate(rows)))
            for a, b in (
                ("baseline", "filtered"),
                ("filtered", "preopen"),
                ("baseline", "quick"),
                ("baseline", "drive_old"),
                ("filtered", "drive_new"),
                ("drive_old", "quick"),
                ("filtered", "oldjaw"),
                ("filtered", "nogap"),
                ("filtered", "tolerance"),
                ("drive_old", "drive_mix"),
            ):
                if b in group and a in group:
                    pairs.append(
                        dict(sample=sample, route=route, first=a, second=b, **compare(group[a], group[b]))
                    )
    dest.mkdir(exist_ok=True, parents=True)
    save(dest / "results.csv", results)
    save(dest / "pairs.csv", pairs)
    print(
        f"Checked {sum(r['n'] for r in results if r['route'] == 'all')} runs, including {len(archive)} archived runs"
    )


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
