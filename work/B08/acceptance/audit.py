"""Check local labels and provenance, including crops and overlapping OI groups."""

from collections import Counter
import csv
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import re

from eval_bench import ROOT, WORK


@lru_cache(None)
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def images(path):
    return {digest(Path(x).resolve()) for x in path.read_text().splitlines() if x}


def jsonl(name):
    return [json.loads(x) for x in (ROOT / "runs" / name).read_text().splitlines()]


tr = ROOT / "data/tenniroll/Tennis_Dataset"
sets = {k: sorted((tr / k / "images").glob("*")) for k in ("train", "valid", "test")}
hashes = {k: {digest(x) for x in v} for k, v in sets.items()}
origins = {k: {x.name.split(".rf.")[0] for x in v} for k, v in sets.items()}
report = {"job": os.environ["SLURM_JOB_ID"], "TR": {}}
for split, paths in sets.items():
    labels = [x.parent.parent / "labels" / (x.stem + ".txt") for x in paths]
    report["TR"][split] = dict(
        images=len(paths),
        unique_sha256=len(hashes[split]),
        original_names=len(origins[split]),
        train_original_name_overlap=len(origins[split] & origins["train"]),
        boxes=sum(len(x.read_text().splitlines()) for x in labels),
        missing=sum(not x.exists() for x in labels),
    )
rows = jsonl("scenes.jsonl")
hf = [r for r in rows if r["group"] == "hf"]
hf2 = jsonl("scenes-heldout.jsonl")
extra = [r for r in jsonl("scenes-extra.jsonl") if r["state"] in ("positive", "negative")]
zoom = jsonl("scenes-zoom.jsonl")
oi = [r for r in rows if r["group"] == "oi"]
for rs in [hf, hf2, oi, extra, zoom]:
    assert all(digest((ROOT / r["image"]).resolve()) == r["sha256"] for r in rs)
    assert len(rs) == len({r["image"] for r in rs})
for group, rs in (("hf", hf), ("hf180", hf2)):
    report[group] = dict(states=Counter(r["state"] for r in rs), n=len(rs))


def episodes(rs):
    return {re.sub(r"c[0-9]+(?=e)|p[0-9]+$", "", Path(r["image"]).stem) for r in rs}


report["hf_episodes"] = [len(episodes(hf)), len(episodes(hf2)), len(episodes(hf) & episodes(hf2))]
roots = {r["parent_sha256"] for r in zoom}
parents = {}
with (ROOT / "runs/zoom/crops.csv").open() as f:
    for r in csv.DictReader(f):
        parents[r["sha256"]] = r["parent_sha256"]
assert all(parents[r["sha256"]] == r["parent_sha256"] for r in zoom)
report["zoom_valid"] = dict(
    parents=len(roots),
    from_tr_valid=len(roots & hashes["valid"]),
    from_tr_test=len(roots & hashes["test"]),
    from_tr_train=len(roots & hashes["train"]),
)
groups = {
    "tr_test": hashes["test"],
    "tr_valid": hashes["valid"],
    "hf": {r["sha256"] for r in hf + hf2},
    "oi": {r["sha256"] for r in oi},
    "zoom": {r["sha256"] for r in zoom},
    "zoom_parents": roots,
}
report["overlap"] = {}
for n, base in [(1, "b5_p2slim_hard_640"), (4, "b6_pure_int8_nopsa_640"), (7, "b7_pureint8_p2_640")]:
    orig = WORK / "runs" / base
    ckpt = orig / "fit/weights/best.pt"
    info = json.loads((orig / "done.json").read_text())
    tune = json.loads(Path(f"near{n}/tune.json").read_text())
    assert digest(ckpt) == tune["init_sha256"]
    for tag, path in [("base", orig / "train_combined.txt"), ("near", Path(f"near{n}/train.txt"))]:
        raw = images(path)
        used = raw | {parents[x] for x in raw if x in parents}
        overlaps = {k: len(v & used) for k, v in groups.items()}
        report["overlap"][tag + str(n)] = dict(
            sha256=digest(path),
            unique_images=len(raw),
            base_job=info["slurm_job_id"],
            overlaps=overlaps,
            oi_extra_in_training=len(raw & {r["sha256"] for r in extra}),
            oi_extra_count=len(extra),
        )
        assert not any(overlaps.values()), overlaps
    calib = {v[1] for v in json.loads(Path(f"near{n}-cal/inputs.json").read_text())}
    used = calib | {parents[x] for x in calib if x in parents}
    report["overlap"]["cal" + str(n)] = {k: len(v & used) for k, v in groups.items()}
    assert not any(report["overlap"]["cal" + str(n)].values())
print(json.dumps(report, indent=2))
Path("evidence/splits.json").write_text(json.dumps(report, indent=2) + "\n")
