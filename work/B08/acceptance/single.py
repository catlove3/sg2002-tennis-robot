"""Verify the opt-in one-ball path against fresh executable output and saved full detections."""

from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import sys

from eval_bench import evaluate_predictions
from pipeline import run_batch, load_rows


def pick(rec, policy):
    b, s = rec["pred_xyxy"], rec["pred_score"]
    if not b:
        return rec
    assert all(a >= c for a, c in zip(s, s[1:]))
    i = (
        0
        if policy == "score"
        else max(range(len(s)), key=lambda j: ((b[j][2] - b[j][0]) * (b[j][3] - b[j][1]), j))
    )
    return dict(rec, pred_xyxy=[b[i]], pred_score=[s[i]])


def counts(rows):
    d = evaluate_predictions(rows)
    return [d[k] for k in ("n_imgs", "n_gt", "TP@0.5", "FP@0.5", "neg_fp_imgs")]


def main(index):
    exe = Path("target/debug/examples/b08_frame")
    meta = json.loads(Path(f"cache/{index}/meta.json").read_text())
    model = Path(meta["model"])
    saved = json.loads(Path(f"cache/diagnose-{index}.json").read_text())
    assert saved["info"]["sha256"] == meta["sha256"] == hashlib.sha256(model.read_bytes()).hexdigest()
    rows, states = load_rows()
    rows += json.loads(Path("cache/stress.json").read_text())
    subset = []
    for r in rows:
        if r["suite"] in ("tenniroll_test", "oi_ood"):
            continue
        if r["id"] in states:
            if states[r["id"]] != "free":
                continue
            r["suite"] += "_free"
        subset.append(r)
    assert len(subset) == 899
    actual = defaultdict(list)
    n = int(os.environ["SLURM_CPUS_PER_TASK"])
    with ThreadPoolExecutor(n) as pool:
        futures = [pool.submit(run_batch, exe, model, "raw-single", subset[i::n]) for i in range(n)]
        for i, f in enumerate(futures):
            for row, rec in zip(subset[i::n], f.result(), strict=True):
                assert len(rec["pred_score"]) <= 1
                actual[row["suite"]].append(rec)
    info = dict(
        index=index,
        job=os.environ["SLURM_JOB_ID"],
        sha256=meta["sha256"],
        exe_sha256=hashlib.sha256(exe.read_bytes()).hexdigest(),
        frames=len(subset),
    )
    for name, records in actual.items():
        prev = saved["results"][name]
        highest = [pick(r, "score") for r in prev]

        # Compare full prediction multisets. Worker sharding changes the order.
        def canonical(items):
            return sorted(json.dumps(r, sort_keys=True) for r in items)

        assert canonical(records) == canonical(highest), name
        info[name] = dict(
            full=counts(prev), largest=counts([pick(r, "largest") for r in prev]), score=counts(records)
        )
        print(name, info[name])
    Path(f"evidence/single-{index}.json").write_text(json.dumps(info, indent=2) + "\n")
    print("PASS single", index)


if __name__ == "__main__":
    main(int(sys.argv[1]))
