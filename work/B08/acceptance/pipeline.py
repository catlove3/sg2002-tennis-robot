"""Evaluate the isolated akars executable, including its JPEG->I422 camera fixture."""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import subprocess

from eval_bench import ROOT, evaluate_predictions


def run_batch(exe, model, mode, rows):
    paths = [row["id"] for row in rows]
    proc = subprocess.run([exe, mode, model, *paths], capture_output=True, text=True)
    if proc.returncode:
        raise RuntimeError(proc.stderr[-1500:])
    lines = [line.split() for line in proc.stdout.splitlines() if line.startswith("B08 ")]
    if len(lines) != len(rows):
        raise RuntimeError(f"incomplete frame output: {proc.stdout[-500:]}")
    results = []
    for j, (fields, r) in enumerate(zip(lines, rows, strict=True)):
        if int(fields[1]) != j or len(fields) != 3 + 5 * int(fields[2]):
            raise ValueError("malformed detection record")
        w, h = r["width"], r["height"]
        s = min(640 / w, 480 / h)
        nw, nh = max(1, int(w * s)), max(1, int(h * s))
        left, top = (640 - nw) // 2, (480 - nh) // 2
        gt = [
            [left + x * nw / w, top + y * nh / h, left + xx * nw / w, top + yy * nh / h]
            for x, y, xx, yy in r["gt_xyxy"]
        ]
        boxes, scores = [], []
        for p in range(3, len(fields), 5):
            x, y, bw, bh, score = map(float, fields[p : p + 5])
            boxes.append([x - bw / 2, y - bh / 2, x + bw / 2, y + bh / 2])
            scores.append(score)
        results.append(dict(width=640, height=480, gt_xyxy=gt, pred_xyxy=boxes, pred_score=scores))
    return results


def load_rows():
    rows = json.loads(Path("cache/0/rows.json").read_text())
    rows = [
        r
        for r in rows
        if r["suite"] in ("tenniroll_test", "robot_hf", "zoom_valid", "red_overlay", "oi_ood")
    ]
    states = {
        str(ROOT / r["image"]): r["state"]
        for r in map(json.loads, (ROOT / "runs/scenes-heldout.jsonl").read_text().splitlines())
    }
    # Different 64-frame HF manifest. Shared episodes are checked separately.
    first = [
        r
        for r in map(json.loads, (ROOT / "runs/scenes.jsonl").read_text().splitlines())
        if r["group"] == "hf"
    ]
    assert len(first) == 64
    rows = [r for r in rows if states.get(r["id"]) != "crop"]
    for r in first:
        if r["truth"] is None:
            continue
        path = str(ROOT / r["image"])
        assert path not in states
        states[path] = r["state"]
        gt = [[x - w / 2, y - h / 2, x + w / 2, y + h / 2] for x, y, w, h in r["truth"]]
        rows.append(dict(id=path, width=r["width"], height=r["height"], gt_xyxy=gt, suite="hf64"))
    assert len(rows) == 927
    return rows, states


def main():
    p = argparse.ArgumentParser()
    p.add_argument("index", type=int)
    p.add_argument("--model", type=Path)
    p.add_argument("--diagnose", action="store_true")
    p.add_argument("--exe", type=Path, default=Path("target/debug/examples/b08_frame"))
    args = p.parse_args()
    mode = "raw" if args.index else "stock"
    if args.model is None:
        meta = json.loads(Path(f"cache/{args.index}/meta.json").read_text())
        model = Path(meta["model"])
        assert hashlib.sha256(model.read_bytes()).hexdigest() == meta["sha256"]
    else:
        model = args.model
    rows, states = load_rows()
    if args.diagnose:
        rows += json.loads(Path("cache/stress.json").read_text())
    nw = int(os.environ["SLURM_CPUS_PER_TASK"])
    result = defaultdict(list)
    with ThreadPoolExecutor(nw) as pool:
        futures = [pool.submit(run_batch, args.exe, model, mode, rows[i::nw]) for i in range(nw)]
        for i, f in enumerate(futures):
            for row, rec in zip(rows[i::nw], f.result(), strict=True):
                name = row["suite"]
                result[name].append(rec)
                if row["id"] in states:
                    result[name + "_" + states[row["id"]]].append(rec)
    info = {
        "index": args.index,
        "job": os.environ["SLURM_JOB_ID"],
        "sha256": hashlib.sha256(model.read_bytes()).hexdigest(),
        "exe_sha256": hashlib.sha256(args.exe.read_bytes()).hexdigest(),
        "frames": len(rows),
    }
    if args.diagnose:
        replay = Path(f"cache/diagnose-{args.index}.json")
        replay.write_text(json.dumps(dict(info=info, results=result), allow_nan=False))
        from diagnose import summarize

        summarize(replay)
        return
    for key, records in result.items():
        d = evaluate_predictions(records)
        if key in ("robot_hf_free", "hf64_free", "zoom_valid", "tenniroll_test"):
            single = [r for r in records if len(r["gt_xyxy"]) == 1]
            d["single_n"] = len(single)
            for policy in ("largest", "score"):
                selected = []
                for r in single:
                    b, s = r["pred_xyxy"], r["pred_score"]
                    if b:
                        weights = (
                            s if policy == "score" else [(x2 - x1) * (y2 - y1) for x1, y1, x2, y2 in b]
                        )
                        k = max(
                            range(len(weights)),
                            key=lambda j: (weights[j], j if policy == "largest" else -j),
                        )
                        r = dict(r, pred_xyxy=[b[k]], pred_score=[s[k]])
                    selected.append(r)
                d[policy + "_tp"] = evaluate_predictions(selected)["TP@0.5"]
        d.pop("mAP50")
        d.pop("mAP50_95")
        info[key] = d
        print(key, d["TP@0.5"], d["FP@0.5"], d["FN@0.5"], d["F1@0.5"], d["neg_fp_imgs"])
    Path(f"evidence/pipeline-{args.index}.json").write_text(
        json.dumps(info, indent=2, allow_nan=False) + "\n"
    )
    print("PASS", args.index)


if __name__ == "__main__":
    main()
