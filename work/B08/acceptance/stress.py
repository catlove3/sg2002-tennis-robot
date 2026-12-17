"""Repeat paired synthetic perturbations on every labeled free-ball scene."""

from concurrent.futures import ThreadPoolExecutor
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import sys

import numpy as np
from eval_bench import ROOT, evaluate_predictions
from pipeline import run_batch


def generate():
    import cv2
    from hard_stress_bench import apply_motion_blur, apply_dim_light, apply_glare_clip, apply_tiny_far

    cv2.setNumThreads(1)
    dest = Path("cache/stress")
    dest.mkdir()
    data = [json.loads(line) for line in (ROOT / "runs/scenes-heldout.jsonl").read_text().splitlines()]
    selected = [r for r in data if r["state"] == "free"]
    assert len(selected) == 92

    def render(item):
        i, r = item
        a = cv2.imread(str(ROOT / r["image"]))
        h, w = a.shape[:2]
        assert (w, h) == (r["width"], r["height"])
        ((x, y, bw, bh),) = r["truth"]
        gt = [[x - bw / 2, y - bh / 2, x + bw / 2, y + bh / 2]]
        small, small_gt = apply_tiny_far(a, gt)
        assert len(small_gt) == 1
        out = []
        for name, image, labels in [
            ("dim", apply_dim_light(a, np.random.default_rng(20261215 + i)), gt),
            ("blur", apply_motion_blur(a, 13), gt),
            ("glare", apply_glare_clip(a), gt),
            ("shrink", small, small_gt),
        ]:
            path = dest / f"{name}-{i}.png"
            assert cv2.imwrite(str(path), image)
            out.append(
                dict(
                    id=str(path),
                    width=w,
                    height=h,
                    gt_xyxy=labels,
                    suite=name,
                    sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                )
            )
        return out

    with ThreadPoolExecutor(int(os.environ["SLURM_CPUS_PER_TASK"])) as pool:
        rows = [row for batch in pool.map(render, enumerate(selected)) for row in batch]
    Path("cache/stress.json").write_text(json.dumps(rows))
    print("Generated", len(rows))


def benchmark(index):
    exe = Path("target/debug/examples/b08_frame")
    buf = Path("cache/stress.json").read_bytes()
    rows = json.loads(buf)
    assert len(rows) == 368
    meta = json.loads(Path(f"cache/{index}/meta.json").read_text())
    model = Path(meta["model"])
    assert hashlib.sha256(model.read_bytes()).hexdigest() == meta["sha256"]
    workers = int(os.environ["SLURM_CPUS_PER_TASK"])
    mode = "raw" if index else "stock"
    result = defaultdict(list)
    with ThreadPoolExecutor(workers) as pool:
        jobs = [pool.submit(run_batch, exe, model, mode, rows[i::workers]) for i in range(workers)]
        for i, f in enumerate(jobs):
            for row, rec in zip(rows[i::workers], f.result(), strict=True):
                result[row["suite"]].append(rec)
    info = dict(
        index=index,
        job=os.environ["SLURM_JOB_ID"],
        sha256=meta["sha256"],
        exe_sha256=hashlib.sha256(exe.read_bytes()).hexdigest(),
        manifest_sha256=hashlib.sha256(buf).hexdigest(),
        frames=len(rows),
    )
    for name, frames in result.items():
        d = evaluate_predictions(frames)
        assert d["n_gt"] == d["n_imgs"] == 92
        d.pop("mAP50")
        d.pop("mAP50_95")
        print(name, d["TP@0.5"], d["FP@0.5"])
        info[name] = d
    Path(f"evidence/stress-{index}.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
    print("PASS", index)


if __name__ == "__main__":
    if sys.argv[1] == "generate":
        generate()
    else:
        benchmark(int(sys.argv[1]))
