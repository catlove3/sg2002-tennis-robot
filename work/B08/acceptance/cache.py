"""Materialize real CV181x outputs in the project scratch area, never the local deliverable."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import multiprocessing
import os
from pathlib import Path
import time

import numpy as np
from PIL import Image
from eval_bench import CModelRunner, ROOT, WORK, letterbox_rgb, load_suites

MODELS = [
    "stock",
    "b5_raw_p2slim_h640_480",
    "b5_raw_y26n_480",
    "b5_raw_qat_slim_576",
    "b6_raw_pureint8_480",
    "b6_raw_pureint8_384",
    "b6_raw_relu_slim_384",
    "b7_raw_b7_pureint8_p2_384",
]


def image_set():
    expected = dict(tenniroll_val=210, tenniroll_test=210, oi_ood=78, robot_hf=180, zoom_valid=296)
    sets = load_suites(list(expected), include_unlabeled=True)
    if {k: len(v) for k, v in sets.items()} != expected:
        raise ValueError("incomplete evaluation suites")
    # Repeat the earlier synthetic negative test, including the original RNG order.
    from hard_stress_bench import draw_red_distractor, apply_dim_light
    import cv2

    cv2.setNumThreads(1)
    rng = np.random.default_rng(20261215)
    for name in ("robot_hf", "zoom_valid"):
        for row in [r for r in sets[name] if r["gt_xyxy"]][:24]:
            apply_dim_light(cv2.imread(row["id"]), rng)
    neg = [r for r in sets["zoom_valid"] if not r["gt_xyxy"]][:96]
    neg.extend(r for r in sets["oi_ood"] if not r["gt_xyxy"])
    sets["red_overlay"] = []
    target = Path("cache") / "red"
    target.mkdir(parents=True, exist_ok=True)
    for i, r in enumerate(neg):
        path = target / f"{i}.png"
        bgr = draw_red_distractor(cv2.imread(r["id"]), rng)
        if not path.exists():
            temp = target / f"{i}.{os.getpid()}.png"
            assert cv2.imwrite(str(temp), bgr)
            temp.replace(path)
        sets["red_overlay"].append(dict(r, id=str(path)))
    return [dict(r, suite=k) for k, rows in sets.items() for r in rows]


def worker(args):
    model, items, directory = args
    runner = CModelRunner(model)
    try:
        w, h = runner.in_w, runner.in_h
        t = runner.outputs[0]
        meta = dict(
            width=w,
            height=h,
            input_bytes=runner.in_bytes,
            pixel_format=runner.in_pf,
            input_fmt=runner.in_fmt,
            output_shapes=runner.out_shapes,
            output_fmt=t.fmt,
            output_bytes=t.mem_size,
        )
        print("META", json.dumps(meta), flush=True)
        assert runner.in_pf == 13 and runner.in_fmt == 7 and runner.in_bytes == h * w * 3 // 2
        assert len(runner.out_shapes) == 1 and t.fmt == 0 and t.mem_size >= t.count * 4
        assert runner.out_shapes[0][:2] == [1, 5] and t.count == 5 * runner.out_shapes[0][2]
        for i, r in items:
            with Image.open(r["id"]) as im:
                assert im.size == (r["width"], r["height"])
                rgb = np.asarray(im.convert("RGB"))
            (raw,) = runner.infer(letterbox_rgb(rgb, w, h)[0])
            assert np.isfinite(raw).all()
            np.savez_compressed(directory / f"{i}.npz", raw=raw.reshape(5, -1))
        return meta
    finally:
        runner.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("index", type=int)
    p.add_argument("--model", type=Path)
    p.add_argument("--probe", action="store_true")
    args = p.parse_args()
    start = time.monotonic()
    model = args.model or (
        WORK / "eval" / MODELS[args.index] / "tennis.cvimodel"
        if args.index
        else ROOT / "akars/yolov8n_tennis_v4.cvimodel"
    )
    directory = Path("cache") / (f"probe{args.index}" if args.probe else str(args.index))
    directory.mkdir(parents=True, exist_ok=False)
    rows = image_set()
    if args.probe:
        rows = rows[:1]
    nw = min(len(rows), int(os.environ["SLURM_CPUS_PER_TASK"]))
    jobs = [(model, list(enumerate(rows))[i::nw], directory) for i in range(nw)]
    with ProcessPoolExecutor(nw, mp_context=multiprocessing.get_context("fork")) as pool:
        meta = list(pool.map(worker, jobs))
    assert all(m == meta[0] for m in meta)
    info = dict(
        meta[0],
        sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        model=str(model),
        job=os.environ["SLURM_JOB_ID"],
        seconds=round(time.monotonic() - start, 2),
        frames=len(rows),
    )
    (directory / "rows.json").write_text(json.dumps(rows))
    (directory / "meta.json").write_text(json.dumps(info, indent=2) + "\n")
    print("DONE", info)


if __name__ == "__main__":
    main()
