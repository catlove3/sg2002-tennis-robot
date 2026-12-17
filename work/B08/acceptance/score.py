"""Replay identical FP32 tensors through NumPy, scalar C, and RVV on C906 QEMU."""

import argparse
import ctypes as ct
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess

import numpy as np
from eval_bench import ROOT, decode_raw_yolo, evaluate_predictions


def c_kernel(build, raw_head):
    lib = ct.CDLL(str(build.resolve() / "libfused.so"))
    ptr = np.ctypeslib.ndpointer(dtype=np.float32, flags="C_CONTIGUOUS")
    fun = lib.fused_yolo_postprocess_rawhead_rvv if raw_head else lib.fused_yolo_postprocess_rvv
    fun.argtypes = [ptr] + [ct.c_int] * 5 + [ct.c_float] * (3 if raw_head else 2) + [ptr, ct.c_int]
    fun.restype = ct.c_int

    def run(x, dims, conf, iom=0.0, cap=64):
        out = np.empty((cap, 5), dtype=np.float32)
        k = fun(x, x.shape[1], *dims, conf, 0.5, *([iom] if raw_head else []), out, cap)
        assert 0 <= k <= cap
        return out[:k]

    return run


def record(row, predictions):
    return dict(
        width=row["width"],
        height=row["height"],
        gt_xyxy=row["gt_xyxy"],
        pred_xyxy=predictions[:, :4].tolist(),
        pred_score=predictions[:, 4].tolist(),
    )


def diff(a, b):
    if a.shape != b.shape:
        return [float("inf"), float("inf")]
    err = np.abs(a - b)
    return [float(err[:, :4].max(initial=0)), float(err[:, 4].max(initial=0))]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("index", type=int)
    p.add_argument("build", type=Path)
    args = p.parse_args()
    root = Path("cache") / str(args.index)
    meta = json.loads((root / "meta.json").read_text())
    rows = json.loads((root / "rows.json").read_text())
    assert len(rows) == meta["frames"] == 1106
    states = {
        str(ROOT / r["image"]): r["state"]
        for r in map(json.loads, (ROOT / "runs/scenes-heldout.jsonl").read_text().splitlines())
    }
    raw_head = args.index != 0
    kernel = c_kernel(args.build, raw_head)
    result = {"model": meta, "job": os.environ["SLURM_JOB_ID"]}
    # Independent operating-point check, and AP from the same kernel with a lower cutoff.
    variants = {"strict": {}, "iom55": {}, "ap": {}}
    maxerr = np.zeros((2, 2))
    mismatch = []
    digest = hashlib.sha256()
    with subprocess.Popen(
        [os.environ["QEMU"], "-cpu", "thead-c906", str(args.build / "stream")],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    ) as rvv:
        try:
            for i, row in enumerate(rows):
                with np.load(root / f"{i}.npz", allow_pickle=False) as z:
                    x = np.ascontiguousarray(z["raw"])
                assert list(x.shape) == meta["output_shapes"][0][1:3]
                dims = row["width"], row["height"], meta["width"], meta["height"]
                rvv.stdin.write(struct.pack("<6i", x.shape[1], *dims, int(raw_head)))
                rvv.stdin.write(x.tobytes())
                rvv.stdin.flush()
                (k,) = struct.unpack("<i", rvv.stdout.read(4))
                assert 0 <= k <= 64
                cross = np.frombuffer(rvv.stdout.read(20 * k), np.float32).reshape(k, 5)
                native = kernel(x, dims, 0.5)
                boxes, scores = decode_raw_yolo(x, *dims, conf_thr=0.5, raw_head=raw_head)
                ref = np.column_stack([boxes, scores])[:64]
                errors = np.array([diff(cross, native), diff(native, ref)])
                if (errors > [0.001, 2e-6]).any():
                    mismatch.append(
                        (i, row["suite"], errors.tolist(), cross[:2].tolist(), ref[:2].tolist())
                    )
                maxerr = np.maximum(maxerr, errors)
                digest.update(x.tobytes())
                if states.get(row["id"]) == "crop":
                    continue  # unscored label, still verified across implementations
                pred = {
                    "strict": cross,
                    "iom55": kernel(x, dims, 0.5, 0.55),
                    "ap": kernel(x, dims, 0.001, cap=300),
                }
                for method, boxes in pred.items():
                    records = variants[method]
                    records.setdefault(row["suite"], []).append(record(row, boxes))
                    if row["suite"] == "robot_hf":
                        name = "hf_" + states[row["id"]]
                        records.setdefault(name, []).append(record(row, boxes))
        finally:
            rvv.stdin.close()
        assert rvv.wait() == 0
    assert len(variants["strict"]["robot_hf"]) == 173
    result.update(tensor_sha256=digest.hexdigest(), max_errors=maxerr.tolist(), mismatches=len(mismatch))
    print("diff", args.index, maxerr.tolist(), len(mismatch), mismatch[:3], flush=True)
    for method, table in variants.items():
        result[method] = {}
        for suite, recs in table.items():
            metrics = evaluate_predictions(recs)
            if method == "ap":
                metrics = {k: metrics[k] for k in ("mAP50", "mAP50_95")}
            else:
                for key in ("mAP50", "mAP50_95"):
                    metrics.pop(key)
                if suite in ("tenniroll_test", "robot_hf", "hf_free", "zoom_valid", "red_overlay"):
                    print(
                        method,
                        suite,
                        *(metrics[k] for k in ("TP@0.5", "FP@0.5", "FN@0.5", "F1@0.5", "neg_fp_imgs")),
                    )
            result[method][suite] = metrics
    path = Path(os.environ.get("SCORE_OUT", "evidence")) / f"score-{args.index}.json"
    if mismatch:
        raise RuntimeError("kernel differs from reference")
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("PASS", args.index)


if __name__ == "__main__":
    main()
