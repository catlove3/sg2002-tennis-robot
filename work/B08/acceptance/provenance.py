"""Verify actual compiler calibration tensors against train-only images and ONNX artifacts."""

import json
import os
from pathlib import Path
import hashlib
import random
import numpy as np
from PIL import Image

from eval_bench import letterbox_rgb, ROOT, WORK
from cache import MODELS


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    tr = sorted((ROOT / "data/tenniroll/Tennis_Dataset/train/images").glob("*"))
    oi = sorted((ROOT / ".local/pickup/raw/open-train").glob("*.jpg"))[:12]
    zoom = sorted((ROOT / "runs/zoom/train/images").glob("near_*.jpg"))
    close = random.Random(20261215).sample(zoom, 12)
    src = [tr[j * (len(tr) // 36)] for j in range(36)] + oi
    mixed = list(src)
    mixed[2:36:3] = close
    assert len(src) == len(mixed) == 48
    for group in ("scenes.jsonl", "scenes-heldout.jsonl", "scenes-zoom.jsonl"):
        rows = [json.loads(line) for line in (ROOT / "runs" / group).read_text().splitlines()]
        assert not {r["sha256"] for r in rows} & {digest(f) for f in src}
    results = {
        "job": os.environ["SLURM_JOB_ID"],
        "models": {},
        "baseline_calibration": [[p.name, digest(p)] for p in src],
    }
    for idx in (1, 4, 7):
        orig = WORK / "eval" / MODELS[idx] / "compile_report.json"
        for i, base in [(idx, None), (idx + 10, f"near{idx}"), (idx + 20, f"near{idx}-cal")] + (
            [(34, "orig4-cal")] if idx == 4 else []
        ):
            report = json.loads((Path(base, "compiled/compile_report.json") if base else orig).read_text())
            net, model = Path(report["onnx"]), Path(report["cvimodel"])
            meta = json.loads(Path(f"cache/{i}/meta.json").read_text())
            assert digest(model) == meta["sha256"]
            entry = dict(onnx=digest(net), cvimodel=digest(model), cost=report["cost"])
            results["models"][i] = entry
            if not base:
                continue
            if i == 34 or 20 < i < 30:
                assert entry["onnx"] == results["models"][4 if i == 34 else i - 10]["onnx"]
            inputs = mixed if i > 20 else src
            if i > 20:
                assert json.loads(Path(base, "inputs.json").read_text()) == [
                    [p.name, digest(p)] for p in inputs
                ]
            files = Path(base, "calib/list.txt").read_text().splitlines()
            h, w = report["hw"]
            for path, fname in zip(inputs, files, strict=True):
                with Image.open(path) as im:
                    rgb = letterbox_rgb(np.asarray(im.convert("RGB")), w, h)[0]
                with np.load(fname, allow_pickle=False) as f:
                    assert np.array_equal(
                        f["images"], rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255
                    )
            entry["verified_inputs"] = len(files)
            if i < 20:
                entry["checkpoint"] = digest(Path(base, "head.pt"))
            print("PASS", i)
    Path("evidence/provenance.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    main()
