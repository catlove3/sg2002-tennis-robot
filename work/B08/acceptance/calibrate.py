"""Paired INT8 calibration with exactly 12/48 inputs replaced by train-only zooms."""

import argparse
import hashlib
import json
from pathlib import Path
import random

import numpy as np
from PIL import Image
from eval_bench import ROOT, WORK, letterbox_rgb
from tpu_compile import compile_one


def main():
    p = argparse.ArgumentParser()
    p.add_argument("base", type=int, choices=(1, 4, 7))
    p.add_argument("--untuned", action="store_true")
    args = p.parse_args()
    i = args.base
    out = Path(f"{'orig' if args.untuned else 'near'}{i}-cal").resolve()
    out.mkdir(exist_ok=False)
    hw = (384, 512) if i == 7 else (480, 640)
    h, w = hw
    original = {4: "b6_pure_int8_nopsa_640_480x640", 7: "b7_pureint8_p2_384", 1: "b5_p2slim_hard_480x640"}
    net = (WORK / "onnx" / original[i] if args.untuned else Path(f"near{i}").resolve()) / "tennis.onnx"
    tr = sorted((ROOT / "data/tenniroll/Tennis_Dataset/train/images").glob("*"))
    oi = sorted((ROOT / ".local/pickup/raw/open-train").glob("*.jpg"))[:12]
    zoom = sorted((ROOT / "runs/zoom/train/images").glob("near_*.jpg"))
    assert len(tr) == 1734 and len(oi) == 12 and len(zoom) == 313
    close = random.Random(20261215).sample(zoom, 12)
    sources = [close[j // 3] if j % 3 == 2 else tr[j * (len(tr) // 36)] for j in range(36)] + oi
    cache = out / "calib"
    cache.mkdir()
    files, manifest = [], []
    for j, src in enumerate(sources):
        with Image.open(src) as im:
            rgb = letterbox_rgb(np.asarray(im.convert("RGB")), w, h)[0]
        t = cache / f"{j:03d}.npz"
        np.savez(t, images=rgb.transpose(2, 0, 1)[None].astype(np.float32) / 255)
        files.append(str(t))
        manifest.append([src.name, hashlib.sha256(src.read_bytes()).hexdigest()])
    (cache / "list.txt").write_text("\n".join(files) + "\n")
    (out / "inputs.json").write_text(json.dumps(manifest, indent=2) + "\n")
    info = compile_one(
        net,
        out / "compiled",
        hw,
        quant_mode="int8_all",
        calib_count=48,
        calib_dir=cache,
        cali_method="mse",
        bias_corr=True,
    )
    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    main()
