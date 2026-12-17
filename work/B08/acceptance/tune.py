"""CPU fine-tuning of the deployed branch. Keep the fine grids and BN statistics fixed."""

import argparse
import hashlib
import json
import os
import random
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import torch
from PIL import Image
from torch.utils.data import DataLoader
from ultralytics import YOLO
from ultralytics.utils.loss import v8DetectionLoss

from eval_bench import ROOT, WORK, letterbox_rgb, rgb_to_i420
from export_deploy import export_one

BASES = {
    1: "b5_p2slim_hard_640",
    4: "b6_pure_int8_nopsa_640",
    6: "b6_zero_lut_relu_slim_640",
    7: "b7_pureint8_p2_640",
}
SEED = 20261215


def train_list(run):
    """No validation crops or externally scored robot frames in optimization."""
    rng = random.Random(SEED)
    tr = [Path(line) for line in (run / "train_combined.txt").read_text().splitlines()]
    assert len(tr) == 2459
    zoom = sorted((ROOT / "runs/zoom/train/images").glob("*.jpg"))
    assert len(zoom) == 493
    # Repeat close-up crops with different photometric conditions.
    return (
        rng.sample([p for p in tr if p.name.startswith("tr_")], 480)
        + rng.sample([p for p in tr if p.name.startswith("oi_")], 300)
        + rng.sample([p for p in tr if p.name.startswith("hardneg")], 154)
        + zoom * 2
    )


class Tennis:
    def __init__(self, paths, w, h):
        self.paths, self.w, self.h = paths, w, h

    def __len__(self):
        return len(self.paths)

    def __getitem__(self, i):
        p = self.paths[i]
        rng = np.random.default_rng(SEED + i)
        with Image.open(p) as img:
            frame, w, h, _, left, top = letterbox_rgb(np.asarray(img.convert("RGB")), self.w, self.h)
        labels = (p.parent.parent / "labels" / (p.stem + ".txt")).read_text().splitlines()
        y = []
        for line in labels:
            cls, cx, cy, bw, bh = map(float, line.split())
            assert cls == 0
            rw, rh = self.w - 2 * left, self.h - 2 * top
            y.append(
                [
                    0,
                    cls,
                    (cx * rw + left) / self.w,
                    (cy * rh + top) / self.h,
                    bw * rw / self.w,
                    bh * rh / self.h,
                ]
            )
        target = torch.tensor(y).reshape(-1, 6)
        if rng.random() < 0.5:
            frame = frame[:, ::-1].copy()
            target[:, 2] = 1 - target[:, 2]
        if rng.random() < 0.5:
            gamma, gain = rng.uniform(0.95, 1.9), rng.uniform(0.45, 1.25)
            frame = np.clip((frame / 255.0) ** gamma * (255 * gain), 0, 255).astype(np.uint8)
        if rng.random() < 0.25:
            k = int(rng.choice([5, 9, 13]))
            frame = cv2.filter2D(frame, -1, np.eye(k, dtype=np.float32) / k)
        # Simulate the chroma subsampling in the deployed CV181x path.
        i420 = rgb_to_i420(frame).reshape(self.h * 3 // 2, self.w)
        frame = cv2.cvtColor(i420, cv2.COLOR_YUV2RGB_I420)
        return torch.from_numpy(frame), target


def collate(batch):
    images, labels = zip(*batch)
    for i, item in enumerate(labels):
        item[:, 0] = i
    y = torch.cat(labels)
    x = torch.stack(images).permute(0, 3, 1, 2).float().div_(255)
    return x, dict(batch_idx=y[:, 0], cls=y[:, 1], bboxes=y[:, 2:])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("base", type=int, choices=BASES)
    parser.add_argument("out", type=Path)
    parser.add_argument("--epochs", type=int, default=3)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    torch.set_num_threads(max(1, min(10, int(os.environ["SLURM_CPUS_PER_TASK"]) - 2)))
    torch.manual_seed(SEED)
    random.seed(SEED)
    np.random.seed(SEED)
    run = WORK / "runs" / BASES[args.base]
    pt = run / "fit/weights/best.pt"
    net = YOLO(str(pt)).model.float().eval()
    head = net.model[-1]
    assert not head.end2end and head.nc == 1 and head.reg_max == 1 and head.cv2 is not None
    # Keep exactly the one-to-many branch used by the original raw export.
    head.one2one_cv2 = head.one2one_cv3 = None
    net.requires_grad_(False)
    for i, stride in enumerate(head.stride):
        if stride >= 16:
            for layers in (head.cv2[i], head.cv3[i]):
                layers.requires_grad_(True)
    trainable = [p for p in net.parameters() if p.requires_grad]
    n_params = sum(p.numel() for p in trainable)
    original = {n: v.clone() for n, v in net.state_dict().items()}
    net.args = SimpleNamespace(**(dict(box=7.5, cls=0.5, dfl=1.5) | net.args))
    criterion = v8DetectionLoss(net)
    net.args = vars(net.args)
    optimizer = torch.optim.AdamW(trainable, lr=0.00015, weight_decay=0.001)
    h, w = (384, 512) if args.base in (6, 7) else (480, 640)
    paths = train_list(run)
    if args.smoke:
        paths = paths[:16]
    loader = DataLoader(
        Tennis(paths, w, h),
        batch_size=8,
        num_workers=2,
        shuffle=True,
        collate_fn=collate,
        persistent_workers=True,
    )
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(
        optimizer, args.epochs * len(loader), eta_min=1e-5
    )
    print("tune", args.base, n_params, len(paths), "images", flush=True)
    # Head.forward returns pre-decode tensors. Child BN modules remain in eval mode.
    head.training = True
    net.to(memory_format=torch.channels_last)
    means = []
    for ep in range(args.epochs):
        losses = []
        for k, (x, labels) in enumerate(loader):
            optimizer.zero_grad(set_to_none=True)
            preds = net(x)
            loss, _ = criterion(preds, labels)
            assert torch.isfinite(loss).all()
            loss.sum().backward()
            torch.nn.utils.clip_grad_norm_(trainable, 10, error_if_nonfinite=True)
            optimizer.step()
            scheduler.step()
            losses.append(loss.detach() / len(x))
            if k % 40 == 0:
                print(ep, k, torch.stack(losses).mean(0).tolist(), flush=True)
        means.append(torch.stack(losses).mean(0).tolist())
    changed = [n for n, v in net.state_dict().items() if not torch.equal(v, original[n])]
    assert changed and set(changed) <= {n for n, p in net.named_parameters() if p.requires_grad}
    net.eval().to(memory_format=torch.contiguous_format)
    dest = out / "head.pt"
    torch.save({"model": net, "train_args": net.args}, dest)
    info = export_one(dest, out / "tennis.onnx", (h, w), raw_head=True)
    manifest = "\n".join(str(p) for p in paths) + "\n"
    (out / "train.txt").write_text(manifest)
    result = dict(
        base=args.base,
        init_sha256=hashlib.sha256(pt.read_bytes()).hexdigest(),
        train_sha256=hashlib.sha256(manifest.encode()).hexdigest(),
        n=len(paths),
        epochs=args.epochs,
        seed=SEED,
        trainable=n_params,
        changed=changed,
        loss=means,
        export=info,
        job=os.environ["SLURM_JOB_ID"],
    )
    (out / "tune.json").write_text(json.dumps(result, indent=2) + "\n")
    print("exported", info, flush=True)


if __name__ == "__main__":
    main()
