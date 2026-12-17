"""Operating point sensitivity. Reuse the same post-NMS records from the 0.5 cutoff."""

from collections import Counter
import json
import sys
from pathlib import Path
import numpy as np
from eval_bench import evaluate_predictions, box_iou_matrix


def inspect_extra(rows):
    extra, matched, centers = [], [], []
    for rec in rows:
        if not rec["pred_score"]:
            continue
        gt = np.array(rec["gt_xyxy"])
        assert len(gt) == 1
        boxes = np.array(rec["pred_xyxy"])
        ious = box_iou_matrix(boxes, gt).ravel()
        hit = False
        for (x, y, x2, y2), score, iou in zip(boxes, rec["pred_score"], ious, strict=True):
            if not hit and iou >= 0.5:
                matched.append(score)
                hit = True
            else:
                extra.append(score)
                centers.append(f"{int((x + x2) / 64)},{int((y + y2) / 64)}")

    def describe(scores):
        return np.round(np.quantile(scores, [0, 0.25, 0.5, 0.75, 1]), 4).tolist() if scores else []

    return dict(tp=describe(matched), fp=describe(extra), top_32px_cells=Counter(centers).most_common(3))


def summarize(path):
    data = json.loads(path.read_text())
    info, results = data["info"], data["results"]
    idx = info["index"]
    assert info["frames"] == 1295
    out = {"meta": info, "score_quartiles": {}, "sensitivity": {}}
    names = [
        "robot_hf_free",
        "hf64_free",
        "dim",
        "blur",
        "glare",
        "shrink",
        "zoom_valid",
        "red_overlay",
        "oi_ood",
        "tenniroll_test",
    ]
    for name in names[:6]:
        out["score_quartiles"][name] = inspect_extra(results[name])
    for cutoff in (0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85, 0.9):
        row = {}
        for name in names:
            s = evaluate_predictions(results[name], conf_op=cutoff)
            row[name] = [s[f"TP@{cutoff:g}"], s[f"FP@{cutoff:g}"], s["neg_fp_imgs"], s[f"F1@{cutoff:g}"]]
        out["sensitivity"][str(cutoff)] = row
        print(cutoff, *[row[k][:2] for k in names], flush=True)
    Path(f"evidence/diagnose-{idx}.json").write_text(json.dumps(out, indent=2) + "\n")
    print("PASS", idx)


if __name__ == "__main__":
    summarize(Path(sys.argv[1]))
