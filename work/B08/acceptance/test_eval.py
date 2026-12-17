"""Lightweight regression tests that need neither the SDK nor the training set."""

import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import eval_bench as ev  # noqa: E402
from tpu_compile import emit_mixed_table, tpu_env  # noqa: E402


class Evaluation(unittest.TestCase):
    def test_raw_layout_and_stride(self):
        for n in (21, 85):
            raw = np.ones((5, n), np.float32)
            raw[4, :] = 0
            raw[4, -1] = 11.0
            for buf in (raw, raw.T, raw[None], raw[None, :, :, None]):
                boxes, scores = ev.decode_raw_yolo(buf, 32, 32, 32, 32, raw_head=True)
                np.testing.assert_array_equal(boxes, [[0, 0, 32, 32]])
                self.assertGreater(scores[0], 0.999)
            raw[4, -1] = 0
            raw[4, 0] = np.nan
            raw[4, 1] = np.inf
            raw[0, 2] = np.nan
            raw[4, 2] = 2
            self.assertEqual(len(ev.decode_raw_head_yolo(raw, 32, 32, 32, 32)[0]), 0)

    def test_bad_layout(self):
        for shape in ((5, 20), (2, 5, 21), (1, 5, 21, 2), (1, 6, 21)):
            with self.assertRaises(ValueError):
                ev.decode_raw_head_yolo(np.ones(shape), 32, 32, 32, 32)
        with self.assertRaises(ValueError):
            ev.decode_raw_head_yolo(np.ones((5, 21)), 32, 32, 33, 32)
        with self.assertRaises(ValueError):
            ev.decode_raw_yolo(np.zeros((1, 1700, 6)), 32, 32, 32, 32)

    def test_score_ties(self):
        x = np.array(
            [[10, 10, 8, 8, 0.5], [11, 10, 8, 8, 0.6], [12, 10, 8, 8, 0.6], [14, 10, 8, 8, np.inf]],
            np.float32,
        )
        boxes, scores = ev.decode_raw_yolo(x.T, 32, 32, 32, 32)
        np.testing.assert_array_equal(boxes, [[7, 6, 15, 14]])
        self.assertEqual(len(scores), 1)
        raw = np.ones((5, 21), np.float32)
        raw[4] = 0
        raw[4, :2] = [19, 21]
        boxes, _ = ev.decode_raw_head_yolo(raw, 32, 32, 32, 32)
        self.assertEqual(boxes[0, 0], 4)  # sigmoid saturates but logit order is distinct

    def test_match_once(self):
        box = [10, 10, 20, 20]
        records = [
            dict(width=640, height=480, gt_xyxy=[box, box], pred_xyxy=[box], pred_score=[0.6]),
            dict(width=640, height=480, gt_xyxy=[], pred_xyxy=[box, box], pred_score=[0.5, 0.8]),
        ]
        stats = ev.evaluate_predictions(records)
        self.assertEqual([stats[k + "@0.5"] for k in ("TP", "FP", "FN")], [1, 1, 1])
        self.assertEqual(stats["scale_R@0.5"]["tiny(<16)"], (0.5, 2))
        self.assertEqual(stats["neg_fp_imgs"], 1)
        self.assertEqual(stats["neg_fp_per_img"], 1)

    def test_missing_label_is_not_empty(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(ev, "ROOT", Path(tmp)):
            base = Path(tmp) / "runs"
            base.mkdir()
            rows = []
            for j, gt in enumerate([None, [], [[2, 2, 2, 2]]]):
                name = f"{j}.jpg"
                (Path(tmp) / name).touch()
                rows.append(json.dumps(dict(image=name, width=8, height=8, truth=gt)))
            (base / "scenes-heldout.jsonl").write_text("\n".join(rows))
            self.assertEqual(len(ev.load_suites(["robot_hf"], include_unlabeled=True)["robot_hf"]), 3)
            scored = ev.load_suites(["robot_hf"])["robot_hf"]
            self.assertEqual([r["gt_xyxy"] for r in scored], [[], [[1, 1, 3, 3]]])

    def test_decode_quantization_table(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "model.mlir"
            dst = Path(tmp) / "qtable.txt"
            rows = [
                ("Conv", "/model.22/cv3.0/conv"),
                ("Sigmoid", "/model.22/Sigmoid"),
                ("Concat", "output0"),
            ]
            src.write_text(
                "".join(
                    f'#loc{i} = loc("{name}")\n"top.{op}"() loc(#loc{i})\n'
                    for i, (op, name) in enumerate(rows)
                )
            )
            self.assertEqual(emit_mixed_table(src, "int8_decode", dst), ["/model.22/Sigmoid", "output0"])
            self.assertEqual(emit_mixed_table(src, "int8_all", dst), [])
            self.assertEqual(dst.read_text(), "")
        self.assertNotIn("PYTHONPATH", tpu_env())


if __name__ == "__main__":
    unittest.main()
