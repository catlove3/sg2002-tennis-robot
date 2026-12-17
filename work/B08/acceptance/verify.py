"""Check the frozen reports and model files. No images or accelerator runtime needed."""

import csv
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
E = HERE / "evidence"
R = HERE / "release"
IDS = (0, 1, 2, 3, 4, 5, 6, 7, 11, 14, 17, 21, 24, 27, 34)
NAMES = {
    0: "stock_v4",
    **{i: f"p2_{i:02}" for i in range(1, 8)},
    11: "01_near",
    14: "04_near",
    17: "07_near",
    21: "01_near_cal",
    24: "04_near_cal",
    27: "07_near_cal",
    34: "04_cal_only",
}
ARTIFACTS = {2: "p2_02_reference", 17: "p2_07_near", 24: "p2_04_near_cal", 27: "p2_07_near_cal"}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(name):
    return json.loads((E / name).read_text())


def check(cond, what):
    if not cond:
        raise ValueError(what)


def metrics(m, n, ngt):
    tp, fp, fn = [m[k + "@0.5"] for k in ("TP", "FP", "FN")]
    check(m["n_imgs"] == n and m["n_gt"] == ngt == tp + fn, ("missing data", n, ngt))
    check(m["conf_op"] == 0.5 and fp >= m["neg_fp_imgs"] >= 0, "invalid threshold or FP")
    check(abs(m["F1@0.5"] - 2 * tp / max(1, 2 * tp + fp + fn)) <= 0.000051, "F1 mismatch")
    return tp, fp


def main():
    splits = read("splits.json")
    for name, row in splits["overlap"].items():
        check(not any(row.get("overlaps", row).values()), f"leakage: {name}")
    check(splits["hf_episodes"] == [38, 180, 0], "unexpected episode overlap")
    check(splits["zoom_valid"]["from_tr_valid"] == 210, "missing parents")
    prov = read("provenance.json")["models"]
    for i in (1, 4, 7):
        t = read(f"near{i}/tune.json")
        check(t["n"] == 1920 and t["epochs"] == 3 and t["changed"] and t["export"]["raw_head"], i)
        check(t["train_sha256"] == splits["overlap"][f"near{i}"]["sha256"], "manifest")
        check(prov[str(10 + i)]["onnx"] == prov[str(20 + i)]["onnx"], "paired calibration")
    check(prov["4"]["onnx"] == prov["34"]["onnx"], "untuned calibration")
    for line in (R / "SHA256SUMS").read_text().splitlines():
        h, name = line.split()
        check(sha(R / name) == h, name)
    check((R / "b08_frame").read_bytes()[:4] == b"\x7fELF", "not executable")
    rows = []
    exe, stressset, newexe = set(), set(), set()
    maxerr = [0, 0]
    for idx in IDS:
        s = read(f"score-{idx}.json")
        again = read(f"rerun/score-{idx}.json")
        check(dict(again, job=s["job"]) == s, f"repeat mismatch {idx}")
        p = read(f"pipeline-{idx}.json")
        z = read(f"stress-{idx}.json")
        model = s["model"]
        h = model["sha256"]
        check(h == p["sha256"] == z["sha256"], "model mismatch")
        if idx == 0:
            check(sha(HERE.parents[2] / "akars/yolov8n_tennis_v4.cvimodel") == h, "stock_v4")
        elif idx < 10:
            (path,) = (HERE.parent / "deliverables_phase2").glob(f"p2_{idx:02}_*.cvimodel")
            check(sha(path) == h, path)
        else:
            check(prov[str(idx)]["cvimodel"] == h and prov[str(idx)]["verified_inputs"] == 48, idx)
        if idx in ARTIFACTS:
            check(sha(R / (ARTIFACTS[idx] + ".cvimodel")) == h, idx)
        check(model["frames"] == 1106 and p["frames"] == 927 and z["frames"] == 368, idx)
        exe.update((p["exe_sha256"], z["exe_sha256"]))
        stressset.add(z["manifest_sha256"])
        check(s["mismatches"] == 0 and s["max_errors"][0] == [0, 0], f"RVV {idx}")
        maxerr = [max(a, b) for a, b in zip(maxerr, s["max_errors"][1], strict=True)]
        check(maxerr[0] <= 0.001 and maxerr[1] <= 2e-6, "NumPy reference")
        row = dict(
            id=idx,
            variant=NAMES[idx],
            sha256=h,
            anchors=model["output_shapes"][0][2],
            camera_job=p["job"],
            stress_job=z["job"],
            tensor_job=model["job"],
        )
        for key, n, ngt in (
            ("tenniroll_test", 210, 1904),
            ("robot_hf", 173, 171),
            ("robot_hf_free", 92, 92),
            ("zoom_valid", 296, 86),
            ("red_overlay", 132, 0),
            ("oi_ood", 78, 42),
            ("hf64", 38, 34),
            ("hf64_free", 11, 11),
        ):
            row[key + "_TP"], row[key + "_FP"] = metrics(p[key], n, ngt)
            if not key.startswith("hf64"):
                metrics(s["strict"][key.replace("robot_hf_free", "hf_free")], n, ngt)
        metrics(s["strict"]["tenniroll_val"], 210, 2370)
        row.update(
            TR_F1=p["tenniroll_test"]["F1@0.5"],
            red_frames=p["red_overlay"]["neg_fp_imgs"],
            background_frames=p["zoom_valid"]["neg_fp_imgs"],
            width_bias_free_pct=p["robot_hf_free"]["median_width_bias_pct"],
            width_bias_zoom_pct=p["zoom_valid"]["median_width_bias_pct"],
        )
        for k in ("dim", "blur", "glare", "shrink"):
            row[k + "_TP"], row[k + "_FP"] = metrics(z[k], 92, 92)
        if idx in (1, 2, 7, 24, 27):
            d = read(f"diagnose-{idx}.json")
            check(d["meta"]["sha256"] == h and d["meta"]["frames"] == 1295, idx)
            for k, v in d["sensitivity"]["0.5"].items():
                m = z[k] if k in z else p[k]
                check(v == [m["TP@0.5"], m["FP@0.5"], m["neg_fp_imgs"], m["F1@0.5"]], (idx, k))
        if idx in (2, 24, 27):
            single = read(f"single-{idx}.json")
            newexe.add(single["exe_sha256"])
            check(single["frames"] == 899 and single["sha256"] == h, idx)
            for k in (
                "robot_hf_free",
                "hf64_free",
                "dim",
                "blur",
                "glare",
                "shrink",
                "zoom_valid",
                "red_overlay",
            ):
                v = single[k]
                m = z[k] if k in z else p[k]
                check(
                    v["full"] == [m["n_imgs"], m["n_gt"], m["TP@0.5"], m["FP@0.5"], m["neg_fp_imgs"]],
                    (idx, k),
                )
                check(v["score"][2] + v["score"][3] <= v["score"][0], (idx, k))
        rows.append(row)
    check(len(exe) == len(stressset) == len(newexe) == 1, "mixed builds or stress labels")
    for name, token in [
        ("integration-42244.log", "PASS akars integration"),
        ("qat-42235.log", "QAT reload + ONNX PASS"),
        ("bridge-42215.log", "PASS bridge"),
        ("bench-42216.log", "PASS diagnostics"),
        ("quality-42242.log", "PASS FUSE"),
    ]:
        check(token in (E / name).read_text(), name)
    check((E / "regress-42234.log").read_text().count("failed_cases=0") == 2, "regression")
    if "--write" in sys.argv:
        with (HERE / "comparison.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    else:
        with (HERE / "comparison.csv").open(newline="") as f:
            check(list(csv.DictReader(f)) == [{k: str(v) for k, v in r.items()} for r in rows], "CSV stale")
    print("PASS models", len(rows), "tensor sets", 1106 * len(rows), "max NumPy differences", maxerr)
    print("PASS akars", 927 * len(rows), "stress", 368 * len(rows), "single", 899 * 3)


if __name__ == "__main__":
    main()
