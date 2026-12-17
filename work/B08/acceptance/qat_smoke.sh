#!/usr/bin/env bash
#SBATCH --partition=Debug
#SBATCH --job-name=b08-qat
#SBATCH --time=00:12:00
#SBATCH --cpus-per-task=6
#SBATCH --mem=10G
#SBATCH --output=qat-%j.log
source env.sh
export OMP_NUM_THREADS=4
dir=$PWD/qat-$SLURM_JOB_ID
mkdir -p "$dir"
# Smoke-test only using training files, including the validation pass.
for pair in train:12 val:4; do
  split=${pair%:*}
  dst="$dir/$split"
  mkdir -p "$dst/images" "$dst/labels"
  head -n "${pair#*:}" "$VISION/runs/b6_pure_int8_nopsa_640/train.txt" |
    while read -r path; do
      cp "$path" "$dst/images/"
      label=${path/images/labels}
      cp "${label%.*}.txt" "$dst/labels/"
    done
done
printf "path: %s\ntrain: train/images\nval: val/images\nnames: [tennis_ball]\n" "$dir" > "$dir/data.yaml"
"$PY" -u ../scripts/train_distill_qat.py --id smoke --mode qat --device cpu --runs-dir "$dir" \
    --data-yaml "$dir/data.yaml" --weights "$VISION/runs/b6_pure_int8_nopsa_640/fit/weights/best.pt" \
    --replace-relu --raw-head --arch yolo26n-slim-pureint8 --workers 0 --batch 4 \
    --epochs 2 --qat-warmup-epochs 1 --imgsz 160 160 --export-hw 480 640
"$PY" - "$dir/smoke" <<'PY'
import sys,json,onnx
from pathlib import Path
from ultralytics import YOLO
p=Path(sys.argv[1])
m=YOLO(str(p/"qat_clean.pt")).model
assert not any("QAT" in type(x).__name__ for x in m.modules())
info=json.loads((p/"done.json").read_text())
assert info["qat_info"]["wrapped_convs"] == info["qat_info"]["best_stripped"] > 0
assert info["export"]["output"] == [1,5,6300]
onnx.checker.check_model(str(p/"detector.onnx"))
print("QAT reload + ONNX PASS",info["qat_info"])
PY
