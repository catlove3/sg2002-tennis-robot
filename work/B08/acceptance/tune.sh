#!/usr/bin/env bash
#SBATCH --job-name=b08-tune
#SBATCH --partition=Debug
#SBATCH --time=00:55:00
#SBATCH --mem=32G
#SBATCH --cpus-per-task=12
#SBATCH --output=tune-%j.log
source env.sh
export GLIBC_TUNABLES=glibc.rtld.execstack=2
base=$1
out=$PWD/$2
shift 2
if [[ ${1:-} != --compile-only ]]; then
  "$PY" -u tune.py "$base" "$out" "$@"
fi
if [[ $base == 6 || $base == 7 ]]; then hw=(384 512); else hw=(480 640); fi
"$PY" -u ../scripts/tpu_compile.py --onnx "$out/tennis.onnx" --out "$out/compiled" --hw "${hw[@]}" \
  --calib-dir "$out/calib" --quant-mode int8_all --calib-count 48 --cali-method mse --bias-corr
