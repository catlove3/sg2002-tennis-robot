#!/usr/bin/env bash
set -euo pipefail
: "${SLURM_JOB_ID:?run in Slurm}"
umask 077
export ROOT="${ROOT:-$HOME/os-phase2/tennis-20261212}"
export B08_ROOT="$ROOT"
export VISION="$ROOT/work/vision-opt"
export PY="${PY:-$HOME/qaopd-opd-repro/venvs/qaopd-train/bin/python}"
export PYTHONPATH="$PWD/../scripts:$ROOT/env/headless:$VISION/py_latest:$ROOT/env/gpu-lib"
export LD_LIBRARY_PATH="$ROOT/.local/cmodel/lib:${LD_LIBRARY_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export RUSTUP_HOME="$ROOT/env/rustup" CARGO_HOME="$ROOT/env/cargo" RUSTUP_TOOLCHAIN=1.99.1
export PATH="$CARGO_HOME/bin:$ROOT/.local/bin:$PATH"
export CROSS="$ROOT/akars/toolchains/xuantie-v3.4.0/bin/riscv64-unknown-linux-musl"
export QEMU="$ROOT/.local/bin/qemu-xthead-riscv64"
export CUDA_VISIBLE_DEVICES="" YOLO_OFFLINE=true YOLO_AUTOINSTALL=false
export YOLO_CONFIG_DIR="$PWD/state" MPLCONFIGDIR="$PWD/state/mpl"
