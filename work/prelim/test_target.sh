#!/bin/bash
# No board I/O. Rerun only the decision tests under C906 emulation.
# The CModel pass below uses one local SDK sample to check the tensor ABI.
set -euo pipefail
umask 077
cd "$(dirname "$0")/../.."
ROOT=$PWD
id=${1:?build id}
[[ $id =~ ^[a-z0-9][a-z0-9-]+$ ]]
source "$ROOT/env.sh"
export RUSTUP_TOOLCHAIN=stable CARGO_NET_OFFLINE=true CARGO_TERM_COLOR=never
export CARGO_INCREMENTAL=0 CARGO_BUILD_JOBS=2 RUST_TEST_THREADS=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 RAYON_NUM_THREADS=1
cpus=$(/usr/bin/python3 -B -c 'import os;print(",".join(map(str,sorted(os.sched_getaffinity(0))[:2])))')
taskset -pc "$cpus" "$$"
export AKARS_TOOLCHAIN_DIR="$ROOT/akars/toolchains/xuantie-v3.4.0"
export AKARS_TPU_SDK_DIR="$ROOT/akars/toolchains/tpu-sdk-sg200x"
export AKARS_CMODEL_DIR="$ROOT/.local/cmodel"
export CARGO_TARGET_DIR="$ROOT/.local/prelim-cache/target"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_RUNNER="$ROOT/.local/bin/qemu-xthead-riscv64 -cpu c906fdv -L $ROOT/.local/stock/sysroot"
base="$ROOT/work/prelim/runs/$id"
test "$(cat "$base/out/return_code")" = 0
cd "$ROOT/.local/prelim-cache/job-$id/app"
cmp Cargo.lock "$base/out/app.lock"
exec 8>"$ROOT/.local/prelim-cache/.building"
flock -n 8
cargo test --target riscv64gc-unknown-linux-musl --offline --locked --release --lib robot::prelim::tests
export LD_LIBRARY_PATH="$AKARS_CMODEL_DIR/lib:${LD_LIBRARY_PATH:-}"
cargo build --offline --locked --features cmodel --example b08_frame
models="$ROOT/work/B08/acceptance/release"
(cd "$models" && sha256sum -c --quiet SHA256SUMS)
for model in p2_07_near_cal p2_04_near_cal p2_02_reference; do
    echo "CMODEL $model"
    "$CARGO_TARGET_DIR/debug/examples/b08_frame" raw-single "$models/$model.cvimodel" \
      "$AKARS_TPU_SDK_DIR/samples/data/cat.jpg"
done
echo PASS_TARGET
