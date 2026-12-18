#!/bin/bash
set -euo pipefail
umask 077
cd "$(dirname "$0")/../.."
root=$PWD
source ./env.sh
export RUSTUP_TOOLCHAIN=stable CARGO_NET_OFFLINE=true CARGO_TERM_COLOR=never
export CARGO_INCREMENTAL=0 CARGO_BUILD_JOBS=2 RUST_TEST_THREADS=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 RAYON_NUM_THREADS=1
cpus=$(python3 -B -c 'import os;print(",".join(map(str,sorted(os.sched_getaffinity(0))[:2])))')
taskset -pc "$cpus" "$$"
export AKARS_TOOLCHAIN_DIR="$root/akars/toolchains/xuantie-v3.4.0"
export AKARS_TPU_SDK_DIR="$root/akars/toolchains/tpu-sdk-sg200x"
export AKARS_CMODEL_DIR="$root/.local/cmodel"
export LD_LIBRARY_PATH="$AKARS_CMODEL_DIR/lib:${LD_LIBRARY_PATH:-}"
cache=$root/.local/prelim-cache
mkdir -p "$cache" "$root/.local/fastboot"
exec 8>"$cache/.building"
flock -n 8
id=${1:?build name}
[[ $id =~ ^[a-z0-9-]+$ ]]
job=$root/.local/fastboot/ten-$id
python3 -B work/finals/assemble.py "$job" "${2:-1}" "${3:-Split}"
cd "$job"
sha256sum -c --quiet src.sha256
mkdir out
export CARGO_TARGET_DIR="$cache/target"
(cd core && cargo test --locked --offline --lib -q)
cd app
cargo test --offline --features cmodel --lib -q
cargo test --offline --locked --features cmodel --test uart -q
target=riscv64gc-unknown-linux-musl
loader=/lib/ld-musl-riscv64-prelim-r09.so.1
cargo build --offline --locked --release --target "$target" --bin prelim
cp "$CARGO_TARGET_DIR/$target/release/prelim" "$job/out/prelim"
cp Cargo.lock "$job/out/app.lock"
cd "$job/out"
readelf -l prelim | grep -F "interpreter: $loader]"
readelf -d prelim | grep NEEDED
python3 -B -c 'import time; open("prelim","ab").write(b"AKARSR09"+time.time_ns().to_bytes(8,"big"))'
sha256sum prelim app.lock | tee bin.sha256
