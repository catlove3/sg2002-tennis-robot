#!/bin/bash
# Single-machine, offline build. CPU affinity applies to Cargo, the C compilers
# and their children, including thin LTO. Nothing is uploaded or installed.
set -euo pipefail
umask 077
cd "$(dirname "$0")/../.."
ROOT=$PWD
id=${1:?pass a new build id}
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
export LD_LIBRARY_PATH="$AKARS_CMODEL_DIR/lib:${LD_LIBRARY_PATH:-}"
CACHE="$ROOT/.local/prelim-cache"
source_tree="$ROOT/.local/prelim-build/$id"
build="$ROOT/work/prelim/runs/$id"
mkdir -p "$CACHE" "$(dirname "$source_tree")" "$(dirname "$build")"
exec 8>"$CACHE/.building"
flock -n 8
python3 -B work/prelim/assemble.py "$source_tree"
mkdir "$build"
mkdir "$build/out"
cp "$source_tree/src.sha256" "$build/"
exec > >(tee "$build/build.log") 2>&1
trap 'echo $? > "$build/out/return_code"' EXIT
# Cargo may add local path dependencies to the lockfile. Keep the hash-checked
# input unchanged and copy the resolved lockfile into the output.
job="$CACHE/job-$id"
mkdir "$job"
cp -a "$source_tree"/{app,core,kalman,wifi,build.sh,src.sha256} "$job/"
cd "$job"
sha256sum -c --quiet src.sha256
target=riscv64gc-unknown-linux-musl
rustc --version
taskset -pc "$$"
(
  cd app
  export CARGO_TARGET_DIR="$CACHE/target"
  cargo test --offline --lib --features cmodel
  cargo test --offline --test uart --features cmodel
)
(
  cd wifi
  export CARGO_TARGET_DIR="$CACHE/wifi"
  export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_TOOLCHAIN_DIR/bin/riscv64-unknown-linux-musl-gcc"
  export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_RUSTFLAGS="-C target-feature=+crt-static -C link-arg=-static"
  export CC_riscv64gc_unknown_linux_musl="$CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER"
  export AR_riscv64gc_unknown_linux_musl="$AKARS_TOOLCHAIN_DIR/bin/riscv64-unknown-linux-musl-ar"
  cargo test --offline --locked
  cargo build --release --offline --locked --target "$target"
  cp "$CARGO_TARGET_DIR/$target/release/p2wifi" "$build/out/p2wifi"
  qemu-xthead-riscv64 -cpu c906fdv "$build/out/p2wifi" --version
  cargo build --release --offline --locked --target "$target" --features guest-test
  cp "$CARGO_TARGET_DIR/$target/release/p2wifi" "$build/out/guest"
)
(
  cd app
  export CARGO_TARGET_DIR="$CACHE/target"
  cargo build --offline --locked --release --bin prelim --target "$target"
  cp "$CARGO_TARGET_DIR/$target/release/prelim" "$build/out/"
  python3 -B -c 'import sys,time; open(sys.argv[1],"ab").write(b"AKARSR09"+time.time_ns().to_bytes(8,"big"))' "$build/out/prelim"
  cp Cargo.lock "$build/out/app.lock"
  readelf -l "$build/out/prelim" | grep interpreter
  readelf -d "$build/out/prelim" | grep NEEDED
)
(cd "$build/out" && sha256sum p2wifi guest prelim app.lock >bin.sha256)
echo PASS_R09
