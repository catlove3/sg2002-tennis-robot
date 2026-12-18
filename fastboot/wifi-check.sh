#!/bin/bash
# Optional R09 startup validation experiment. Builds a local binary only.
set -euo pipefail
umask 077
cd "$(dirname "$0")/.."
source env.sh
export RUSTUP_TOOLCHAIN=stable CARGO_NET_OFFLINE=true CARGO_TERM_COLOR=never
export CARGO_INCREMENTAL=0 CARGO_BUILD_JOBS=2 RUST_TEST_THREADS=1
export AKARS_TOOLCHAIN_DIR="$PWD/akars/toolchains/xuantie-v3.4.0"
out="$PWD/.local/fastboot/check-once"
cache="$PWD/.local/prelim-cache"
mkdir -p "$out" "$cache"
exec 8>"$cache/.building"
flock -n 8
cpus=$(python3 -B -c 'import os;print(",".join(map(str,sorted(os.sched_getaffinity(0))[:2])))')
taskset -pc "$cpus" "$$"
job=$(mktemp -d "$out/check-XXXXXXXX")
cp -a .local/fastboot/ten-clock2/wifi "$job"
cd "$job/wifi"
patch --batch -p1 --fuzz=0 < "$PHASE2_HOME/fastboot/wifi-check.patch"
export CARGO_TARGET_DIR="$cache/wifi"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER="$AKARS_TOOLCHAIN_DIR/bin/riscv64-unknown-linux-musl-gcc"
export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_RUSTFLAGS="-C target-feature=+crt-static -C link-arg=-static"
export CC_riscv64gc_unknown_linux_musl="$CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER"
export AR_riscv64gc_unknown_linux_musl="$AKARS_TOOLCHAIN_DIR/bin/riscv64-unknown-linux-musl-ar"
cargo test --offline --locked
target=riscv64gc-unknown-linux-musl
cargo build --release --offline --locked --target "$target"
cp "$CARGO_TARGET_DIR/$target/release/p2wifi" "$out/p2wifi"
qemu-xthead-riscv64 -cpu c906fdv "$out/p2wifi" --version
sha256sum "$out/p2wifi"
