#!/usr/bin/env bash
#SBATCH --job-name=b08-bridge
#SBATCH --partition=Debug
#SBATCH --time=00:08:00
#SBATCH --mem=3G
#SBATCH --cpus-per-task=2
#SBATCH --output=bridge-%j.log
source env.sh
build="build-$SLURM_JOB_ID"
mkdir "$build"
ccflags=(-O3 -ffp-contract=off -Wall -Wextra -Werror)
gcc -O1 -g -ffp-contract=off -fno-omit-frame-pointer -fsanitize=address,undefined -no-pie \
  -I../fusion regress.c -lm -o "$build/sanitized"
UBSAN_OPTIONS=halt_on_error=1 "$build/sanitized"
gcc "${ccflags[@]}" -c ../fusion/fused_rvv_ops.c -o "$build/native.o"
"$CROSS-gcc" "${ccflags[@]}" -march=rv64gc_xtheadvector -mabi=lp64d -c ../fusion/fused_rvv_ops.c -o "$build/rv.o"
rustc --edition=2021 -O bridge_tests.rs -C link-arg="$build/native.o" -C link-arg=-lm -o "$build/host"
rustc --edition=2021 -O bridge_tests.rs --target riscv64gc-unknown-linux-musl -C linker="$CROSS-gcc" \
  -C target-feature=+crt-static -C link-arg="$build/rv.o" -C link-arg=-lc -o "$build/rv"
"$build/host" > "$build/native.bin"
"$QEMU" -cpu thead-c906 "$build/rv" > "$build/rv.bin"
test -s "$build/native.bin"
cmp "$build/native.bin" "$build/rv.bin"
wc -c "$build/native.bin"
sha256sum "$build/"*.bin
echo "PASS bridge"
