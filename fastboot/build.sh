#!/bin/bash
# Rebuild from the pinned tree without touching the checkout or a card.
set -euo pipefail
umask 077
cd "$(dirname "$0")/.."
source env.sh
export CARGO_NET_OFFLINE=true CARGO_BUILD_JOBS=2 RAYON_NUM_THREADS=2 SOURCE_DATE_EPOCH=1793272200
unset CARGO_TARGET_DIR CARGO_BUILD_TARGET
base=88d98bd140358a947dc5baab2d6feb69e27b8e72
cache="$PHASE2_HOME/.local/fastboot"
mkdir -p "$cache"
case "${1:-build}" in
    build|prepare|timing|prepare-timing) ;;
    *) echo 'usage: bash fastboot/build.sh [build|prepare|timing|prepare-timing]' >&2; exit 2 ;;
esac
tree=$(mktemp -d "$cache/src-XXXXXXXX")
echo "Isolated C906 source $tree"
git -C tgoskits archive "$base" | tar -xf - -C "$tree"
for folder in tgoskits/components/aic8800/firmware "$cache/firmware"; do
    for firmware in "$folder"/*.bin; do
        if [[ -f "$firmware" ]]; then cp "$firmware" "$tree/components/aic8800/firmware/"; fi
    done
done
cd "$tree"
# The board build's existing firmware manifest pins the upstream commit
# and verifies SHA-256 for all blobs, including cached files.
patch --batch -p1 --fuzz=0 < "$PHASE2_HOME/artifacts/tgoskits.patch"
release=target/riscv64gc-unknown-linux-musl/release
if [[ ${1:-build} == build ]]; then
    cargo starry build --config "$PHASE2_HOME/labs/qemu-c906.toml"
    cp "$release/starryos.bin" "$cache/reference.bin"
fi
for name in context c906-only; do
    patch --batch -p1 --fuzz=0 < "$PHASE2_HOME/work/A01/A01_1214_R24/$name.patch"
done
patch --batch -p1 --fuzz=0 < "$PHASE2_HOME/fastboot/kernel.patch"
cargo fmt -p ax-cpu -p starry-kernel -p starryos -p rsext4
if [[ ${1:-build} == *timing ]]; then
    patch --batch -p1 --fuzz=0 < "$PHASE2_HOME/fastboot/timing.patch"
    cache="$cache/clock-kernel"
    mkdir -p "$cache"
fi
if [[ ${1:-build} == prepare* ]]; then exit 0; fi
cargo starry build --config "$PHASE2_HOME/fastboot/qemu.toml"
cp "$release/starryos.bin" "$cache/fast.bin"
cargo starry defconfig aka-00-sg2002
cargo starry build
cp "$release/starryos" "$cache/board.elf"
cp "$release/starryos.bin" "$cache/board.bin"
cp "$release/starryos.uimg" "$cache/uncompressed.uimg"
cd "$PHASE2_HOME"
if [[ ${1:-build} == timing ]]; then
    python3 -B -c 'from fastboot import pack; pack.CACHE=pack.CACHE/"clock-kernel"; pack.main()'
    bash fastboot/verify-loader.sh timing
    sha256sum "$cache"/{fast.bin,board.bin,starryos.uimg}
    exit 0
fi
python3 -B fastboot/pack.py
bash fastboot/verify-loader.sh
bash fastboot/probes.sh
sha256sum .local/fastboot/{reference.bin,fast.bin,board.bin,starryos.uimg}
