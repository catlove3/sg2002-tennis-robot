#!/bin/bash
# Fresh, offline source trees. Never writes the card, the SDK checkout or the last release.
set -euo pipefail
umask 077
cd "$(dirname "$0")/.."
source env.sh
export CARGO_NET_OFFLINE=true CARGO_BUILD_JOBS=2 RAYON_NUM_THREADS=2 SOURCE_DATE_EPOCH=1793272200
unset CARGO_TARGET_DIR CARGO_BUILD_TARGET
case "${1:-build}" in
    prepare|build) ;;
    *) echo 'usage: bash fastboot/build-camera.sh [prepare|build]' >&2; exit 2 ;;
esac
cache="$PHASE2_HOME/.local/fastboot"
mkdir -p "$cache"
out=$(mktemp -d "$cache/camera-XXXXXXXX")
echo "Camera work directory $out"
bash fastboot/build.sh prepare-timing > "$out/prepare.log"
source_tree=$(sed -n 's/^Isolated C906 source //p' "$out/prepare.log")
[[ "$source_tree" == "$cache"/src-* && -d "$source_tree" ]]
mv "$source_tree" "$out/kernel"
bsp=222ae7d8ec7da98bd3b393b8528ac7310b1508ae
grep -qF "oscomp#$bsp" "$out/kernel/Cargo.lock"
mkdir "$out/bsp-tuned"
git -C .local/sg200x-bsp archive "$bsp" | tar -xf - -C "$out/bsp-tuned"
patch --batch --fuzz=0 -p1 -d "$out/bsp-tuned" <fastboot/camera-bsp.patch
patch --batch --fuzz=0 -p1 -d "$out/bsp-tuned" <fastboot/jpu-eoi.patch
patch --batch --fuzz=0 -p1 -d "$out/bsp-tuned" <fastboot/c906-cache-sync.patch
patch --batch --fuzz=0 -p1 -d "$out/kernel" <fastboot/camera-kernel.patch
patch --batch --fuzz=0 -p1 -d "$out/kernel" <fastboot/rsext4-fix.patch
# Use only the patched local copy of the locked BSP, with no global cargo settings changed.
sed -i 's|sg200x-bsp = { git = "https://github.com/yfblock/sg200x-bsp", branch = "oscomp" }|sg200x-bsp = { path = "../bsp-tuned" }|' "$out/kernel/Cargo.toml"
grep -Fxq 'sg200x-bsp = { path = "../bsp-tuned" }' "$out/kernel/Cargo.toml"
cd "$out/kernel"
rustfmt --edition 2024 --check os/StarryOS/kernel/src/pseudofs/dev/cvi_usb_camera.rs
sh -n os/StarryOS/starryos/src/init.sh
if [[ "${1:-build}" == prepare ]]; then exit 0; fi
release=target/riscv64gc-unknown-linux-musl/release
cargo starry defconfig aka-00-sg2002
cargo starry build
cp "$release/starryos" "$out/board.elf"
cp "$release/starryos.bin" "$out/board.bin"
cp "$release/starryos.uimg" "$out/uncompressed.uimg"
cargo starry build --config "$PHASE2_HOME/fastboot/qemu.toml"
cp "$release/starryos.bin" "$out/fast.bin"
cd "$PHASE2_HOME"
python3 -B -c 'import sys; from pathlib import Path; from fastboot import pack; pack.CACHE=Path(sys.argv[1]); pack.main()' "$out"
# Compile the existing U-Boot decoder against these new files only.
sed -e 's|^cd .*|cd "$PHASE2_HOME"|' -e 's|^dst=.local/fastboot$|dst="$CAMERA_OUT"|' fastboot/verify-loader.sh > "$out/verify.sh"
CAMERA_OUT="$out" bash "$out/verify.sh"
sha256sum "$out"/{board.bin,fast.bin,starryos.uimg}
