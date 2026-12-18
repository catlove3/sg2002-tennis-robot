#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
cc=akars/toolchains/xuantie-v3.4.0/bin/riscv64-unknown-linux-musl-gcc
mkdir -p .local/fastboot
build_probe() {
    "$cc" -O2 -Wall -Wextra -Werror -fno-tree-vectorize -static -pthread "$1" -o ".local/fastboot/$2"
}
build_probe work/A01/A01_1214_R23/vec.c vec
build_probe work/A01/A01_1214_R26/csr.c csr
build_probe labs/guest_probe.c probe
