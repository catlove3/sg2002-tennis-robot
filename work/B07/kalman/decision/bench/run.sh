#!/bin/bash
set -euo pipefail
: "${SLURM_JOB_ID:?}"
umask 077
root="$HOME/os-phase2/tennis-20261212"
export RUSTUP_HOME="$root/env/rustup" CARGO_HOME="$root/env/cargo" RUSTUP_TOOLCHAIN=1.99.1
export PATH="$CARGO_HOME/bin:$root/env/virt/toolbin:$root/.local/bin:$PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS="$SLURM_CPUS_PER_TASK" OMP_DYNAMIC=false
export PYTHONDONTWRITEBYTECODE=1 CARGO_BUILD_JOBS=2 RUST_TEST_THREADS=1
export E60_ROOT="$root/runs/endurance60-v4/rpm120"
export PYTHONPATH="$E60_ROOT/suite-c8494474a6ace0c9"
d="$E60_ROOT/lab-build/eea8258824d826e8bd16eca1c1c18ca71460dac541e5f51c25d99a3ee7287a6b"
base="$root/work/B07/kf-20261215-011748-final"
mkdir out scratch
trap 'echo $? >out/status' EXIT
export CARGO_TARGET_DIR=$PWD/scratch/target
(cd "$d"; echo "8d0568956d48722a79dcbf247b1e8e418194437544b79ed63784c92a931f5082  freeze.sha256" | sha256sum -c -
sha256sum -c freeze.sha256; sha256sum -c --quiet binary.sha256; cd src; sha256sum -c --quiet ../effective.sha256)
cmp "$base/Stock-B.json" bench/Stock-B.json
manifest="$PWD/bench/pace.sha256"
(cd "$base/scratch/pace/src"; sha256sum --quiet -c "$manifest")
cp -r "$base/scratch/pace/src/core/data" core/
find bench core -type f -print0 | sort -z | xargs -0 sha256sum >out/source.sha256
rustc --version
if [[ "$1" == decode ]]; then
    target=riscv64gc-unknown-linux-musl
    rustc --edition 2021 -O --crate-type=rlib --crate-name tennis_route core/src/lib.rs -o scratch/libtennis_route.rlib
    rustc --edition 2021 -O --extern tennis_route=scratch/libtennis_route.rlib bench/decode.rs -o out/decode
    rustc --edition 2021 -O --crate-type=rlib --crate-name tennis_route --target "$target" core/src/lib.rs -o scratch/libtennis_route_rv.rlib
    rustc --edition 2021 -O --target "$target" -C linker=riscv64-linux-musl-gcc -C target-feature=+crt-static -C link-arg=-static \
        --extern tennis_route=scratch/libtennis_route_rv.rlib bench/decode.rs -o out/decode.rv64
    out/decode <bench/decode-demo.txt >out/example.csv
    qemu-xthead-riscv64 -cpu c906fdv out/decode.rv64 <bench/decode-demo.txt >out/example.rv.csv
    cmp out/example.csv out/example.rv.csv
    (cd out; sha256sum decode decode.rv64 example*.csv > decoder.sha256)
    if [[ -f core/src/anchor.rs ]]; then
        rustc --edition 2021 -O --extern tennis_route=scratch/libtennis_route.rlib bench/register.rs -o out/register
        rustc --edition 2021 -O --target "$target" -C linker=riscv64-linux-musl-gcc -C target-feature=+crt-static -C link-arg=-static \
            --extern tennis_route=scratch/libtennis_route_rv.rlib bench/register.rs -o out/register.rv64
        out/register <bench/register-demo.txt >out/registration.csv
        qemu-xthead-riscv64 -cpu c906fdv out/register.rv64 <bench/register-demo.txt >out/registration.rv.csv
        cmp out/registration.csv out/registration.rv.csv
        (cd out; sha256sum register register.rv64 registration*.csv >> decoder.sha256)
    fi
    exit
fi
if [[ "$1" == mirror ]]; then
    python3 -B bench/mirror.py "${@:2}"
    exit
fi
if [[ "$1" == matched ]]; then
    python3 -B bench/matched.py "${@:2}"
    exit
fi
if [[ "$1" == costcurve ]]; then
    python3 -B bench/costcurve.py "${@:2}"
    exit
fi
if [[ "$1" == bestof ]]; then
    python3 -B bench/bestof.py "${@:2}"
    exit
fi
if [[ "$1" == check ]]; then
    cargo test --release --manifest-path core/Cargo.toml --locked --offline --lib
    cargo test --release --manifest-path core/Cargo.toml --locked --offline --features sweep --lib
    export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_LINKER=riscv64-linux-musl-gcc
    export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_RUNNER="qemu-xthead-riscv64 -cpu c906fdv"
    export CARGO_TARGET_RISCV64GC_UNKNOWN_LINUX_MUSL_RUSTFLAGS="-C target-feature=+crt-static -C link-arg=-static -C strip=symbols"
    cargo test --release --manifest-path core/Cargo.toml --locked --offline --target riscv64gc-unknown-linux-musl --lib
    exit
fi
cp -r "$d/src/sim" scratch/
cp -r core scratch/
compile_variants() {
    local object="$1" mode
    shift
    local variants=(play)
    if [[ "$*" == *release* || "$*" == *race* || "$*" == *matrix* || "$*" == *compare* ]]; then variants+=(release); fi
    local -a options
    for mode in "${variants[@]}"; do
        options=()
        if [[ "$mode" == play ]]; then options=(--cfg 'feature="sweep"'); fi
        rustc --edition 2021 -C opt-level=3 "${options[@]}" --crate-type=rlib --crate-name tennis_route core/src/lib.rs -o libtennis_route.rlib
        rustc --edition 2021 -C opt-level=3 --extern tennis_route=libtennis_route.rlib --crate-type=staticlib sim/bridge.rs -o librust_replay.a
        g++ -fopenmp "$object" librust_replay.a -ldl -lpthread -lm -l:libzstd.so.1 -l:libcrypto.so.3 -o "$mode"
    done
}
if [[ "$1" == corners ]]; then export CORNERS=1; fi
if [[ "$1" == turns ]]; then export COMPARE_TURNS=1; fi
if [[ "$1" == traces || "$1" == corners || "$1" == turns ]]; then
    python3 -B bench/paths.py "$d" "$base" "${@:2}"
    exit
fi
if [[ "$1" =~ ^(floor|sensor|sensorcircle|junction|single|oneproof|redgrid|geometry|randomone|newred|oneval|frontier|colour|fusion|onefusion|rare|tapes|centre|pressone|severe|onelane|onesight|cues|closeup)$ ]]; then
    python3 -B bench/single_setup.py "$d" "$1" "$2"
    (
        cd scratch
        g++ -std=c++17 -O3 -ffp-contract=off -fopenmp -Isim -I"$d/src" -c replay.cpp -o one.o
        compile_variants one.o "$@"
    )
    sha256sum scratch/play scratch/replay.cpp scratch/sim/{judge.inc,bridge.rs,world.hpp} >out/binaries.sha256
    if [[ -f scratch/release ]]; then sha256sum scratch/release >>out/binaries.sha256; fi
    if [[ "$1" == rare ]]; then
        python3 -B bench/rare.py "$d" "${@:2}"
        exit
    fi
    python3 -B bench/one.py "$d" "$@"
    python3 -B bench/lineup.py
    python3 -B bench/integrity.py
    exit
fi
# The controller is the only change. The simulator and checker remain byte-identical.
(
 cd scratch
 compile_variants "$base/scratch/play.o" "$@"
)
sha256sum scratch/play "$base/scratch/pace/play" "$base/scratch/play.o" > out/binaries.sha256
if [[ -f scratch/release ]]; then sha256sum scratch/release >>out/binaries.sha256; fi
python3 -B bench/trial.py "$d" "$base" "$@"
python3 -B bench/lineup.py
python3 -B bench/integrity.py
