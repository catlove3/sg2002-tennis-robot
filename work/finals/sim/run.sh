#!/bin/bash
# Run in a fresh Slurm workspace prepared by stage.sh.
set -euo pipefail
umask 077
export OMP_NUM_THREADS="${SLURM_CPUS_PER_TASK:?Slurm allocation required}" OMP_DYNAMIC=false
export PYTHONPATH="$PWD/replay/python" PYTHONDONTWRITEBYTECODE=1
export RUSTUP_HOME="$HOME/os-phase2/tennis-20261212/env/rustup"
export CARGO_HOME="$HOME/os-phase2/tennis-20261212/env/cargo"
export PATH="$CARGO_HOME/bin:$PATH" RUSTUP_TOOLCHAIN=1.99.1
unset TEN_FIXED_OPTICS
mkdir out
trap 'echo $? >out/status' EXIT
rustc -V
g++ -dumpfullversion
python3 -V
for src in prior current replay; do
    manifest=verify.sha256
    if [[ "$src" == replay ]]; then manifest=sources.sha256; fi
    (cd "$src"; sha256sum --quiet -c "$manifest")
done
python3 -B prepare.py
compile_physics() {
    g++ -std=c++17 -O3 -ffp-contract=off -fopenmp -I"$1/sim" -I"$1" -c "$1/replay.cpp" -o "$2"
}
compile_controller() {
    rustc --edition 2021 -C opt-level=3 --crate-type=rlib --crate-name tennis_route \
        "$1/src/lib.rs" -o "$1/libtennis_route.rlib"
}
link_trial() {
    rustc --edition 2021 -C opt-level=3 --extern "tennis_route=$1/libtennis_route.rlib" \
        --crate-type=staticlib "$2" -o "$4.a"
    g++ -fopenmp "$3" "$4.a" -ldl -lpthread -lm -l:libzstd.so.1 -l:libcrypto.so.3 -o "$4"
}
do_trial() {
    echo "START $1 $2"
    (cd replay/src; "../../$1" "../../out/input-$2.csv" "../../out/$1-$2.csv" ../../config)
    python3 -B - "$1" "$2" <<'PY'
import csv,sys,collections
rows=list(csv.DictReader(open(f'out/{sys.argv[1]}-{sys.argv[2]}.csv')))
assert all(int(r['disagree'])==0 for r in rows)
print('DONE',sys.argv[1:],len(rows),collections.Counter(r['outcome'] for r in rows))
PY
}
declare -A build
for source_dir in prior current staged jaw gap clock prior_drive current_drive hybrid; do
    ln -s ../replay/src/core/data "$source_dir/data"
    compile_controller "$source_dir" &
    build[$source_dir]=$!
done
compile_physics replay/src archive.o &
archive=$!
compile_physics shadow paired.o &
paired=$!
wait "${build[prior]}"
wait "$archive"
link_trial prior replay/src/sim/bridge.rs archive.o historical
do_trial historical original
wait "${build[current]}"
wait "$paired"
link_trial prior shadow/sim/bridge.rs paired.o baseline
link_trial current shadow/sim/filtered.rs paired.o filtered
wait "${build[staged]}"
link_trial staged shadow/sim/filtered.rs paired.o preopen
link_trial prior shadow/sim/quick.rs paired.o quick
experiments=(historical baseline filtered preopen quick)
for spec in jaw:oldjaw gap:nogap clock:tolerance prior_drive:drive_old current_drive:drive_new hybrid:drive_mix; do
    source_dir=${spec%:*}
    policy=${spec#*:}
    bridge=filtered
    if [[ "$source_dir" == prior_drive ]]; then bridge=bridge; fi
    wait "${build[$source_dir]}"
    link_trial "$source_dir" "shadow/sim/$bridge.rs" paired.o "$policy"
    experiments+=("$policy")
done
sha256sum "${experiments[@]}" run.sh prepare.py stride.rs Decision.json > out/run.sha256
for sample in original extra; do
    for policy in baseline filtered preopen quick; do do_trial "$policy" "$sample"; done
done
for policy in "${experiments[@]:5}"; do do_trial "$policy" extra; done
for rows in 360 480; do
    cp out/input-extra.csv "out/input-fixed$rows.csv"
    export TEN_FIXED_OPTICS="$rows"
    for policy in "${experiments[@]:1}"; do do_trial "$policy" "fixed$rows"; done
done
gzip -n out/*.csv
