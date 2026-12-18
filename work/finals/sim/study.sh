#!/bin/bash
# Use the exact build and replay functions from the first comparison.
set -euo pipefail
source <(sed '/^declare -A build/,$d' run.sh)
python3 -B study.py
declare -A compilers
while read -r policy backend; do
    ln -s ../replay/src/core/data "$policy/data"
    compile_controller "$policy" &
    compilers[$policy]=$!
done < studies
compile_physics shadow paired.o &
physics=$!
compile_physics instrumented trace.o &
trace=$!
wait "$physics"
wait "$trace"
while read -r policy backend; do
    wait "${compilers[$policy]}"
    if [[ $backend == trace ]]; then
        link_trial "$policy" instrumented/sim/filtered.rs trace.o "case_$policy"
    else
        link_trial "$policy" "shadow/sim/$backend.rs" paired.o "case_$policy"
    fi
done < studies
sha256sum case_* run.sh prepare.py stride.rs study.py study.sh Decision.json > out/run.sha256
for sample in fixed360 extra fixed480; do
    if [[ $sample == extra ]]; then
        unset TEN_FIXED_OPTICS
    else
        cp out/input-extra.csv "out/input-$sample.csv"
        export TEN_FIXED_OPTICS=${sample#fixed}
    fi
    while read -r policy backend; do do_trial "case_$policy" "$sample" </dev/null; done < studies
done
gzip -n out/*.csv
