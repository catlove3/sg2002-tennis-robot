#!/usr/bin/env bash
#SBATCH --job-name=b08-score
#SBATCH --partition=Debug
#SBATCH --time=00:20:00
#SBATCH --mem=8G
#SBATCH --cpus-per-task=12
#SBATCH --output=score-%j.log
source env.sh
build="build-$SLURM_JOB_ID"
mkdir -p "$build" "${SCORE_OUT:-evidence}"
flags=(-O3 -Wall -Wextra -Werror -ffp-contract=off -I../fusion)
gcc "${flags[@]}" -shared -fPIC ../fusion/fused_rvv_ops.c -lm -o "$build/libfused.so"
"$CROSS-gcc" "${flags[@]}" -static -march=rv64gc_xtheadvector -mabi=lp64d stream.c -lm -o "$build/stream"
pids=()
for index in "$@"; do
  "$PY" -u score.py "$index" "$build" > "$build/score-$index.log" 2>&1 &
  pids+=("$!")
done
rc=0
for pid in "${pids[@]}"; do wait "$pid" || rc=1; done
cat "$build"/score-*.log
exit "$rc"
