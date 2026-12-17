#!/usr/bin/env bash
#SBATCH --job-name=b08-bench
#SBATCH --partition=Debug
#SBATCH --time=00:08:00
#SBATCH --mem=2G
#SBATCH --cpus-per-task=1
#SBATCH --output=bench-%j.log
source env.sh
mkdir -p evidence
"$PY" ../fusion/profile_rvv_asm.py evidence/rvv_asm_report.json
"$PY" ../fusion/bench_rvv_fusion.py
echo "PASS diagnostics"
