#!/usr/bin/env bash
#SBATCH --job-name=b08-replay
#SBATCH --partition=Debug
#SBATCH --time=00:50:00
#SBATCH --mem=32G
#SBATCH --cpus-per-task=40
#SBATCH --output=cache-%j.log
set -euo pipefail
source env.sh
"$PY" -u cache.py "$@"
