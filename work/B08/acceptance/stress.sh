#!/usr/bin/env bash
#SBATCH --job-name=b08-stress
#SBATCH --partition=Debug
#SBATCH --time=00:30:00
#SBATCH --mem=18G
#SBATCH --cpus-per-task=24
#SBATCH --output=stress-%j.log
source env.sh
"$PY" -u stress.py "$@"
