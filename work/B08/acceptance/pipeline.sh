#!/usr/bin/env bash
#SBATCH --job-name=b08-akars
#SBATCH --partition=Debug
#SBATCH --time=00:30:00
#SBATCH --mem=18G
#SBATCH --cpus-per-task=32
#SBATCH --output=pipeline-%j.log
source env.sh
"$PY" -u pipeline.py "$@"
