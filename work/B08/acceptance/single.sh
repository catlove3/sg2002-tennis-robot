#!/usr/bin/env bash
#SBATCH --job-name=b08-single
#SBATCH --partition=Debug
#SBATCH --time=00:30:00
#SBATCH --mem=18G
#SBATCH --cpus-per-task=32
#SBATCH --output=single-%j.log
source env.sh
"$PY" -u single.py "$@"
