#!/usr/bin/env bash
#SBATCH --job-name=b08-cal
#SBATCH --partition=Debug
#SBATCH --time=00:20:00
#SBATCH --mem=14G
#SBATCH --cpus-per-task=8
#SBATCH --output=cal-%j.log
source env.sh
"$PY" -u calibrate.py "$@"
