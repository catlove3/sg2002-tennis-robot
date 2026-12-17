#!/usr/bin/env bash
#SBATCH --job-name=b08-audit
#SBATCH --partition=Debug
#SBATCH --time=00:10:00
#SBATCH --mem=4G
#SBATCH --cpus-per-task=1
#SBATCH --output=audit-%j.log
source env.sh
"$PY" -u audit.py
