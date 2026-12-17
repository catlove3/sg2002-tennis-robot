#!/usr/bin/env bash
#SBATCH --job-name=b08-provenance
#SBATCH --partition=Debug
#SBATCH --time=00:10:00
#SBATCH --mem=4G
#SBATCH --cpus-per-task=1
#SBATCH --output=provenance-%j.log
source env.sh
"$PY" -u provenance.py
