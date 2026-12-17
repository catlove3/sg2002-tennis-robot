#!/usr/bin/env bash
#SBATCH --partition=Debug
#SBATCH --time=00:06:00
#SBATCH --mem=2G
#SBATCH --cpus-per-task=1
#SBATCH --output=regress-%j.log
source env.sh
mkdir -p "build-$SLURM_JOB_ID"
cd "build-$SLURM_JOB_ID"
tar -xzf ../original.tar.gz fusion/fused_rvv_ops.c
grep ' fusion/fused_rvv_ops.c$' ../before.sha256 | sha256sum -c -
for arch in host rv64gc_xtheadvector; do
  cc=(gcc)
  run=()
  if [[ $arch != host ]]; then
    cc=("$CROSS-gcc" -static -march="$arch" -mabi=lp64d)
    run=("$QEMU" -cpu thead-c906)
  fi
  for revision in before after; do
    if [[ $revision == before ]]; then
      src=fusion
    else
      src=../../fusion
    fi
    "${cc[@]}" -O3 -ffp-contract=off -I"$src" ../regress.c -lm -o "$revision"
    echo "$revision $arch"
    rc=0
    "${run[@]}" "./$revision" || rc=$?
    if [[ $revision == after ]]; then test "$rc" = 0; else test "$rc" = 1; fi
  done
done
