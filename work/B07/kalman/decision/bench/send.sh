#!/bin/bash
# Fresh Slurm directory per job. Send only changed Rust sources and harness.
set -euo pipefail
cd "$(dirname "$0")/.."
source_tree=.
if [[ "$1" == complete || "$1" == crossing || "$1" == integrated || "$1" == ahead || "$1" == calibrated || "$1" == fusion || "$1" == staging || "$1" == rolling || "$1" == active || "$1" == selected ]]; then source_tree="$1"; shift; fi
tag=${1:?}; shift
span=00:25:00
partition=Debug
case "$tag" in
  final|confirm|joint|design|eliminate|contrast|routes|pressure|stress|measure|diagnose|junction|single|oneproof|redgrid|geometry|randomone|newred|oneval|frontier|colour|fusion|onefusion|tapes|centre|pressone|severe|onelane|onesight|cues|closeup|feedback|vsstock|mapstress) cores=32; span=01:55:00; partition=Long ;;
  matched|bestof|costcurve|rare|timing|sensor|sensorcircle|floor) cores=16; if [[ "$source_tree" != . && "$source_tree" != ahead ]]; then cores=8; fi; span=01:55:00; partition=Long ;;
  mirror|decode|check|traces|turns|corners) cores=2 ;;
  portable|checkpack) cores=8;span=01:55:00;partition=Long ;;
  tune|test|screen|sweep|refine|verify|audit) cores=64 ;;
  *) exit 2;;
esac
if [[ "$source_tree" != . && "$source_tree" != ahead && "$cores" -ge 32 ]]; then cores=16; fi
run="decision-$(date +%Y%m%d-%H%M%S)-$tag"
dir="os-phase2/tennis-20261212/work/B07/$run"
for x in "$@"; do [[ "$x" =~ ^[a-zA-Z0-9_.-]+$ ]] || exit 2; done
if [[ "$tag" == checkpack ]];then
    inputs=(bench replay selected/core/{data,src,Cargo.toml,Cargo.lock} results/{41891,41909}/out/{invocation.json,raw.sha256,manifest.json,source.sha256,status})
    script="replay/check.sh"
elif [[ "$tag" == portable ]];then
    inputs=(bench replay -C "$source_tree" core/src core/data core/Cargo.toml core/Cargo.lock)
    script="replay/run.sh ."
else
    inputs=(bench -C "$source_tree" core/src core/Cargo.toml core/Cargo.lock)
    script="bench/run.sh $tag"
fi
tar -czf - "${inputs[@]}" |
    ssh -o BatchMode=yes pacman.fuse "set -eu; umask 077; mkdir '$dir'; cd '$dir'; tar xzf -; sbatch --parsable --mem=10G -p$partition -c$cores --time=$span --job-name=decision-$tag -o slurm.log $script $*"
echo "$run"
