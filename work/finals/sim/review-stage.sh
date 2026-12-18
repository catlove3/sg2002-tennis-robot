#!/bin/bash
# Assemble locally from immutable release manifests and the current source.
set -euo pipefail
umask 077
cd "$(dirname "$0")/../../.."
dest=${1:?new directory relative to the project root}
bash work/finals/sim/stage.sh "$dest" "${2:-.}"
cp work/finals/sim/{card_profile.py,review.sh} "$dest/"
mkdir "$dest/changes"
cp work/B07/kalman/decision/core/src/{coast,control,grasp,tracking_tests,verified}.rs "$dest/changes/"
for slot in candidate review; do
    sed -n 's|  core/src/|  src/|p' "work/finals/$slot/src.sha256" >"$dest/$slot.sha256"
done
