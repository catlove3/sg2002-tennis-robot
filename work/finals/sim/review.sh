#!/bin/bash
# Run once in a new Slurm allocation prepared by review-stage.sh.
set -euo pipefail
unset TEN_CARD_RPM TEN_FIXED_BRAKE
source <(sed '/^declare -A build/,$d' run.sh)
mkdir reviewed
cp -r updated/src reviewed/
cp changes/*.rs reviewed/src/
for pair in updated:candidate reviewed:review; do
    dir=${pair%:*}
    list=${pair#*:}.sha256
    (cd "$dir"; sha256sum -c --quiet "../$list"; test "$(find src -type f | wc -l)" = "$(wc -l <"../$list")")
    ln -s ../replay/src/core/data "$dir/data"
    cp "$list" out/
done
python3 -B card_profile.py
python3 -B - <<'PY'
from pathlib import Path
from prepare import HEADER, episodes, replace_one

for name, batch, n in (("repeat", 1912118, 64), ("fresh", 1912119, 128), ("second", 1912120, 128)):
    rows = [",".join(HEADER), *episodes(batch, n)]
    Path(f"out/input-{name}.csv").write_text("\n".join(rows) + "\n")
sim = Path("shadow/sim")
text = replace_one((sim / "filtered.rs").read_text(), "max_frames: 18", "max_frames: verified::Options::TRACKED_FRAMES")
(sim / "review.rs").write_text(replace_one(text, "advance_m:0.055", "advance_m:0.070"))
PY
compile_controller updated &
a=$!
compile_controller reviewed &
b=$!
compile_physics shadow physics.o
wait "$a"
link_trial updated shadow/sim/review.rs physics.o installed
wait "$b"
link_trial reviewed shadow/sim/review.rs physics.o proposed
sha256sum installed proposed run.sh prepare.py stride.rs review.sh card_profile.py Decision.json >out/run.sha256
for sample in repeat360 fresh360 second360 fresh480; do
    cp "out/input-${sample%???}.csv" "out/input-$sample.csv"
    export TEN_FIXED_OPTICS=${sample: -3}
    for policy in installed proposed; do
        do_trial "$policy" "$sample"
    done
    if [[ "$sample" == fresh360 || "$sample" == second360 ]]; then
        cp "out/input-$sample.csv" "out/input-${sample%360}cap.csv"
        export TEN_CARD_RPM=120 TEN_FIXED_BRAKE=1
        do_trial installed "${sample%360}cap"
        # Hold the speed prior fixed and cross the two controllers with
        # fixed vs measured braking. Each trial uses the same scene file.
        export TEN_CARD_RPM=150
        cp "out/input-$sample.csv" "out/input-${sample%360}fixed.csv"
        do_trial installed "${sample%360}fixed"
        do_trial proposed "${sample%360}fixed"
        unset TEN_FIXED_BRAKE
        cp "out/input-$sample.csv" "out/input-${sample%360}feedback.csv"
        do_trial installed "${sample%360}feedback"
        do_trial proposed "${sample%360}cap"
        unset TEN_CARD_RPM
    fi
done
gzip -n out/*.csv
