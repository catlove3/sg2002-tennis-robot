#!/bin/bash
set -euo pipefail
source <(sed '/^declare -A build/,$d' run.sh)
for controller in prior current updated; do
    ln -s ../replay/src/core/data "$controller/data"
done
(cd updated; sha256sum -c --quiet core.sha256; cargo test --offline --locked --lib --quiet)
python3 -B - <<'PY'
from pathlib import Path
from prepare import HEADER, episodes, replace_one

rows = [",".join(HEADER), *episodes(1912117, 64)]
Path("out/input-fresh.csv").write_text("\n".join(rows) + "\n")
rows = [",".join(HEADER), *episodes(1912118, 64)]
Path("out/input-repeat.csv").write_text("\n".join(rows) + "\n")
sim = Path("shadow/sim")
text = (sim / "filtered.rs").read_text()
text = replace_one(text, "max_frames: 18", "max_frames: verified::Options::TRACKED_FRAMES")
text = replace_one(text, "advance_m:0.055", "advance_m:0.070")
(sim / "updated.rs").write_text(text)
text = replace_one(text, "tag:16,x:i32::from(tight)", "tag:16,x:0")
(sim / "nobrake.rs").write_text(text)
PY
compile_controller prior &
a=$!
compile_controller current &
b=$!
compile_controller updated &
c=$!
compile_physics shadow paired.o
wait "$a"
link_trial prior shadow/sim/bridge.rs paired.o baseline
wait "$b"
link_trial current shadow/sim/filtered.rs paired.o filtered
wait "$c"
link_trial updated shadow/sim/updated.rs paired.o revised
link_trial updated shadow/sim/nobrake.rs paired.o normal_brake
sha256sum baseline filtered revised normal_brake run.sh prepare.py stride.rs retest.sh Decision.json > out/run.sha256
cp updated/core.sha256 out/
for sample in fixed360 fresh360 repeat360 fresh480 fresh_lens; do
    input=fresh
    if [[ $sample == fixed360 ]]; then input=extra; fi
    if [[ $sample == repeat360 ]]; then input=repeat; fi
    cp "out/input-$input.csv" "out/input-$sample.csv"
    case "$sample" in
        *360) export TEN_FIXED_OPTICS=360 ;;
        *480) export TEN_FIXED_OPTICS=480 ;;
        *) unset TEN_FIXED_OPTICS ;;
    esac
    for policy in baseline filtered revised normal_brake; do do_trial "$policy" "$sample"; done
done
gzip -n out/*.csv
