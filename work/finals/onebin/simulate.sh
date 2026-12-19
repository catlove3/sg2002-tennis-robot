#!/bin/bash
# Run in a new Slurm directory alongside a completed sim/review.sh job.
set -euo pipefail
umask 077
previous=${1:-../cross}
cp -r "$previous"/{shadow,replay,config,run.sh,review.sha256} .
source <(sed '/^mkdir out/,$d' run.sh)
mkdir out reviewed
trap 'echo $? >out/status' EXIT
cp -r "$previous/reviewed/src" reviewed/
(cd reviewed && sha256sum -c --quiet ../review.sha256)
ln -s ../replay/src/core/data reviewed/data
source <(sed -n '/^compile_physics()/,/^declare -A build/{ /^declare -A build/!p; }' run.sh)

# Keep the controller's nominal two-landmark map. Remove the unused target
# only from the plant, both judges and the simulated camera.
python3 -B - <<'PY'
from pathlib import Path

def patch(name, old, new):
    file = Path("shadow", name)
    source = file.read_text()
    assert source.count(old) == 1, old
    file.write_text(source.replace(old, new))

patch("replay.cpp", "idx.size()*4;", "idx.size()*2;")
patch("replay.cpp", "scene=idx[job/4]", "scene=idx[job/2]")
patch("replay.cpp", "side_only:job%4", "side_only:2+job%2")
hook = "disturb(r,truth,p);"
patch("replay.cpp", hook, hook + """
    assert(r.field==1 && (side==2 || side==3));
    assert(route==(side==2 ? 33133 : 34142));
    const int absent=3-side;
    for(const auto& leg:true_chart.path)
        if(leg.bin && !leg.via)assert(leg.id!=absent);
    truth.bin[absent]=Point(50.,50.);
""")
patch("sim/world.hpp", "if(missing(80+i))continue;",
      "if(abs(truth.bin[i])>10. || missing(80+i))continue;")
PY
compile_controller reviewed &
controller=$!
compile_physics shadow physics.o
wait "$controller"
link_trial reviewed shadow/sim/review.rs physics.o single
sha256sum single run.sh shadow/{replay.cpp,sim/world.hpp,sim/review.rs} review.sha256 >out/run.sha256
unset TEN_FIXED_BRAKE
export TEN_FIXED_OPTICS=360
for sample in fresh360 second360 freshcap secondcap; do
    gzip -dc "$previous/out/input-$sample.csv.gz" | awk -F, 'NR==1 || $2==1' >"out/input-$sample.csv"
    if [[ $sample == *cap ]]; then export TEN_CARD_RPM=150; else unset TEN_CARD_RPM; fi
    do_trial single "$sample"
done
gzip -n out/*.csv
