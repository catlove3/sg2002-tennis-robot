#!/bin/bash
# Create the source bundle locally. Only run run.sh inside a Slurm allocation.
set -euo pipefail
umask 077
cd "$(dirname "$0")/../../.."
dest=${1:?provide a new empty directory name}
repo=${2:-.}
decision=work/B07/kalman/decision
mkdir "$dest"
for target in prior current; do
    if [[ "$target" == prior ]]; then
        rev=2743c23
        slot=release/timing
    else
        rev=f7fe942
        slot=candidate
    fi
    mkdir "$dest/$target"
    git -C "$repo" archive "$rev" "$decision/core/src" | tar -x -C "$dest/$target" --strip-components=5
    cp "$decision/ten/arm.rs" "$dest/$target/src/arm.rs"
    git -C "$repo" show "8d3e8de:work/finals/$slot/src.sha256" |
        sed -n 's|  core/src/|  src/|p' > "$dest/$target/verify.sha256"
    (
        cd "$dest/$target"
        sha256sum -c --quiet verify.sha256
        test "$(wc -l <verify.sha256)" = "$(find src -type f | wc -l)"
    )
done
cp -r "$decision/replay" "$dest/"
cp "$decision"/{bench/Decision.json,ten/paired.csv} work/finals/sim/{run.sh,prepare.py,stride.rs} "$dest/"
cp work/finals/sim/{study.sh,study.py} "$dest/"
cp work/finals/sim/retest.sh "$dest/"
mkdir "$dest/updated"
git -C "$repo" archive b9cb20b "$decision/core/src" "$decision/core/Cargo.toml" "$decision/core/Cargo.lock" |
    tar -x -C "$dest/updated" --strip-components=5
cp "$decision/ten/arm.rs" "$dest/updated/src/arm.rs"
(cd "$dest/updated" && find src -type f | LC_ALL=C sort | xargs sha256sum >core.sha256)
(cd "$dest/replay" && sha256sum -c --quiet sources.sha256)
diff -qr "$decision/core/data" "$dest/replay/src/core/data"
