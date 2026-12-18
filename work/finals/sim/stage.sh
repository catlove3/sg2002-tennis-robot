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
    sed -n 's|  core/src/|  src/|p' "work/finals/$slot/src.sha256" > "$dest/$target/verify.sha256"
    (
        cd "$dest/$target"
        sha256sum -c --quiet verify.sha256
        test "$(wc -l <verify.sha256)" = "$(find src -type f | wc -l)"
    )
done
cp -r "$decision/replay" "$dest/"
cp "$decision"/{bench/Decision.json,ten/paired.csv} work/finals/sim/{run.sh,prepare.py,stride.rs} "$dest/"
(cd "$dest/replay" && sha256sum -c --quiet sources.sha256)
diff -qr "$decision/core/data" "$dest/replay/src/core/data"
