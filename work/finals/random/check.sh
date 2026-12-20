#!/bin/bash
set -eu
cd "$(dirname "$0")/../../.."
source env.sh
export RUSTUP_TOOLCHAIN=stable CARGO_TARGET_DIR="$PWD/.local/prelim-cache/target"
export AKARS_CMODEL_DIR="$PWD/.local/cmodel"
export LD_LIBRARY_PATH="$AKARS_CMODEL_DIR/lib:${LD_LIBRARY_PATH:-}"
job=.local/fastboot/ten-random20
cp -a .local/fastboot/ten-single-seq/{app,kalman,core} "$job/"
debugfs -R 'cat /root/phase2-inbox/pilot.toml' "$job/blind/random.ext4" > "$job/app/pilot.toml"
cp work/finals/random/{race.toml,corners.rs} "$job/app/"
# Run the existing episode simulator with the card's tune in this host-only copy.
sed -e '/^    fn test_tune_and_cfg()/,/^    }/c\    fn test_tune_and_cfg() -> (Tune, Config) {\n        let t = Tune::parse(include_str!("../../../race.toml")).unwrap();\n        (t, t.apply(crate::config::load_checked(std::path::Path::new("pilot.toml")).unwrap()))\n    }' \
    -e 's/scale = ctrl.drive_scale(l, r, odom.pose);/scale = if std::env::var_os("BASELINE").is_some() { cfg.motor.speed_scale } else { ctrl.drive_scale(l, r, odom.pose) };/' \
    -e '$i\    include!("../../../corners.rs");' work/finals/hunt.rs > "$job/app/src/robot/prelim/hunt.rs"
cd "$job/app"
run_corners() {
    cargo test --offline --locked --features cmodel --lib random_corner_pairs -- --nocapture
}
echo "Original scale"
BASELINE=1 run_corners
echo "Cruise boost"
run_corners
