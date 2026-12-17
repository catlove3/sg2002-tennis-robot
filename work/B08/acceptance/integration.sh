#!/usr/bin/env bash
#SBATCH --job-name=b08-build
#SBATCH --partition=Debug
#SBATCH --time=00:25:00
#SBATCH --cpus-per-task=12
#SBATCH --mem=14G
#SBATCH --output=integration-%j.log
source env.sh
export AKARS_TOOLCHAIN_DIR="$ROOT/akars/toolchains/xuantie-v3.4.0"
export AKARS_TPU_SDK_DIR="$ROOT/akars/toolchains/tpu-sdk-sg200x"
export AKARS_CMODEL_DIR="$ROOT/.local/cmodel"
export CARGO_TARGET_DIR="$PWD/target" CARGO_NET_OFFLINE=true CARGO_BUILD_JOBS=10
unit="akars-$SLURM_JOB_ID"
bash integrate.sh "$ROOT/akars" "$unit"
cd "$unit"
cargo test --locked --offline --lib --features cmodel b08
cargo build --locked --offline --features cmodel --example b08_frame
cargo build --locked --offline --release --target riscv64gc-unknown-linux-musl --example b08_frame
file "$CARGO_TARGET_DIR"/riscv64gc-unknown-linux-musl/release/examples/b08_frame
echo "PASS akars integration"
