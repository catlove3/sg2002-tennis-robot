#!/usr/bin/env bash
# Create a private build tree. Never patch the source checkout.
set -euo pipefail
src=${1:?path to akars}
dst=${2:?new build directory}
here=$(cd "$(dirname "$0")" && pwd)
mkdir "$dst"
cp -r "$src"/{.cargo,akars.example.toml,Cargo.lock,Cargo.toml,build.rs,src,scripts,examples,tests} "$dst/"
cp "$here"/../fusion/akars_fused_bridge.rs "$dst/src/b08.rs"
cp "$here/b08_infer.rs" "$dst/src/"
cp "$here/b08_frame.rs" "$dst/examples/"
cp "$here"/../fusion/fused_rvv_ops.c "$dst/"
cat "$here/camera_test.rs" >> "$dst/src/bucket.rs"
echo 'pub mod b08;' >> "$dst/src/lib.rs"
sed -i '/    impl YoloModel {/i\    #[cfg(any(target_arch = "riscv64", feature = "cmodel"))]\n    include!("b08_infer.rs");' "$dst/src/tpu.rs"
sed -i '/^fn main() {/a\    link_b08();' "$dst/build.rs"
cat >> "$dst/build.rs" <<'RS'

fn link_b08() {
    use std::process::Command;
    let rv = env::var("CARGO_CFG_TARGET_ARCH").unwrap() == "riscv64";
    let prefix = if rv {
        let dir = env_path("AKARS_TOOLCHAIN_DIR").expect("set AKARS_TOOLCHAIN_DIR");
        format!("{}/bin/riscv64-unknown-linux-musl-", dir.display())
    } else { String::new() };
    let out = env_path("OUT_DIR").unwrap();
    let mut cc = Command::new(format!("{prefix}gcc"));
    if rv { cc.args(["-march=rv64gc_xtheadvector", "-mabi=lp64d"]); }
    assert!(cc.args(["-O3", "-ffp-contract=off", "-fPIC", "-c", "fused_rvv_ops.c", "-o"])
        .arg(out.join("b08.o")).status().unwrap().success());
    assert!(Command::new(format!("{prefix}ar")).arg("rcs").arg(out.join("libb08.a"))
        .arg(out.join("b08.o")).status().unwrap().success());
    println!("cargo:rerun-if-changed=fused_rvv_ops.c");
    println!("cargo:rerun-if-env-changed=AKARS_TOOLCHAIN_DIR");
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=b08");
    println!("cargo:rustc-link-lib=m");
}
RS
