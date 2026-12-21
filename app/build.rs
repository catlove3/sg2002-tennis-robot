use std::env;
use std::path::{Path, PathBuf};

const DEFAULT_TPU_SDK_DIR: &str = "toolchains/tpu-sdk-sg200x";

fn main() {
    link_b08();
    println!("cargo:rerun-if-env-changed=AKARS_TPU_SDK_DIR");
    println!("cargo:rerun-if-env-changed=AKARS_CMODEL_DIR");

    let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let cmodel = env::var_os("CARGO_FEATURE_CMODEL").is_some() && target_arch != "riscv64";
    if !cmodel && target_arch != "riscv64" {
        return;
    }

    let manifest_dir = env_path("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR");
    let tpu_sdk = if cmodel {
        env_path("AKARS_CMODEL_DIR").expect("set AKARS_CMODEL_DIR to TPU-MLIR third_party/CV18xx")
    } else {
        env_path("AKARS_TPU_SDK_DIR").unwrap_or_else(|| manifest_dir.join(DEFAULT_TPU_SDK_DIR))
    };
    let tpu_sdk_include = tpu_sdk.join("include");
    let tpu_sdk_lib = tpu_sdk.join("lib");

    require_dir("TPU SDK include", &tpu_sdk_include);
    require_dir("TPU SDK library", &tpu_sdk_lib);

    println!(
        "cargo:rerun-if-changed={}",
        tpu_sdk_include.join("cviruntime.h").display()
    );
    println!("cargo:rustc-link-search=native={}", tpu_sdk_lib.display());
    println!("cargo:rustc-link-lib=dylib=cviruntime");
    println!("cargo:rustc-link-lib=dylib=cvikernel");
    if cmodel {
        println!("cargo:rustc-link-lib=dylib=cvicmodel");
    }
    println!("cargo:rustc-link-lib=dylib=stdc++");
}

fn env_path(name: &str) -> Option<PathBuf> {
    env::var_os(name)
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
}

fn require_dir(label: &str, path: &Path) {
    assert!(
        path.is_dir(),
        "{label} directory does not exist: {}",
        path.display()
    );
}

fn link_b08() {
    use std::process::Command;
    let rv = env::var("CARGO_CFG_TARGET_ARCH").unwrap() == "riscv64";
    let prefix = if rv {
        let dir = env_path("AKARS_TOOLCHAIN_DIR").expect("set AKARS_TOOLCHAIN_DIR");
        format!("{}/bin/riscv64-unknown-linux-musl-", dir.display())
    } else { String::new() };
    let out = env_path("OUT_DIR").unwrap();
    let mut cc = Command::new(format!("{prefix}gcc"));
    if rv { cc.args(["-march=rv64gc", "-mabi=lp64d"]); }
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
