# Run "source env.sh" from Bash. Local tools stay separate from phase one.
export PHASE2_HOME="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -d "$PHASE2_HOME/.local/rustup/toolchains" ]]; then
    export RUSTUP_HOME="$PHASE2_HOME/.local/rustup"
    export CARGO_HOME="$PHASE2_HOME/.local/cargo"
fi
export PATH="$PHASE2_HOME/.local/bin:$PHASE2_HOME/.local/cargo/bin:$HOME/.cargo/bin:$PATH"
export ZIG_LOCAL_CACHE_DIR="$PHASE2_HOME/.local/zig-local"
export ZIG_GLOBAL_CACHE_DIR="$PHASE2_HOME/.local/zig-global"
if [[ -d "$PHASE2_HOME/.local/board/usr/bin" ]]; then
    export PATH="$PHASE2_HOME/.local/board/usr/bin:$PATH"
    export PKG_CONFIG_PATH="$PHASE2_HOME/.local/board/usr/lib/x86_64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
    export LD_LIBRARY_PATH="$PHASE2_HOME/.local/board/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [[ -x "$PHASE2_HOME/.local/board/usr/bin/clang-19" ]]; then
    export LIBCLANG_PATH="$PHASE2_HOME/.local/board/usr/lib/x86_64-linux-gnu"
    export CLANG_PATH="$PHASE2_HOME/.local/board/usr/bin/clang-19"
    export BINDGEN_EXTRA_CLANG_ARGS_riscv64gc_unknown_linux_musl="--sysroot=$PHASE2_HOME/akars/toolchains/xuantie-v3.4.0/sysroot"
fi
