# 构建与核验

仓库直接保存比赛构建时组装好的源码和解析后的 Cargo 锁文件。控制程序在 `app/`，几何、轮速及滤波代码在 `core/` 和 `kalman/`，配套服务源码在 `wifi/`。上游为 [chenlongos/akars 的 race 分支](https://github.com/chenlongos/akars/tree/20822289a4219abc180f47902d0ca7c0d5698614)。[TPU SDK](https://github.com/milkv-duo/tpu-sdk-sg200x/tree/6fa0d80a635db13b6b9dc061d68b8da0593b79f3) 由 Git 子模块固定版本。

## 编译主程序

在 Linux x86_64 上安装 Rust、Git、GCC、curl 和 tar，在仓库根目录执行下列命令。原构建使用 Rust 1.99.1 和玄铁 V3.4.0。首次准备会下载 RISC-V 目标和工具链。

```bash
git submodule update --init --recursive
bash app/scripts/setup.sh
bash app/scripts/build.sh --locked --bin prelim
```

已安装对应 SDK 和工具链时，可用绝对路径设置 `AKARS_TPU_SDK_DIR` 和 `AKARS_TOOLCHAIN_DIR`，直接执行最后一条命令。默认产物为 `app/target/riscv64gc-unknown-linux-musl/release/prelim`。这些命令只构建程序，不会写卡或启动机器人。

## 核对文件

```bash
sha256sum -c --quiet SHA256SUMS
readelf -l reference/prelim.elf | grep interpreter
head -c -16 reference/prelim.elf | sha256sum
```

[原卡程序](reference/prelim.elf) 保留了写卡前追加的 16 字节版本信息，包括 `AKARSR09` 和 8 字节时间戳。最后一条命令只计算 ELF 主体的摘要。换目录或工具链重编可能改变二进制布局。核对原始文件时以清单为准。

车端程序名为 `/usr/bin/prelim`。比赛参数位于 `/root/phase2-inbox/`，对应 [config/](config/)，模型位于 `/root/p2_07_near_cal.cvimodel`。应用测试还使用 `app/params.toml` 中的样例。运行依赖配套的 SG2002 系统和驱动。仓库不含系统镜像、配对证书和签名私钥。

## 在主机上运行测试

应用测试使用 TPU-MLIR 的 CV18xx 模拟库。将 `AKARS_CMODEL_DIR` 指向包含 `include/` 和 `lib/` 的 CV18xx 目录，然后执行下列命令。

```bash
export LD_LIBRARY_PATH="$AKARS_CMODEL_DIR/lib:${LD_LIBRARY_PATH:-}"
(cd app && cargo test --locked --lib --features cmodel)
(cd app && cargo test --locked --test uart --features cmodel)
(cd wifi && cargo test --locked)
(cd core && cargo test --locked --lib)
```

十球版通过 321 项测试，其中控制库 136 项、应用 177 项、串口 3 项、配套服务 5 项。
