# 怎样在离线环境复核

[控制和结果](README.md) · [复盘页面](review.html) · [起点校准](DETECTOR.md) · [完整性检查脚本](bench/integrity.py)

## 先看一个实际结果

直接在浏览器打开 `review.html`。无需服务器或联网。第一组下拉框切换试验与位置，第二组比较两套策略在同一局的动作。拖动时间轴或点抓取、投放等事件可检查转向、等待、视角和结果。复盘是离线模拟事件的可视化，绘图中的真值开关不影响控制器。第三组场地图中，三批点的坐标各自独立。一个点只代表一只桶的一种位置。末段可比较重复尝试、延迟和球框误差。

## 自包含的仿真源码

在解压后的 `decision` 目录执行。实际编译和仿真在 FUSE 的 Slurm 分配内完成。依赖 Linux、Bash、GNU coreutils、Python 3.11 以上、Rust 和支持 OpenMP 的 C++17 编译器，以及 libzstd.so.1、libcrypto.so.3。复核环境为 Python 3.13.5、rustc 1.99.1、g++ 14.2.0。普通主机仿真不依赖相机、TPU、车辆或神经网络权重。C906 交叉测试另需 RISC-V musl 目标、链接器和支持 c906fdv 的 QEMU。

[独立运行脚本](replay/run.sh)会先校验[模拟器文件](replay/sources.sha256)，在新的临时目录中编译，输出目录见首行 `OUTPUT=`。保留该目录可核验输入、原始逐局记录与配对结果。脚本结束码和目录里的 `status` 都应为 0。首次可以使用小样本。

```bash
bash replay/run.sh selected onesight 102 16 release-survey-twin5
bash replay/run.sh complete onelane 103 16 release-survey-twin5-rimedge
bash replay/run.sh selected audit 72 256 off stock release race poll10-race
```

第一条用 44 个桶位、每种扰动 16 组种子，分别运行已知桶位对照、抓后找桶对照和 V2。第二条使用正前方附近的 35 个位置。第三条是十球的短复核，每策略 8,192 局。想精确重放已归档作业时，用[重放程序](replay/repeat.py)读取原参数和控制器来源。`--show` 只打印要运行的命令，去掉它会编译、仿真，并将完整输入和各策略的逐局输出摘要与存档比对。

```bash
python3 -B replay/repeat.py 41909 --show
python3 -B replay/repeat.py 41891 --show
python3 -B replay/repeat.py 41737 --show
python3 -B replay/repeat.py 41812 --show
python3 -B replay/repeat.py 41904 --show
```

[41909](results/41909/slurm.log) 用独立模拟器复跑 [41807](results/41807/slurm.log) 的单球 55,296 局和七种策略。[41891](results/41891/slurm.log) 复跑 [41818](results/41818/slurm.log) 的十球 8,192 局和六种策略。输入与各策略的完整逐局输出 SHA-256 全部相同。[41933](results/41933/slurm.log) 还从空白目录调用包内的两个命令，先由脚本识别源码，再独立编译和比对，均已通过。浮点库、编译器和脚本版本可能影响重放的逐字节一致性。历史搜索快照较多，只有本包带有相应冻结源码及模拟入口的试验可直接重放。

[环境内的提交脚本](bench/send.sh)默认走原 FUSE 参考树，需要项目的 SSH 配置。带 `portable` 时会上传本包的模拟器子集，使用同一套编译工具。每次新建独立作业目录。示例如下。

```bash
bash bench/send.sh selected check
bash bench/send.sh selected checkpack
bash bench/send.sh complete check
bash bench/send.sh integrated decode
bash bench/send.sh selected portable audit 72 256 off stock release race poll10-race
```

## 选择哪个控制器

| 位置 | 用途 |
| --- | --- |
| [selected/core](selected/core/src/preview.rs) | V2，默认单球离线基线。已知和未知桶位分别构造路线，根据后端是否能在球图上读红桶选择观测流程 |
| [rolling/core](rolling/core/src/preview.rs) | V3，第二张起步图与移动重叠、合并远景和加入外圈搜索 |
| [complete/core](complete/core/src/preview.rs) | 联合版。增加抓球方向选择、外圈行驶方向取景与桶边观测。只有单球、未知桶位、后端支持同帧识桶时启用这组参数 |
| [core](core/src/preview.rs) | V1，保留首版单球与十球选线。独立重放时名为 `first` |
| [replay/pace](replay/pace/core/src/control.rs) | 上轮十球预测控制器。与本轮 `off` 的逐局输出作同一性检查 |
| [ahead](ahead/core/src/verified.rs) · [active](active/core/src/search.rs) | 时延补偿和搜索视点的对照 |
| [staging](staging/core/src/pickup.rs) · [crossing](crossing/core/src/control.rs) | 单独测试轮轴停车点以及观察点之间的补拍 |
| [calibrated](calibrated/core/src/scale.rs) · [fusion](fusion/core/src/anchor.rs) · [integrated](integrated/core/src/control.rs) | 球框尺度、起点校准、校准与移动起步组合 |

默认 Rust 构建不从环境变量选择调参模式。`sweep` 特性用于多组参数的对照，实际选择记录在作业参数里。`survey85` 表示旧版抓后扫描。`release-survey` 用选定控制但抓前没有红色通道。`release-survey-twin5` 增加同帧红色通道及每次 5 ms 的附加延迟。`rimedge` 让找桶图像再提供左右裁切边。十球的 `stock` 是冻结模拟器提供的参考程序，`pace` 是上轮预测策略，`release` 换控制，`race-off` 换路线，`race` 同时更换。各分支都没有车辆执行后端。

```bash
cargo test --locked --offline --release --manifest-path selected/core/Cargo.toml --lib
cargo test --locked --offline --release --manifest-path complete/core/Cargo.toml --features sweep --lib
```

[41806](results/41806/slurm.log) 的 V2 主机、调参构建和 C906 模拟测试分别通过 119、118、119 项。[41903](results/41903/slurm.log) 的联合版分别通过 127、126、127 项。[41904](results/41904/slurm.log) 对每局都保存总线与车轮摘要。联合版默认构建和显式参数构建的结果逐字节相同，其他六个已有策略与旧记录匹配。详见[校验摘要](evaluation/complete-proof.json)。

## 如何复核统计

每个作业的 `out/invocation.json` 包含参数。`source.sha256` 记录具体源码快照。普通批次在 `raw.sha256` 保存解压后原始 CSV 的摘要，在 `manifest.json` 保存归档文件摘要。每个场景按局号、位置、扰动组、重载标记和随机种子配对。独立判定有分歧就报错。投球后若发生故障，记失败。时间差采用双方都成功的样本，完成与接触采用全部启动。未使用旧榜封存集。

稀有接触复验在集群内逐行读取各策略输出，在 `rare.json` 保存每批原始输入和输出哈希，按扰动组和位置保存配对计数和时间和。每次有任一策略接触时，在 `contacts.csv.gz` 留下同一场景所有策略的结果。`clusters.csv.gz` 按共享扰动汇总，每一组包含 44 个位置。逐项重算、比对所有接触局和还原报告的命令如下。

```bash
python3 -B evaluation/accuracy.py
python3 -B evaluation/rare.py 41768 41769
python3 -B evaluation/rare.py 41812 41813
python3 -B evaluation/rare.py 41853 41854
python3 -B evaluation/rare.py 41905 41906 41907 41908
python3 -B evaluation/report.py
python3 -B evaluation/combined_report.py
python3 -B evaluation/phases.py
python3 -B evaluation/make_view.py
```

[四策略复盘](evaluation/PHASES.md)使用作业 41920 至 41928 的逐局记录，由 41935 核对压缩前后摘要和输入标识并重新分组。41936 和 41937 调换两版扫描方向，41938 再取四种情况都成功的样本。压缩包可直接重建这份报告。若需从逐局记录复核，先在分配的计算节点按原始参数重放各组，再将各次输出目录的名称按作业顺序传给 [matched.py](bench/matched.py) 或 [mirror.py](bench/mirror.py)。脚本在同级新作业目录执行，名义位置只用于分组。

统计区间以整组扰动为独立单位。对比两策略用时，先累加组内的共同成功局数和时间差，按总共同成功数求比率，再用组内时间差减去该组成功数乘以总比率估计残差。用残差标准差估计比率误差，报告约 95% 区间。置信区间没有包含几何模型误差、真实标定误差或未公布场地变化。

完整工作区另有逐局压缩文件。下面的脚本会用到原始记录或每个策略的详细分桶结果。

```bash
python3 -B evaluation/verify_release.py
python3 -B evaluation/verify_selected.py
python3 -B evaluation/verify_rolling.py
python3 -B evaluation/floor.py
python3 -B evaluation/geometry.py
python3 -B evaluation/sensors.py
python3 -B evaluation/calibration.py
python3 -B evaluation/integrate.py
python3 -B evaluation/latency.py
```

## 审计中发现的取景编号冲突

第一版外圈检查将整个 1400 至 1599 区间计入找桶，误覆盖了 `1500 + stage` 这次正常接近补拍。单球复核中，这会让抓后搜索对照的 3,454 条记录多记一次找桶，也会让 V2 的一个复合干扰局触发粗测距。已将 1500 至 1519 单独留给正常接近，并加上最窄视场、重拍上限、编号不重叠测试。见[取景编号](complete/core/src/single.rs)与[对照程序](bench/single_setup.py)。组合分支的受影响试跑已剔除。修复后用原样本重新编译、跑对照，输出按[校验脚本](evaluation/integrate.py)和[复核摘要](evaluation/complete-proof.json)核实。41891 是不经过单球改写的十球独立重放，保留其结果。

## 压缩包范围

压缩包包含源码、独立模拟器、图表、自检记录、重要结果、稀有接触的配对统计和取景输入示例。体量较大的逐局 CSV 和大部分按位置重复的 JSON 只在完整工作区保留。压缩包里的清单仍列出原始摘要，用于验证重跑。包内没有实车逐帧日志、照片、训练样本、认证材料或任何联网控制后端。
