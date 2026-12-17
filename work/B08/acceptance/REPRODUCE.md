# FUSE 复现说明

2026 年 12 月 15 日验收使用 FUSE 的 CPU 分区。源码和原数据所在项目为 `$HOME/os-phase2/tennis-20261212`，旧基线在 `work/vision-opt`，本次隔离区在 `work/b08-review-1215/acceptance`。原始输入图、逐帧输出、训练权重及完整 ONNX 仍在项目内。导出包只包含模型、程序、源码与汇总数据。

## 核对本次结果

在 FUSE 验收目录中提交。查看汇总不需要重新微调或解压数据集。核对脚本还需要项目中的原厂模型和同级 `../deliverables_phase2/` 下的 7 个原始候选。

```bash
cd "$HOME/os-phase2/tennis-20261212/work/b08-review-1215/acceptance"
sbatch -p Debug -c 2 --mem=2G -t 00:05:00 --wrap='source env.sh && "$PY" -B verify.py && "$PY" -B test_eval.py'
```

`evidence/score-i.json` 记录第一轮一致性对照，`evidence/rerun/score-i.json` 记录重跑。核对时逐字段比较，只有作业号允许不同。`evidence/pipeline-i.json` 使用 akars 自带的静态图片输入，`stress-i.json` 是同一输入程序的四种扰动。分组汇总存在交叉，整集帧数只计算一次。`diagnose-i.json` 中各阈值的数组依次为 TP、FP、存在误检的负图数、F1。`single-i.json` 中数组依次为图数、真值数、TP、FP、存在误检的负图数。

## 在新目录重新实验

沿用项目现有的 `env/`、`.local/cmodel`、`akars`、玄铁工具链、`vision-opt/py_latest` 与 `qaopd-train`，见 [env.sh](env.sh)。新的父目录位于项目 `work/` 下，复制 `scripts/`、`fusion/` 和 `acceptance/` 中的源码、`before.sha256`、`original.tar.gz`，保留相对位置。使用空的运行目录，避免覆盖成绩。以下每一组在前置作业成功后再执行。批量工作通过 Slurm，运行中的总 CPU 数遵守项目配额。

```bash
mkdir -p evidence
sbatch regress.sh
sbatch bridge.sh
sbatch bench.sh
sbatch integration.sh
sbatch qat_smoke.sh
for i in 1 4 7; do sbatch tune.sh "$i" "near$i"; done
for i in 0 1 2 3 4 5 6 7; do sbatch cache.sh "$i"; done
```

`tune.sh` 从原有 best.pt 冻结骨干训练，导出原始检测头并编译。若训练和导出已完成，仅需重试编译，可用 `sbatch tune.sh 7 near7 --compile-only`。本次训练成功后首次编译受 Python 3.12 的模块路径影响，隔离 TPU-MLIR 的 Python 3.10 路径后按此方式补完。QAT 小样本测试在另一个目录执行，以训练集里的 12 张和其中 4 张验证保存、重载与导出，不用这些分数报告精度。

```bash
for i in 1 4 7; do
  sbatch calibrate.sh "$i"
  sbatch cache.sh "$((i+10))" --model "near$i/compiled/tennis.cvimodel"
done
sbatch calibrate.sh 4 --untuned
sbatch stress.sh generate
```

校准结束后执行下组。对照编号 34 复用旧 04 的 ONNX，仅换校准集。所有校准均使用 MSE 和偏差修正。

```bash
for i in 1 4 7; do sbatch cache.sh "$((i+20))" --model "near$i-cal/compiled/tennis.cvimodel"; done
sbatch cache.sh 34 --model orig4-cal/compiled/tennis.cvimodel
sbatch audit.sh
```

在缓存、集成、扰动生成均成功后，按下列顺序分别提交。保留模型编号，`cache.sh` 拒绝覆盖已有缓存。第一轮测试的 0 至 7 指原厂及原 7 个候选。11、14、17 为 01、04、07 微调，21、24、27 为微调再改校准。输入图片缓存目录中的数字只用作实验标识。

```bash
ids=(0 1 2 3 4 5 6 7 11 14 17 21 24 27 34)
sbatch provenance.sh
sbatch -c 16 score.sh "${ids[@]}"
sbatch -c 16 --export=ALL,SCORE_OUT=rerun score.sh "${ids[@]}"
sbatch -p Debug -c 32 --mem=18G -t 00:30:00 --array=0-7,11,14,17,21,24,27,34%8 --wrap='bash pipeline.sh "$SLURM_ARRAY_TASK_ID"'
sbatch -p Debug -c 24 --mem=16G -t 00:30:00 --array=0-7,11,14,17,21,24,27,34%8 --wrap='bash stress.sh "$SLURM_ARRAY_TASK_ID"'
```

```bash
for i in 1 2 7 24 27; do sbatch -c 40 --output=diagnose-%j.log pipeline.sh "$i" --diagnose; done
# 对应诊断记录写完后再提交
for i in 2 24 27; do sbatch -c 40 single.sh "$i"; done
```

模型 0 走 akars 自带解码。其余模型必须是 `reg_max=1`、单类、线性距离和原始 logit 的张量。若新增模型，须独立核对张量语义、布局和候选数。`score.py` 使用 NumPy、主机 C、QEMU 三方比对，`pipeline.py` 通过 CModel 跑真实 Rust 调用链。前者的输入沿用旧评测的 RGB 缩放和有限范围 I420，后者由 akars 将 JPEG 或 PNG 变为全范围 I422，再从 640×480 转换到模型分辨率。两路数字不能混用。

首次验收的具体作业号及摘要固定在证据和 `comparison.csv` 中。`verify.py` 用来核对本次归档，重新训练的作业号、浮点训练结果、二进制哈希可能变化，应另存新结果。
