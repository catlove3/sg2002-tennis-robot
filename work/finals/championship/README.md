# 冠亚军争夺赛 · 三局两胜

两场均为 2.4 米方场，按 12 月 20 日现场投影图的围挡中线作透视校正。坐标从图中估计，以左上角为原点，向右、向下为正，单位为毫米。起点取图中车标中心，朝向均为正上方。

| 场地 | 起点 | 目标桶 | 首次搜索 |
| --- | --- | --- | --- |
| [场地一](field1.toml) | 左下 (250, 2150) | 右上 (2150, 250) | 向右 |
| [场地二](field2.toml) | 右下 (2150, 2150) | 左上 (250, 250) | 向左 |
| [场地二左下起步](field2-left.toml) | 左下 (250, 2150) | 左上 (250, 250) | 向右 |

两场的十球相同。上下排纵坐标为 500、1900，各排横坐标为 500、1200、1900。中排纵坐标为 1200，横坐标为 250、725、1675、2150。

## 场地二左下起步 · 60 档远桶版

桶位仍在左上。追球和回桶的高速直行输出为 60。决赛构建把红色连通域最小面积设为 400 个全分辨率像素，投影面积比例下限为 0.0012，已知场地的估距上限为 3.40 m。持球旋转搜桶时，允许观测桶心与记忆位置相差 1.85 m。保留原刹车、抓放时序和每次从固定先验启动的方式。小红色干扰物也更容易进入候选，须现场核对。

```bash
bash work/finals/build.sh far60 1 Either
python3 work/finals/random/prepare.py --far60
bash work/finals/random/install.sh --far60
```

## 历史 55 档

使用 [55 档固定先验版](../random/README.md)。每次上电直接跑，均从同一份场地图开始。实时视觉和卡尔曼跟踪只在当盘更新，结束时不写回先验。各盘复现起点和朝向。

在项目根目录使用原 55 档构建产物 `.local/fastboot/ten-cruise55/out/prelim`（提交 `360f157`，程序 SHA-256 前缀 `d9d6a336f9d8`）生成两份独立镜像。分场后用对应场号写一份卡。以下最后一行以场地一为例，场地二按图右下起步用 2，现场允许左下起步时用 2-left。

```bash
python3 work/finals/random/prepare.py --field 1
python3 work/finals/random/prepare.py --field 2
python3 work/finals/random/prepare.py --field 2-left
bash work/finals/random/install.sh --field 1
```
