# 随机十球 · 单红桶

## 55 档自动记忆版

第一盘无图，十次投放结束、停车后原位写入 512 字节的 `/root/phase2-inbox/prior.toml`，下一次上电直接加载。每盘覆盖上盘。各盘保持起始轮轴位置、朝向、桶位和球阵一致。每盘结束等几秒再断电，提前断电不会得到本盘完整记录。车按投放动作计数，实际入桶看现场。

根据抓取时刻的轮轴位姿向前投影 210 mm，投放时向前投影 300 mm。以首次投放为桶位，用相邻两次回桶的位置偏差估计途中平移误差。球位仅用于引导搜索，不要求按上一盘的顺序抓。轮轴航向漂移和滚动的球会影响估计。

```bash
bash work/finals/build.sh auto55 1 Either
python3 work/finals/random/prepare.py --auto55
bash work/finals/random/install.sh --auto55
```

## 固定 55 档无图版

**55 档**沿用无图版的赛场参数。追球或回桶时，两轮指令均至少为 90，电机输出系数从 50 提到 55。搜索、转向、近距离慢行、倒车和抓放时序保持原样。相同 64 局无图仿真中两版均完成十球，平均用时从 128.64 秒降到 124.79 秒。实车用时待测。

以下命令在本机项目根目录执行。前两行构建并打包，第三行写卡。已有 55 档包时只需第三行。照片版在第三行末尾追加先验文件路径。

```bash
bash work/finals/build.sh cruise55 1 Either
python3 work/finals/random/prepare.py --cruise55
bash work/finals/random/install.sh --cruise55
```

## 原速无图版和照片标点

基于 12 月 20 日 15:10 写卡回执和 3 分 55 秒实车版本。比赛程序是 `77b1840` 的 `prelim`，SHA-256 以 `ff401a6ed1a6` 开头。沿用当时的 `race.toml`、上电自动跑和高位退桶动作。车和桶可在任一角，球位未知。默认从镜像移除场地二的 `prior.toml`。车启动后按相机画面和轮轴里程选球，第一次投放后用红桶位置引导回程。

本机在项目根目录运行，沿用 `.local/fastboot/ten-single-final/card` 的私有镜像及原写卡器。无图版准备和写卡分两步。写卡会备份并替换原卡的 100 MiB 根分区，读回通过后弹出，开机直接跑。

```bash
python3 work/finals/random/prepare.py
bash work/finals/random/install.sh
```

若赛前允许照片，打开 [离线标点页](../photo.html)，依次点内墙四角、轮轴中心、正前方地面和桶底中心，可继续点 0 至 10 个球，下载配置。以下命令将指定文件装入镜像并写卡。

```bash
bash work/finals/random/install.sh /mnt/c/Users/USER/Downloads/prior.toml
```

`bash work/finals/random/check.sh` 在本机隔离副本中使用卡上参数和已有模拟器。四种车角、四种桶角、四种朝向，随机十球，5% 掉帧。同角时车在桶旁。无图及理想坐标先验各 64 局完成 640 球。仿真简化了抓取容差、碰撞和投放，未测实车成功率。
