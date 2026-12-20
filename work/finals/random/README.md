# 随机十球 · 单红桶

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
