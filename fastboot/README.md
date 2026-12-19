# AKA-00 启动时间和实车记录

**12 月 18 日计时版实测约 4.7 秒进入待机，约 11.1 秒开始接受电脑连接。** 12 月 19 日原卡已更新为[左上单桶轮轴补读版](../work/finals/encoder/README.md)，保留 M，通电后不会自行跑。比赛用 B 时直接进十球任务，不等电脑。打开相机、识别球、检查轮速和机械臂都需要时间。第 23 轮后实测 4.752 秒到待机，11.147 秒到无线服务。修复版首动时间待测。

## 现场操作

- 查看计时可在桌面「小车控制」输入 **P** 回车。**S** 查模式，**V** 查程序，当前版本的摘要以 `926310305e12` 开头。读取计时不需要调试线，也不需要跑车。电脑的 **U** 仍指向旧单球包。
- 比赛前若采用上电启动，车处于待机且已连接时按 **B** 回车，再按 **S** 核对 `auto`。B 保存设置，当次不会发车。从下次起，每次通电自动尝试一轮。赛后连回控制台，按 **M** 回车并用 **S** 确认 `manual`。**R** 会当场启动一轮。
- [开机脚本](../work/prelim/startup.sh)先执行 [R09 的模式选择](../work/prelim/race.rs#L276)，返回后才启动无线控制。B 下运行期间不能靠这个 Wi-Fi 窗口停车。十球程序首帧看到有效球就进入车轮、编码器和机械臂检查，否则再看一帧。两帧均未通过就停止。[上车代码](../work/finals/finals.rs#L934) · [场地与路线](../work/finals/README.md)
- [自动启动模拟](release/timing/auto-test.json)只在临时副本中设 B。断网的 C906 虚拟机自动进入图 1、Split、15109 的十球任务一次，因缺少 TPU 停止，随后才尝试启动无线服务。实车计数保持 22。

## 三次真机记录

以下均为秒。第一列已经使用优化后的计时内核和十球程序。后两列只改了 U-Boot 的等待值。

| 事件 | [保留 1 秒倒计时](release/timing/board.json) | [取消后第 1 次](release/timing/board-delay0-1.json) | [取消后第 2 次](release/timing/board-delay0-2.json) |
| --- | ---: | ---: | ---: |
| 板载计数到内核首行 | 3.737 | 2.742 | 2.742 |
| 板载计数到命令行提示符 | 5.661 | 4.670 | 4.668 |
| **板载计数到 M 待机** | **5.703** | **4.714** | **4.712** |
| 板载计数到 Wi-Fi 控制开始监听 | 12.132 | 11.129 | 11.112 |
| 课程口径，内核首行到命令行 | 1.923 | 1.928 | 1.926 |

两次新启动到待机平均 4.713 秒，较前一版缩短 0.990 秒。两次读数来自不同的启动，诊断前后轮次、程序摘要、参数和模式均不变。板载计数器从复位附近开始计时，没有同步拍摄电源开关。电脑连接和认证还会额外耗时。

[内核计时补丁](timing.patch)在首行日志前及设备探测、挂载、联网、启动首进程时采样。串口 0 的输出路径只匹配三个固定标记，分别为提示符、`P2_DEBUG_READY R09` 和 `P2_WIFI_READY`。在 M 下第二个标记代表开机程序已返回，在 B 下它出现在任务结束后。`/proc/p2_boot_us` 通过[车上只读诊断](../work/finals/boot_time.rs)返回，单位微秒。虚拟机对照两次控制台记录，测得的内核到提示符间隔相差 504 和 431 微秒。[对照和分区检查](release/timing/staged.json)

## 旧单球程序的第 20 和第 22 次

**旧车开机到首动只可粗估为约 12 秒**。下面两条来自不同轮次，无法计算 22 次的平均开机时间。计数在启动抓球程序前就递增，包含手动任务和失败尝试。日志每轮覆盖。

- 换内核前的备份中 `race.count` 为 22，`race.log` 长度为零。第 22 次计数文件创建和修改时间分别是 8.229、8.311 秒。文件系统时间按未校准的板载时钟估读，包含写入前的准备过程。无法从文件时间判定车轮首动。
- 在同一备份的旧数据块找回 `boot-00000020`，共有 252 条按时间递增的帧记录。以该轮应用自身启动为零，模型在 0.765 秒就绪，相机在 3.572 秒就绪。3.793 秒做出前进决策，3.912 秒的记录首次出现非零轮速，左右分别为 33 和 37 rpm。实际转动可能早于该次回读。
- 约 12 秒只用于判断量级。两轮的启动条件可能不同，写完计数至应用开始之间的耗时也未知。当前十球版的开机、观测及自检路径均有变化。真机上电到首动需要同一轮时间证据。

[旧卡摘要、原始帧及偏移](release/timing/prior-trials.json) · [计数与日志写入顺序](../work/prelim/race.rs#L286) · [时钟换算](../tgoskits/platforms/ax-plat/src/time.rs#L61)。本机恢复出的记录位于 `.local/fastboot/recovered-boot-00000020.log`，完整分区和配对资料留在私有目录。

## 系统改动和性能

[内核补丁](kernel.patch)将运行时文件放到内存文件系统，减少读取 ext4 时的时间戳写入，延后生成符号表文本，精简单页缺页处理和动态链接程序加载。控制台与开机程序并行启动。保留相机、TPU 和无线驱动，使用 [C906 向量上下文补丁](../work/A01/A01_1214_R24/context.patch)和 [LZ4 内核镜像](release/timing/fit.json)。原卡内核文件 14,181,032 字节，计时版 3,974,856 字节，缩小 72.0%。

U-Boot 从卡内加载操作系统。原版把启动倒计时设为 1 秒。把它调为 0 秒缩短了串口按键中断启动的时间。[板级配置](../chenlong/sdk_patch/build/boards/cv181x/cv1812cp_licheerv_nano_sd/u-boot/cvitek_cv1812cp_licheerv_nano_sd_defconfig#L12) · [厂商启动代码](https://raw.githubusercontent.com/sophgo/u-boot-2021.10/cv18xx-v4.1.x/common/autoboot.c) · [打包与反向还原验证](release/timing/bootdelay.json)。解压后的 U-Boot 只有 `bootdelay=1` 末位变成 0，重新压缩并更新校验，文件仍为 395,264 字节。

[同一十球系统副本的模拟对照](release/timing/benchmark.json)使用 C906 QEMU，两版交替各 4 次。表中取中位数，统计到开机后连续执行 4 次应用配置检查为止。磁盘请求和内存均为虚拟机读数。

| 指标 | 参考内核 | 优化计时版 |
| --- | ---: | ---: |
| 内核首行到命令行 | 3.541 秒 | 0.737 秒 |
| 4 次配置检查合计 | 1.855 秒 | 1.824 秒 |
| 读请求 | 3,205 | 2,941 |
| 写请求 | 849 | 565 |
| 空闲内存 | 489,866 KiB | 498,664.5 KiB |

写请求减少 33.5%，可用空闲内存增加约 8.6 MiB。配置检查的差别较小，样本有波动。尚未实测十球的帧率、行驶速度或入桶成绩。

待机到控制监听约 6.4 秒。[真机单独执行两次包校验](release/timing/board-validation.json)分别花了 6.04、5.92 秒，包含通信时间。重复校验是主要排查对象。[减少重复读取的试验](wifi-check.patch)只在模拟器运行，校验中位数从 1.562 秒降到 1.105 秒，5 类损坏样本均拒绝。[模拟结果](release/timing/wifi-experiment.json)未用于真车。

## 复核与回退

- 12 月 19 日只换了[十球应用](../work/finals/README.md#复核和回退)。单独恢复应用可保留相机内核和零秒倒计时。如需逐层还原，先处理应用，再按[相机内核回退说明](release/camera/README.md#实车核对与恢复)恢复计时内核，之后才能使用下方的 `BootDelay.ps1`。
- [安装回执](release/timing/install.json)列出内核、引导包、应用和备份的 SHA-256。计时版补回与原配对一致的更新公钥，保留模型 7、标定、配对、日志设置和 M 模式。已回读整个 100 MiB 系统分区并核对引导文件。后一次只换 `fip.bin`，电脑留有逐字节回读件。
- 原引导包在卡上叫 `fip.bak`，电脑备份为 `fip-before-delay.bin`。要恢复 1 秒倒计时，关车并将原卡插回原读卡器，在 Windows PowerShell 运行下列命令。脚本校验读卡器、盘号、布局及各文件摘要。仅在显示 `RESTORED` 后再执行弹出。

```powershell
Set-Location "$env:LOCALAPPDATA\aka00-device\fastboot-20261218"
.\BootDelay.ps1 -Action Restore
.\BootDelay.ps1 -Action Eject
```

如需回退内核，先恢复引导包。在相同目录中用 `ClockKernel.ps1 -Action Restore` 回退到 `starryos.p2`，再用 `card.ps1 -Action Restore` 回到原版 `starryos.r09`。系统分区备份是 `before-clock-20261218-200246.ext4`。实车运行后分区内容可能已变，先重新备份并按文件恢复应用，避免覆盖新日志和配对。

在项目根目录离线核对发布件和计时，不会发送小车指令。

```bash
sha256sum -c --quiet fastboot/SHA256SUMS
.venv/bin/python -B -m pytest -q fastboot/test_fastboot.py fastboot/test_timing_release.py work/prelim/test_boot_times.py
(cd work/prelim && /usr/bin/python3 -B -m unittest test_pit test_boot_times)
```

[构建脚本](build.sh)固定 tgoskits 提交并在隔离目录应用补丁。`prepare-timing` 只准备源码，`timing` 生成板级与模拟器内核，依赖本地工具链及固件缓存。[真机采样脚本](../work/finals/timing.py)需连上本车热点并有本机配对文件。它会校验手动模式和程序版本，随后查询计时和硬件状态。
