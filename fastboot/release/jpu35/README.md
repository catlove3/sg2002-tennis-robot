# 第 35 轮后的相机内核

第 35 轮日志有 6047 帧和 24 次取图 I/O 错误，约每 252 帧一次。内核相机驱动的注释记录过 JPEG 结束标记恰好落在 256 字节页尾时，解码器缺少可预读数据的问题。原日志没有 JPEG 长度、解码器寄存器或内核串口记录，不能由报错频率确定根因。112.881 至 123.451 秒之间另有一次 10.57 秒的记录间隔，没有相应的取图报错。

[解码补丁](../../jpu-eoi.patch)为输入缓冲多分配一页。JPEG 恰好占满整页时，在结束标记后多交给硬件一个零字节，补零到页尾并清理对应缓存。未改变原 JPEG 字节、重试次数和轮询时限。

用 `bash fastboot/build-camera.sh build` 准备独立源码并构建。把 [Rust 测试](../../test_jpu_stream.rs) 复制到临时目录的 `bsp-tuned/src/jpu/`，在该目录运行 `rustc --edition=2024 --test -O test_jpu_stream.rs -o test_stream && ./test_stream`。覆盖 3071 种输入长度，同时分配 640 × 480 的双字节像素输出缓冲。启动包经 FIT 和 LZ4 解包比对，C906 模拟器副本已进入第 36 轮。模拟器不包含实车 USB 相机和 TPU，实车报错率待测。

Windows 本机安装目录里保留了更新前的 `before-jpu35-20261219-202551.uimg` 和只读备份工具 `Read-Track35.ps1`。卡上旧内核为 `starryos.cam`。需要单独回退内核时可在原安装目录用 [JpuKernel.ps1](../../JpuKernel.ps1) 的 `-Action Restore`。恢复会保留应用的上电自动跑设置。

[内核回读](install.json) · [启动包摘要](fit.json) · [本轮程序](../../../work/finals/track/README.md)
