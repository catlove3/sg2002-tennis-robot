# SG2002 网球机器人 · 十球决赛

2026 年 AI 原点杯清华大学校内赛亚军队伍的十球程序。默认分支保存 12 月 20 日倒数第二次写卡的 **far60** 版本。单球程序见 [初赛分支](https://github.com/catlove3/sg2002-tennis-robot/tree/%E5%88%9D%E8%B5%9B)。

## 比赛配置

场地二，2.4 米见方，十球一桶。车从左下角朝上出发，目标桶在左上角。每次启动都从同一份 [prior.toml](config/prior.toml) 读取起点、朝向、球和桶的位置。坐标原点在左上角，单位为毫米。

| 参数 | 实际设置 |
| --- | --- |
| 直行速度 | 基础 PWM 缩放为 50。追球或回桶时，左右轮指令都达到 90 才提升到 60 |
| 远处红桶 | 红色连通域至少 400 像素，投影面积占比下限 0.0012，已知场地估距上限 3.40 米 |
| 启动 | [自动运行](config/race.mode)，机械臂与电机标定见 [pilot.toml](config/pilot.toml)，比赛参数见 [race.toml](config/race.toml) |

**实车记录**　这版曾在抓起球后出现原地抖动，原因未确认。此快照保留当时的控制逻辑，没有合入最后一次写卡的 65 档修改。

## 代码入口

- [决赛流程](app/src/robot/prelim/finals.rs) 读取场地文件，连接相机、TPU、编码器和机械臂。
- [十球控制](app/src/robot/prelim/hunt.rs) 中的 `step_seek`、`step_chase`、`step_return` 分别负责找球、追球和回桶。`drive_scale` 决定直行速度。
- [照片标点工具](courts/photo.html) 可下载后用浏览器打开，标记场地四角、车、桶和球，生成新的场地文件。另存有赛场原图的 [场地一](courts/field1.toml) 和 [场地二](courts/field2.toml) 布局。后者从右下出发，与本次写卡的起点不同。

[构建、测试和校验](BUILD.md) · [原卡程序](reference/prelim.elf) · [全部文件摘要](SHA256SUMS)

原提交为 `234e2ee89d5f783ef2264a9cc5326c85bee48211`。本分支保存组装后的 Rust 工程、模型和实际写卡配置。在原构建目录复编，ELF 主体与写卡程序逐字节一致。
