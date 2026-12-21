# SG2002 网球机器人 · 一米单球初赛

2026 年 AI 原点杯清华大学校内赛。此分支保存 12 月 17 日的单球任务，十球决赛见 [main](https://github.com/catlove3/sg2002-tennis-robot/tree/main)。

## 两个单球版本

| 时间 | 程序与配置 | 可核对的内容 |
| --- | --- | --- |
| 12 月 17 日 13:38 | [R09 link01](reference/prelim.elf) · [参数](config/race.toml) · [标定](config/pilot.toml) | 本分支完整源码与写卡程序配套，启动模式为手动待机 |
| 切换到十球之前 | [实卡备份](archive/pre-ten/) | 单独保留最后读到的单球程序、参数、标定和自动启动模式。未找到这次修改的完整源码 |

两份程序的摘要不同。现有记录无法确定正式参赛录像使用了哪一份。请按版本配套查阅，尤其注意抓取角度和行进速度的差别。

## 读代码

1. [任务入口](app/src/robot/prelim.rs) 读取参数，初始化相机、TPU、底盘和机械臂。
2. [单球控制](app/src/robot/prelim/plan.rs) 的 `out` 负责追球，`home` 负责抓球后向左找桶并投放。轮速和运动估计参与转向。
3. [模型 07](model/p2_07_near_cal.cvimodel) 和 [视觉推理](app/src/b08_infer.rs) 配套使用。

[构建、测试和文件校验](BUILD.md) · [全部文件摘要](SHA256SUMS)

源码取自初赛提交 `081739a878d1b2a03de977b431407dd11ffaeb85` 对应的 `link01` 构建目录。原目录复编的 ELF 主体与 13:38 写卡程序逐字节一致。
