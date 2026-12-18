"""Decode the fixed, microsecond-resolution StarryOS startup record."""

import re


def require(condition, message):
    if not condition:
        raise ValueError(message)


FIELDS = "entry probe drivers fs net init prompt hook wifi".split()


def parse(text):
    pattern = "R09_STAGES v1 " + " ".join(k + r"=(\d{1,18})" for k in FIELDS)
    stages = re.findall("^" + pattern + "$", text, re.M)
    require(len(stages) == 1, "没有读到唯一的内核计时行")
    times = dict(zip(FIELDS, map(int, stages[0])))
    order = [times[k] for k in FIELDS[:6]]
    require(order[0] > 0 and order == sorted(order), "内核时序无效")
    require(all(t == 0 or t >= order[-1] for t in (times[k] for k in FIELDS[6:])), "用户态时序无效")
    require(not times["wifi"] or times["wifi"] >= times["hook"], "Wi-Fi 就绪时间无效")
    gaps = {}
    for idx in range(1, 6):
        gaps[FIELDS[idx]] = order[idx] - order[idx - 1]
    for key in ("prompt", "hook", "wifi"):
        gaps[key] = (times[key] - times["entry"]) if times[key] else None
    if gaps["prompt"] is not None:
        require(
            text.count("R09_SHELL ") == 1
            and f"R09_SHELL kernel_us={gaps['prompt']} counter_us={times['prompt']}" in text.splitlines(),
            "命令行计时校验失败",
        )
    else:
        require("R09_SHELL " not in text, "缺失提示符却给出用时")
    report = dict(counter_us=times, durations_us=gaps)
    clock = re.search(r"(?m)^R09_CLOCK uptime_us=(\d+) span_ns=(\d+) pid=(\d+)$", text)
    if clock:
        report["uptime_us"] = int(clock[1])
        require(max(times.values()) <= report["uptime_us"], "时钟不一致")
    return report


def display(report):
    times = report["counter_us"]
    hook, wifi = times["hook"], times["wifi"]
    if hook:
        print(f"开机约 {hook / 1e6:.3f} 秒，启动脚本执行完毕。M 模式下小车会停着等你。")
    if wifi:
        print(f"开机约 {wifi / 1e6:.3f} 秒，小车开始接受电脑连接。电脑连上后才能发指令。")
        if hook:
            print(f"这两个时刻相隔 {(wifi - hook) / 1e6:.3f} 秒。")
    print("计时从车载芯片复位附近开始，未直接测量电源开关。")
    elapsed = report["durations_us"]["prompt"]
    if elapsed is None:
        print("这次没有捕获命令行提示符")
    else:
        print(f"内核首行到命令行  {elapsed / 1e6:.3f} 秒")
    for name, label in (("entry", "内核首行"), ("prompt", "命令行")):
        if times[name]:
            print(f"  {label}  {times[name] / 1e6:.3f} 秒")
