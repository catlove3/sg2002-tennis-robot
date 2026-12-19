"""Local profile preview and paired R09 modes and immediate autonomous trials."""

import argparse
import datetime as dt
import json
import os
from pathlib import Path
import re
from statistics import median
import sys
import tomllib

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CARD = ROOT / ".local/private-cards/aka00-device"
sys.path.insert(0, str(ROOT / "work/A11/A11_1214_R06"))
from control import Connection, require, sha  # noqa: E402

LOGS = CARD / "r09-trials"
FIELDS = "stamp_us now_us capture_us pre_us fwd_us post_us red_us phase n x y w h score area projected bin_x bin_area left right x_mm y_mm yaw error".split()


def profile(data):
    cfg = tomllib.loads(data)
    spec = (HERE / "src/settings.rs").read_text()
    bounds = {k: (int(lo), int(hi)) for k, lo, hi in re.findall(r"(\w+):\s*(-?\d+)\.\.=(\d+)", spec)}
    # Read the active fields from older profiles already installed on R09.
    for key in ("confirm_ms", "backoff_ms", "brake_ms"):
        cfg.pop(key, None)
    require(set(cfg) == set(bounds), "参数名不一致")
    for k, v in cfg.items():
        lo, hi = bounds[k]
        require(type(v) is int and lo <= v <= hi, f"{k} 必须在 {lo} 至 {hi} 之间")
    require(cfg["model"] in (0, 2, 4, 7), "未知模型")
    require(cfg["grab_milli"] < cfg["max_milli"], "抓取范围为空")
    require(data.isascii() and 32 <= len(data) <= 4096, "只允许 ASCII 参数文件")
    return cfg


def state(c, validate=True):
    head, data = c.request("I").split("\n", 1)
    version, key, count, mode = head.split(" ")
    require(version == "R09" and key == sha(data.encode()) and count.isdecimal() and mode in ("auto", "manual"), "获取配置失败")
    if validate:
        profile(data)
    return key, int(count), mode, data


def get_log(c, key):
    data = bytearray()
    total = None
    while True:
        head, part = c.request("J", key, len(data).to_bytes(4, "big")).split("\n", 1)
        size, offset = map(int, head.split())
        require(total in (None, size) and offset == len(data) and offset < size <= 2_097_152, "日志长度异常")
        total = size
        data.extend(part.encode())
        require(offset < len(data) <= size, "日志分片不完整")
        if len(data) == size:
            break
    require(data.startswith(b"TRIAL "), "缺少本轮标识")
    return data.decode()


def summary(text):
    frames = []
    sampled = "TRACE_SAMPLED " in text
    boot = False
    if "R09_STAGES " in text:
        from boot_times import display, parse
        try:
            display(parse(text))
            boot = True
        except ValueError as exc:
            print("开机计时未通过核对", exc)
    for row in text.splitlines():
        if boot and row.startswith(("R09_STAGES ", "R09_SHELL ", "R09_CLOCK ", "R09_BOOT ")):
            continue
        if row.startswith("SPEED "):
            print("速度档位、程序输入和底盘 PWM", row[6:])
            continue
        if not row.startswith("F "):
            print(row)
            continue
        tokens = row.split(maxsplit=len(FIELDS) + 1)
        require(len(tokens) == len(FIELDS) + 2, "帧字段数量异常")
        item = dict(zip(FIELDS, tokens[1:-1]))
        item["action"] = tokens[-1]
        frames.append(item)
    if "NO_PRAD" in text:
        print("舵机没有位置回读。请查看实际夹爪动作和入桶录像。")
    if "R09_ERROR " in text:
        reason = text.split("R09_ERROR ", 1)[1].splitlines()[0]
        print("本轮停止原因", reason)
    elif "RELEASE_CYCLE " in text:
        print("开爪指令已发送，是否入桶请以原视频为准。")
    for phase in ("ball", "bin"):
        group = [f for f in frames if f["phase"] == phase]
        if not group:
            continue
        start = int(group[0]["stamp_us"]) - int(group[0]["capture_us"])
        elapsed = (int(group[-1]["now_us"]) - start) / 1e6
        if sampled:
            print(phase, len(group), "条帧记录，长时间运行已抽样，不估算帧率")
        else:
            print(phase, len(group), "frames", round(elapsed, 3), "s",
                  round(len(group) / elapsed, 2) if elapsed else "-", "fps")
        latency = [int(f["now_us"]) - int(f["stamp_us"]) for f in group]
        print("取帧返回到决策的中位及最大延迟（毫秒）", median(latency) / 1000, max(latency) / 1000)
        forward = [f for f in group if f["action"].startswith("Drive(") and int(f["left"]) > 0 and int(f["right"]) > 0]
        if forward:
            print("前进时左右轮实测中位转速（rpm）", *(median(int(f[k]) for f in forward) for k in ("left", "right")))
        if phase == "ball":
            selected = [f for f in group if float(f["score"]) > 0]
            print("有效观测", len(selected), "多框", sum(int(f["n"]) > 1 for f in group))
            if selected:
                print(
                    "首末球心与末帧面积",
                    [(f["x"], f["y"]) for f in [selected[0], selected[-1]]],
                    selected[-1]["area"],
                )
            # Use signed wheel telemetry for braking travel, never command speed.
            # Work back from the final stationary confirmation, skipping light
            # steering or braking changes that belonged to an earlier approach.
            movement = [i for i, f in enumerate(group) if f["action"].startswith("Drive(")]
            if not sampled and group[-1]["action"] == "Pick" and movement and movement[-1] + 1 < len(group):
                first, last = group[movement[-1] + 1], group[-1]
                coast = int(last["x_mm"]) - int(first["x_mm"])
                print(
                    "最后制动至抓取确认的前向余滑估计（毫米）",
                    coast,
                    "制动面积、停稳面积",
                    first["area"],
                    last["area"],
                )
        else:
            visible = [f for f in group if int(f["bin_x"]) >= 0]
            if visible:
                print(
                    "首见红色区域时的车头角度估计",
                    visible[0]["yaw"],
                    "最大红色占比",
                    max(float(f["bin_area"]) for f in visible),
                )
        for f in group[-3:]:
            print(
                f["stamp_us"],
                f["action"],
                "rpm",
                f["left"],
                f["right"],
                "area",
                f["area"],
                "bin",
                f["bin_x"],
                f["bin_area"],
            )
    return frames


def archive(folder, key, data):
    path = folder / (key + ".toml")
    if not path.exists():
        with path.open("x", encoding="utf-8", newline="") as out:
            out.write(data)
    require(path.read_text() == data and sha(path.read_bytes()) == key, "配置存档不一致")


def sync_field(c, folder):
    """Read completed trials through the paired service. No motion or update requests."""
    from release import version

    key, count, boot, old = state(c, validate=False)
    revision, binary = version(c)
    receipt = folder / "field.json"
    previous = json.loads(receipt.read_text()) if receipt.exists() else {}
    snapshot = dict(count=count, mode=boot, profile=key, revision=revision, sha256=binary)
    if all(previous.get(k) == v for k, v in snapshot.items()) and (
        count == 0 or (previous.get("log") and (folder / previous["log"]).is_file())
    ):
        return
    archive(folder, key, old)
    print("配对成功，版本", binary[:12], "开机模式", boot, "轮次", count, flush=True)
    if count:
        if previous.get("count") == count and previous.get("log") and (folder / previous["log"]).is_file():
            snapshot["log"] = previous["log"]
        else:
            text = get_log(c, key)
            header = text.splitlines()[0].split()
            require(len(header) == 4 and header[2] in (f"debug-{count:08d}", f"boot-{count:08d}"),
                    "轮次改变，下一次刷新时读取最新日志")
            path = folder / f"field-{header[2]}-{sha(text.encode())[:12]}.log"
            if not path.exists():
                path.write_text(text)
            snapshot["log"] = path.name
            print("已收取", path.name)
            summary(text)
    snapshot["observed_at"] = dt.datetime.now().astimezone().isoformat()
    temp = folder / f".field-{os.getpid()}.tmp"
    temp.write_text(json.dumps(snapshot, indent=2) + "\n")
    temp.replace(receipt)


def run(action, c, data, folder, trial):
    key, count, boot, old = state(c, validate=False)
    if action in ("manual", "auto"):
        require(c.request("K", key, action.encode()) == f"boot={action}\n", "模式未确认")
        require(state(c, False) == (key, count, action, old), "开机模式回读失败")
        print("已保存，以后开机" + ("待机，按 R 回车跑一轮" if action == "manual" else "自动跑一轮"))
        return
    archive(folder, key, old)
    h = sha(data.encode())
    print("开机模式", "自动跑" if boot == "auto" else "待机", "已启动轮数", count)
    if action == "status":
        local = profile(data)
        print("模型", profile(old)["model"], "与本地不同的值（车上、本地）",
              {k: (v, local[k]) for k, v in profile(old).items() if v != local[k]})
        return
    if action == "tune":
        if old != data:
            require(c.request("T", key, data.encode()) == f"updated={h}\n", "调参失败")
        require(state(c) == (h, count, boot, data), "配置回读失败")
        archive(folder, h, data)
        print("PROFILE_VERIFIED", h, "抓取门槛", profile(data)["grab_milli"] / 1000)
        return
    ok = True
    if action in ("run-now", "approach-now"):
        print("本轮使用车上参数", key)
        kind = "race" if action == "run-now" else "approach"
        expected = f"debug-{count+1:08d}"
        print("正在启动一轮，等待小车自主结束。断线不会重发。", flush=True)
        reply = c.request("D", key, f"{kind} {count}".encode())
        require(reply in (f"finished={expected} ok=1\n", f"finished={expected} ok=0\n"),
                "没有收到本轮结束确认，请查看状态和日志")
        ok = reply.endswith("ok=1\n")
        print("本轮已结束" if ok else "本轮中止", expected, flush=True)
        text = get_log(c, key)
        require(text.startswith(f"TRIAL {kind} {expected} {key}\n"), "日志与本轮不匹配")
        action = "log"
    elif action == "log":
        text = get_log(c, key)
    else:
        text = c.request({"probe": "U", "look": "O"}[action], key)
        ok = text.startswith("exit=0\n")
    log = folder / f"{trial}-{action}.log"
    with log.open("x", encoding="utf-8", newline="") as fp:
        fp.write(text)
    print(log)
    summary(text)
    require(ok, "本轮未完成，日志已保存")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        choices="preview status sync probe look tune manual auto run-now approach-now log version update".split(),
        default="preview",
        nargs="?",
    )
    parser.add_argument("--digest")
    parser.add_argument("--build")
    args = parser.parse_args()
    os.umask(0o077)
    data = (HERE / "params.toml").read_text() if args.action in ("preview", "status", "tune") else ""
    h = sha(data.encode())
    if args.action == "preview":
        print("LOCAL_ONLY", h, json.dumps(profile(data)))
        return
    if args.action == "tune":
        profile(data)
        require(args.digest == h, "本地参数已改变，请重新预览")
    LOGS.mkdir(exist_ok=True, mode=0o700)
    now = dt.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    c = Connection(CARD / "wifi02/pc")
    if args.action == "sync":
        sync_field(c, LOGS)
        return
    if args.action in ("version","update"):
        from release import version, update
        if args.action == "version":
            print("当前程序",*version(c))
        else:
            name,revision,digest = update(c,args.build)
            with (LOGS / (now + "-update.json")).open("x") as fp:
                json.dump(dict(build=name, revision=revision, sha256=digest,
                               profile_sha256=state(c, False)[0],
                               verified_at=dt.datetime.now().astimezone().isoformat(),
                               motion_requested=False), fp, indent=2)
                fp.write("\n")
        return
    run(args.action, c, data, LOGS, now)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, EOFError) as error:
        sys.exit(str(error))
