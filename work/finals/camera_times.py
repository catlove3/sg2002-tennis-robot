"""Measure the first two opens using the paired stationary L diagnostic only."""

from datetime import datetime
import json
import os
import re
import sys


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def sample(text):
    require(text.startswith("exit=0\n") and "R09_LOOK_DONE no_uart" in text.splitlines(), "静止观测未完成")
    init = re.findall(r"(?m)^INIT model=7 width=640 height=(360|480) camera_us=(\d+) model_us=(\d+)$", text)
    require(len(init) == 1, "没有相机启动计时")
    height, camera, model = map(int, init[0])
    frames = [s.split() for s in text.splitlines() if s.startswith("F ")]
    require(len(frames) == 16 and all(len(row) >= 26 for row in frames), "静止观测帧不完整")
    timestamps = [[int(s) for s in row[1:3]] for row in frames]
    require(
        min(camera, model) > 0
        and max(camera, model) <= timestamps[0][0]
        and all(a <= b for a, b in timestamps)
        and all(a[1] < b[0] for a, b in zip(timestamps, timestamps[1:])),
        "相机时间顺序异常",
    )
    return dict(
        model=7,
        width=640,
        height=height,
        camera_us=camera,
        model_us=model,
        first_frame_us=timestamps[0][0],
        first_result_us=timestamps[0][1],
        second_result_us=timestamps[1][1],
        frames=len(frames),
        frame_times_us=timestamps,
    )


def measure(c):
    from timing import TARGET, inspect, state, version

    before = state(c, False)
    require(before[2] == "manual", "当前不在待机模式")
    rev, digest = version(c)
    require(digest == TARGET, "程序不是当前十球计时版")
    runs = []
    for _ in range(2):
        require(state(c, False) == before, "车上状态改变")
        text = c.request("O", before[0])
        for line in text.splitlines():
            if line.startswith(("R09_ERROR", "INIT ", "R09_LOOK_DONE", "exit=")):
                print(line, flush=True)
        row = sample(text)
        print("first/second", row["first_result_us"], row["second_result_us"], flush=True)
        runs.append(row)
    require(state(c, False) == before and version(c) == (rev, digest), "复核失败")
    return dict(boot=inspect(c), observations=runs, motion_requested=False)


def main():
    from timing import CARD, LOGS, Connection

    os.umask(0o077)
    now = datetime.now().astimezone()
    data = measure(Connection(CARD / "wifi02/pc"))
    data["date"] = now.isoformat()
    LOGS.mkdir(parents=True, exist_ok=True, mode=0o700)
    path = LOGS / (now.strftime("%Y%m%d-%H%M%S-%f") + "-camera.json")
    with path.open("x") as out:
        json.dump(data, out, indent=2)
        out.write("\n")
    print(path.name)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, EOFError, OSError) as exc:
        sys.exit(str(exc))
