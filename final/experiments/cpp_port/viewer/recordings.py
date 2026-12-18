"""读取仿真器的实时快照和迁移前保存的轨迹 CSV。"""

import csv
import json
import math
from pathlib import Path


def decode_frame(line):
    frame = json.loads(line)
    if not isinstance(frame, dict):
        raise ValueError("快照格式错误")
    for key in ("t", "ego", "vx", "rnorm", "h", "mpc", "plan", "agents"):
        if key not in frame:
            raise ValueError("快照缺少字段 " + key)

    def coordinates(values, size):
        if len(values) != size or not all(math.isfinite(v) for v in values):
            raise ValueError("坐标或时间无效")

    coordinates([frame["t"]], 1)
    coordinates(frame["ego"], 5)
    paths = [frame["mpc"], frame["plan"]]
    for agent in frame["agents"]:
        coordinates(agent["pose"], 5)
        paths.append(agent["pred"])
    for points in paths:
        for point in points:
            coordinates(point, 2)
    for key in ("vx", "rnorm", "h"):
        if frame[key] is not None:
            coordinates([frame[key]], 1)
    return frame


def read_csv(path):
    frames = []
    sizes = [(5.27, 1.95), (5.09, 1.88), (4.69, 1.90), (5.27, 1.95), (5.09, 1.88)]
    previous_y = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        slots = [(i, "a{}_".format(i)) for i in range(1, len(sizes) + 1)
                 if "a{}_x".format(i) in (reader.fieldnames or [])]
        for row in reader:
            def value(key):
                return float(row[key])

            def position(key):
                v = value(key)
                if not math.isfinite(v):
                    raise ValueError("轨迹坐标无效：" + key)
                return v

            agents = []
            current_y = {}
            for i, prefix in slots:
                if prefix + "valid" in row and not value(prefix + "valid"):
                    continue
                x, y, vx = (position(prefix + key) for key in ("x", "y", "vx"))
                if vx == 0 and y < -10:
                    continue  # 原场景库的空槽位
                length, width = sizes[i - 1]
                current_y[i] = y
                if prefix + "yaw" in row:
                    yaw = position(prefix + "yaw")
                else:
                    vy = 0.0
                    if prefix + "vy" in row:
                        vy = position(prefix + "vy")
                    elif i in previous_y and value("t") > frames[-1]["t"]:
                        vy = (y - previous_y[i]) / (value("t") - frames[-1]["t"])
                    yaw = math.atan2(vy, max(vx, 0.1))
                agents.append({"pose": [x, y, yaw, length, width], "pred": []})
            previous_y = current_y
            ego = [position(key) for key in ("ego_x", "ego_y", "ego_yaw")]
            frames.append({"t": position("t"), "ego": ego + [4.69, 1.85], "vx": value("ego_vx"),
                           "rnorm": value("rnorm"), "h": value("h_min"),
                           "agents": agents, "mpc": [], "plan": []})
    return frames


def load_recording(path):
    path = Path(path)
    if path.suffix.lower() == ".csv":
        frames = read_csv(path)
    else:
        with path.open(encoding="utf-8-sig") as stream:
            frames = [decode_frame(line) for line in stream if line.strip()]
    if not frames or any(b["t"] <= a["t"] for a, b in zip(frames, frames[1:])):
        raise ValueError("文件需要包含按时间递增的仿真帧")
    return frames


class LiveRecording:
    def __init__(self, path):
        self.path = path
        self.offset = 0

    def read(self):
        if not self.path.exists():
            return []
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            data = stream.read()
        end = data.rfind(b"\n") + 1
        frames = [decode_frame(line) for line in data[:end].splitlines()]
        self.offset += end
        return frames
