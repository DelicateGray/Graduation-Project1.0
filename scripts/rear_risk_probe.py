# -*- coding: utf-8 -*-
"""重建第三章 MCTS 的早期风险图与逐动作风险暴露，用于定位左右横摆。

只读 CarSim 轨迹 CSV（不修改运行器），按当前 C++ 源码逐条复现：
  * build_early_risk_grid 的幅值与宽度（early_risk_map.hpp）
  * MCTS 六段纯跟踪积分与 Re/Rf/risk 评分（long_horizon_planner.cpp）

用途：把一次重规划的动作序列价值拆到「前车 / 后车」两类参与者上，
判断横摆是否由后车在空间风险图中的“静态管道”引起。
"""
import argparse
import csv
import math
import os

import numpy as np

# ---- 与 rp_default_config / v2 场景一致的常量 -----------------------------
LW = 3.5
PREVIEW = 15.0
KP = 0.4
DV_CMD = 5.0
A_MIN, A_MAX = -4.0, 3.0
DELTA_MAX = 0.5
V_MAX = 33.0
LF, LR = 1.05, 1.61
L = LF + LR
W_RISK, W_SPEED = 200.0, 40.0
COMFORT = np.array([-300.0, -30.0, -250.0])   # 横纵同时 / 仅纵向 / 仅横向
GAMMA = 0.7
K_LAT = np.array([0, 0, 0, 1, 1, 1, -1, -1, -1])
K_LON = np.array([1, 0, -1, 1, 0, -1, 1, 0, -1])
N_PLAN = 61
DT = 0.05
SUBSTEPS = 10
REF_DT = 0.05
V_DES = 60.0 / 3.6

GRID = dict(x_min=-10.0, x_max=120.0, y_min=-10.0, y_max=10.0, nx=150, ny=60)


def read_trace(path):
    with open(path, encoding="utf-8-sig") as fh:
        rows = list(csv.DictReader(fh))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def frame_at(trace, t):
    idx = int(round(t / 0.025))
    return {k: v[idx] for k, v in trace.items()}


def predictions(trace, t, slots=5):
    """外部 oracle 预测：本批场景周车匀速，故 p2 = 当前位置 + 速度×τ 即真值。"""
    f = frame_at(trace, t)
    tau = REF_DT * np.arange(1, N_PLAN)
    out = []
    for i in range(1, slots + 1):
        if f.get("a%d_valid" % i, 0.0) < 0.5:
            out.append(None)
            continue
        x0, y0 = f["a%d_x" % i], f["a%d_y" % i]
        vx = f["a%d_vx" % i]
        vy = f.get("a%d_vy" % i, 0.0)
        out.append(dict(slot=i, x0=x0, y0=y0, vx=vx, vy=vy,
                        x=np.concatenate(([x0], x0 + vx * tau)),
                        y=np.concatenate(([y0], y0 + vy * tau))))
    return f, out


def build_fields(ego_x, paths, grid=GRID):
    """返回 (xs, ys, 每车归一化场列表, 归一化峰值)。"""
    xs = ego_x + grid["x_min"] + (grid["x_max"] - grid["x_min"]) * np.arange(grid["nx"]) / (grid["nx"] - 1)
    ys = grid["y_min"] + (grid["y_max"] - grid["y_min"]) * np.arange(grid["ny"]) / (grid["ny"] - 1)
    X = xs[None, None, :]
    Y = ys[None, :, None]
    fields = []
    for p in paths:
        if p is None:
            fields.append(None)
            continue
        arc = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(p["x"]), np.diff(p["y"])))))
        rem = arc[-1] - arc
        sigma2 = 2.0 * (0.05 * arc + 0.5) ** 2
        amp = 5e-4 * rem * rem
        d2 = (X - p["x"][:, None, None]) ** 2 + (Y - p["y"][:, None, None]) ** 2
        k = np.argmin(d2, axis=0)
        d2min = np.take_along_axis(d2, k[None], axis=0)[0]
        a = np.take_along_axis(amp[:, None, None] * np.ones_like(d2), k[None], axis=0)[0]
        s2 = np.take_along_axis(sigma2[:, None, None] * np.ones_like(d2), k[None], axis=0)[0]
        fields.append(a * np.exp(-d2min / s2))
    total = np.zeros((grid["ny"], grid["nx"]))
    for f in fields:
        if f is not None:
            total += f
    peak = float(total.max())
    if peak > 1e-9:
        fields = [None if f is None else f / peak for f in fields]
    return xs, ys, fields, peak


def bilinear(G, xs, ys, qx, qy):
    if G is None or qx < xs[0] or qx > xs[-1] or qy < ys[0] or qy > ys[-1]:
        return 0.0
    j = min(max(int(np.searchsorted(xs, qx)) - 1, 0), len(xs) - 2)
    i = min(max(int(np.searchsorted(ys, qy)) - 1, 0), len(ys) - 2)
    tx = (qx - xs[j]) / (xs[j + 1] - xs[j])
    ty = (qy - ys[i]) / (ys[i + 1] - ys[i])
    return ((1 - ty) * ((1 - tx) * G[i, j] + tx * G[i, j + 1]) +
            ty * ((1 - tx) * G[i + 1, j] + tx * G[i + 1, j + 1]))


def roll(state, action, root_lane):
    s, d, yaw, v = state
    d_tgt = (root_lane + K_LAT[action]) * LW
    v_cmd = min(max(v + K_LON[action] * DV_CMD, 0.0), V_MAX)
    dd = d_tgt - d
    dsp = math.sqrt(max(PREVIEW * PREVIEW - dd * dd, 1.0))
    alp = math.atan2(dd, dsp) - yaw
    delta = min(max(math.atan2(2.0 * L * math.sin(alp), PREVIEW), -DELTA_MAX), DELTA_MAX)
    acc = min(max(KP * (v_cmd - v), A_MIN), A_MAX)
    beta = math.atan(LR / L * math.tan(delta))
    v_new = max(v + acc * DT, 0.0)
    return np.array([s + v_new * math.cos(yaw + beta) * DT,
                     d + v_new * math.sin(yaw + beta) * DT,
                     yaw + v_new / LR * math.sin(beta) * DT,
                     v_new])


def sequence_cost(state, actions, root_lane, last_action, fields, xs, ys, keep=None, root_xy=None):
    """返回 (J, 分项, 末端 d, 每车风险代价)。keep: 参与风险场的 agent 下标集合。

    state = [s, d, yaw, v]（Frenet 直线参考下 s↔世界 x、d↔世界 y）。
    """
    cur = np.array(state, dtype=float)
    prev = last_action
    J = parts_risk = parts_speed = parts_switch = 0.0
    per_agent = np.zeros(len(fields))
    disc = 1.0
    for depth, a in enumerate(actions, start=1):
        risk = 0.0
        if depth == 1:
            rx, ry = root_xy if root_xy is not None else (state[0], state[1])
            for i, f in enumerate(fields):
                if keep is None or i in keep:
                    risk += bilinear(f, xs, ys, rx, ry)
        for _ in range(SUBSTEPS):
            cur = roll(cur, a, root_lane)
            for i, f in enumerate(fields):
                if keep is not None and i not in keep:
                    continue
                r = bilinear(f, xs, ys, cur[0], cur[1])
                risk += r
                per_agent[i] += disc * r
        dv = cur[3] - V_DES
        Re = -W_SPEED * dv * dv
        Rf = 0.0
        if prev >= 0 and prev != a:
            ch_lat = K_LAT[prev] != K_LAT[a]
            ch_lon = K_LON[prev] != K_LON[a]
            Rf = COMFORT[0 if (ch_lat and ch_lon) else (1 if ch_lon else 2)]
        J += disc * (-W_RISK * risk + Re + Rf)
        parts_risk += disc * (-W_RISK * risk)
        parts_speed += disc * Re
        parts_switch += disc * Rf
        disc *= GAMMA
        prev = a
    return J, (parts_risk, parts_speed, parts_switch), cur[1], per_agent * W_RISK


def label(paths, i):
    p = paths[i]
    return "a%d(%.0f,%+.1f)" % (p["slot"], p["x0"], p["y0"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", help="包含 traj/<name>.csv 的运行目录")
    ap.add_argument("--times", default="0,0.5,1,1.5,2")
    ap.add_argument("--sequences", default="1,1,1,1,1,1;4,4,7,7,7,7;7,7,7,7,7,7;4,4,4,4,4,4")
    args = ap.parse_args()
    name = os.path.basename(os.path.normpath(args.run))
    trace = read_trace(os.path.join(args.run, "traj", name + ".csv"))
    for t in [float(x) for x in args.times.split(",")]:
        f, paths = predictions(trace, t)
        ego_x, ego_y = f["ego_x"], f["ego_y"]
        root_lane = int(np.clip(round(ego_y / LW), -1, 1))
        xs, ys, fields, peak = build_fields(ego_x, paths)
        live = [i for i, p in enumerate(paths) if p is not None]
        print("=" * 100)
        print(f"t={t:.2f}s ego=({ego_x:.2f},{ego_y:.2f}) vx={f['ego_vx']:.2f} root_lane={root_lane} peak={peak:.3f}")
        for i in live:
            p = paths[i]
            rel = p["x0"] - ego_x
            print(f"  a{p['slot']}: rel_x={rel:+7.2f} y={p['y0']:+.2f} vx={p['vx']:.2f} "
                  f"{'后车' if rel < 0 else '前车'} 预测末端 x={p['x'][-1]:+.1f}")
        state = [0.0, ego_y, 0.0, f["ego_vx"]]
        root_xy = (ego_x, ego_y)
        rear = {i for i in live if paths[i]["x0"] < ego_x}
        for seq in args.sequences.split(";"):
            actions = [int(c) for c in seq.split(",")]
            J, (Jr, Js, Jw), y_end, per_agent = sequence_cost(state, actions, root_lane, -1, fields, xs, ys,
                                                              root_xy=root_xy)
            Jn, _, _, _ = sequence_cost(state, actions, root_lane, -1, fields, xs, ys, keep=set(),
                                        root_xy=root_xy)
            Jnr, _, _, _ = sequence_cost(state, actions, root_lane, -1, fields, xs, ys,
                                         keep=set(live) - rear, root_xy=root_xy)
            print(f"  seq={seq:18s} J={J:8.1f} (risk{Jr:8.1f} speed{Js:7.1f} switch{Jw:7.1f}) "
                  f"y_end={y_end:+5.2f} | 无风险场 J={Jn:6.1f} | 去后车 J={Jnr:8.1f}"
                  f" | 逐车 {', '.join('%s=%.0f' % (label(paths, i), per_agent[i]) for i in live)}")


if __name__ == "__main__":
    main()
