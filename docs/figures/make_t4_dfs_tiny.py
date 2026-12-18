# -*- coding: utf-8 -*-
"""用最小的树（2 层、2 个动作）演示 DFS：进、到底、退、换兄弟。"""
import matplotlib
import numpy as np
import numpy.typing as npt
if not hasattr(npt, "NDArray"):
    class _AnyArray:
        def __getitem__(self, key):
            return np.ndarray
    npt.NDArray = _AnyArray()
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle
from pathlib import Path

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parents[2] / "docs" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

INK, GRAY = "#20262e", "#8b959e"
BLUE, RED, GREEN, AMBER = "#1f6feb", "#c0392b", "#1a7f37", "#b7791f"


def node(ax, x, y, label, fc="white", ec=INK, r=0.030, fs=10, tc=INK, lw=1.2):
    ax.add_patch(Circle((x, y), r, fc=fc, ec=ec, lw=lw, zorder=5))
    ax.text(x, y, label, ha="center", va="center", fontsize=fs, color=tc, weight="bold", zorder=6)


fig = plt.figure(figsize=(15.2, 8.4), dpi=150)
fig.patch.set_facecolor("white")

# ---------- 左：树 ----------
ax = fig.add_axes([0.01, 0.02, 0.43, 0.94])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.0, 0.985, "① 一棵最小的树（2 层，每层 2 个动作）", fontsize=12.5, weight="bold", color=INK)
ax.text(0.0, 0.930, "深度 2 就是“走完”，J = r1 + 0.7·r2", fontsize=8.6, color=GRAY)

root = (0.50, 0.80); A = (0.30, 0.58); B = (0.70, 0.58)
A1 = (0.16, 0.33); A2 = (0.44, 0.33); B1 = (0.56, 0.33); B2 = (0.84, 0.33)

ax.plot([root[0], A[0]], [root[1], A[1]], color=BLUE, lw=1.8, zorder=1)
ax.plot([root[0], B[0]], [root[1], B[1]], color="#d6a79f", lw=1.2, ls="--", zorder=1)
for p, q in ((A, A1), (A, A2)):
    ax.plot([p[0], q[0]], [p[1], q[1]], color=BLUE, lw=1.5, zorder=1)
for p, q in ((B, B1), (B, B2)):
    ax.plot([p[0], q[0]], [p[1], q[1]], color="#d0d7de", lw=1.0, ls="--", zorder=1)

node(ax, *root, "根")
node(ax, *A, "A", fc="#e8f0fe", ec=BLUE, tc=BLUE)
node(ax, *B, "B", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)
node(ax, *A1, "A1", fc="#eaf7ee", ec=GREEN, tc=GREEN)
node(ax, *A2, "A2", fc="#f4f6f8", ec="#c9d1d9", tc=GRAY)
node(ax, *B1, "B1", fc="#f4f6f8", ec="#c9d1d9", tc=GRAY)
node(ax, *B2, "B2", fc="#f4f6f8", ec="#c9d1d9", tc=GRAY)

ax.text(0.385, 0.705, "r1 = −0.2", fontsize=8.6, color=BLUE, ha="center",
        bbox=dict(fc="white", ec="none", alpha=0.9))
ax.text(0.615, 0.705, "r1 = −0.5", fontsize=8.6, color=GRAY, ha="center",
        bbox=dict(fc="white", ec="none", alpha=0.9))
ax.text(0.215, 0.445, "r2 = −1.14", fontsize=7.8, color=BLUE, ha="center",
        bbox=dict(fc="white", ec="none", alpha=0.9))
ax.text(0.385, 0.445, "r2 = −6.86", fontsize=7.8, color="#c9d1d9", ha="center",
        bbox=dict(fc="white", ec="none", alpha=0.9))
ax.text(0.615, 0.445, "r2 = −2.14", fontsize=7.8, color="#c9d1d9", ha="center",
        bbox=dict(fc="white", ec="none", alpha=0.9))
ax.text(0.785, 0.445, "r2 = −12.1", fontsize=7.8, color="#c9d1d9", ha="center",
        bbox=dict(fc="white", ec="none", alpha=0.9))

for x, val, good in ((0.16, "J = −1.0", True), (0.44, "J = −5.0", False),
                     (0.56, "J = −2.0", False), (0.84, "J = −9.0", False)):
    ax.text(x, 0.255, val, fontsize=9.2, color=GREEN if good else GRAY, ha="center",
            weight="bold" if good else "normal")

# 访问顺序标记
for x, y, n in ((0.30, 0.62, "①"), (0.16, 0.37, "②"), (0.44, 0.37, "③"),
                (0.70, 0.62, "④"), (0.56, 0.37, "⑤"), (0.84, 0.37, "⑥")):
    ax.text(x - 0.045, y + 0.035, n, fontsize=9.5, color=AMBER, weight="bold")

ax.text(0.5, 0.115, "顺着 ①→② 走到底；② 结束后“退回”A，再试 ③；A 试完退回根，\n"
                    "再进 ④，试它的孩子 ⑤⑥，全部剪掉后结束。",
        ha="center", fontsize=8.6, color=INK, linespacing=1.5)

# ---------- 右：逐步表 ----------
axT = fig.add_axes([0.46, 0.02, 0.53, 0.94])
axT.set_xlim(0, 1); axT.set_ylim(0, 1); axT.axis("off")
axT.text(0.0, 0.985, "② DFS 每一步在做什么", fontsize=12.5, weight="bold", color=INK)
axT.text(0.0, 0.930, "“栈”= 当前从根走到哪；进 = 入栈，退 = 出栈", fontsize=8.6, color=GRAY)

rows = [
    ("0", "从根开始，best = −∞", "—", "根", "I"),
    ("1", "试 A，进 A", "−0.2", "根→A", "I"),
    ("2", "试 A1，进 A1，depth=2 到底", "−1.0", "根→A→A1", "leaf"),
    ("3", "A1 结束，退回 A；试 A2", "−5.0", "根→A", "cut"),
    ("4", "A2 剪掉；A 的孩子试完，退回根", "—", "根", "I"),
    ("5", "试 B，进 B", "−0.5", "根→B", "I"),
    ("6", "试 B1", "−2.0", "根→B", "cut"),
    ("7", "试 B2", "−9.0", "根→B", "cut"),
    ("8", "B 试完退回根，全部结束", "—", "根", "I"),
]
y = 0.845
axT.text(0.02, y, "步", fontsize=9, weight="bold", color=GRAY)
axT.text(0.08, y, "动作", fontsize=9, weight="bold", color=GRAY)
axT.text(0.53, y, "前缀", fontsize=9, weight="bold", color=GRAY)
axT.text(0.68, y, "当前 best", fontsize=9, weight="bold", color=GRAY)
axT.text(0.84, y, "栈", fontsize=9, weight="bold", color=GRAY)
axT.plot([0.01, 0.99], [0.825, 0.825], color="#d0d7de", lw=0.8)
y = 0.800
for i, (n, act, pre, stk, kind) in enumerate(rows):
    if i % 2 == 0:
        axT.add_patch(FancyBboxPatch((0.005, y - 0.030), 0.99, 0.062,
                                     boxstyle="round,pad=0.002,rounding_size=0.004",
                                     fc="#f7f9fc", ec="none"))
    color = INK
    if kind == "leaf":
        color = GREEN
    elif kind == "cut":
        color = RED
    axT.text(0.02, y, n, fontsize=8.8, color=GRAY)
    axT.text(0.08, y, act, fontsize=8.8, color=color)
    axT.text(0.53, y, pre, fontsize=8.8, color=color)
    best = {"2": "−1.0 ← 更新", "3": "−1.0", "5": "−1.0", "6": "−1.0", "7": "−1.0"}.get(n, "−∞" if n in ("0", "1") else "−1.0")
    axT.text(0.68, y, best, fontsize=8.8, color=GREEN if "更新" in best else color)
    axT.text(0.84, y, stk, fontsize=8.4, color=color)
    y -= 0.078

axT.add_patch(FancyBboxPatch((0.02, 0.018), 0.96, 0.128, boxstyle="round,pad=0.006,rounding_size=0.012",
                             fc="#eaf7ee", ec=GREEN, lw=1.0))
axT.text(0.04, 0.114, "关键：第 3 步的 −5.0 ≤ −1.0，直接剪；第 6、7 步同理。",
         fontsize=9.0, color=GREEN)
axT.text(0.04, 0.074, "最后 best = −1.0（A→A1），而 B 整枝只花了一次前缀计算。",
         fontsize=9.0, color=GREEN)
axT.text(0.04, 0.036, "“退”不是算法额外做的动作，就是函数 return 回来、接着循环下一个兄弟。",
         fontsize=8.6, color=GRAY)

out = OUT / "T4_DFS最小例子.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
