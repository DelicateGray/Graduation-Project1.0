# -*- coding: utf-8 -*-
"""树的下一层：六层结构示意 + 展开到第 2 层的具体算术与剪枝。"""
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
from matplotlib.patches import FancyBboxPatch, Circle, Rectangle
from pathlib import Path

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parents[2] / "docs" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

INK, GRAY = "#20262e", "#8b959e"
BLUE, RED, GREEN, AMBER = "#1f6feb", "#c0392b", "#1a7f37", "#b7791f"


def node(ax, x, y, label, fc="white", ec=INK, r=0.020, fs=8.4, tc=INK, bold=True):
    ax.add_patch(Circle((x, y), r, fc=fc, ec=ec, lw=1.2, zorder=5))
    ax.text(x, y, label, ha="center", va="center", fontsize=fs, color=tc,
            weight="bold" if bold else "normal", zorder=6)


def edge(ax, p, q, color="#b6bec6", lw=1.0, ls="-"):
    ax.plot([p[0], q[0]], [p[1], q[1]], color=color, lw=lw, ls=ls, zorder=1)


def elabel(ax, x, y, text, color=INK, fs=7.8):
    ax.text(x, y, text, ha="center", va="center", fontsize=fs, color=color, zorder=7,
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.9))


fig = plt.figure(figsize=(15.4, 9.0), dpi=150)
fig.patch.set_facecolor("white")

# ---------------- 上：六层结构 -------------------------------------------------
axT = fig.add_axes([0.02, 0.615, 0.96, 0.365])
axT.set_xlim(0, 1); axT.set_ylim(0, 1); axT.axis("off")
axT.text(0.0, 0.97, "真实的树有 6 层：每层 0.5 s，每层 9 个语义动作", fontsize=13, weight="bold", color=INK)
axT.text(0.0, 0.88, "上一层图把“一条完整序列”画成了一个叶子；这次向下展开，看每一层的分怎么加。",
         fontsize=8.8, color=GRAY)
axT.text(0.0, 0.79, "全部完成序列 9^6 = 531,441 条；实际证明只走了 99 条边（靠从第 2 层开始的剪枝）。",
         fontsize=8.8, color=GREEN)

levels = [("根", "1"), ("0–0.5 s", "9"), ("0.5–1 s", "81"), ("1–1.5 s", "729"),
          ("1.5–2 s", "6,561"), ("2–2.5 s", "59,049"), ("2.5–3 s", "531,441")]
dx, w = 0.136, 0.112
for i, (name, cnt) in enumerate(levels):
    x = 0.040 + i * dx
    fc = "#e8f0fe" if i == 0 else ("#eaf7ee" if i >= 5 else "#eef3f8")
    axT.add_patch(Rectangle((x, 0.20), w, 0.48, fc=fc, ec="#c9d4e0", lw=1.0, zorder=2))
    axT.text(x + w / 2, 0.48, cnt, ha="center", va="center", fontsize=10.5, weight="bold", zorder=3)
    axT.text(x + w / 2, 0.12, name, ha="center", va="center", fontsize=7.8, color=GRAY)
    if i:
        axT.annotate("", xy=(x - 0.002, 0.44), xytext=(x - dx + w + 0.002, 0.44),
                     arrowprops=dict(arrowstyle="->", color="#c9d4e0", lw=1.0))

# ---------------- 下：展开到第 2 层 -------------------------------------------------
axB = fig.add_axes([0.02, 0.02, 0.96, 0.575])
axB.set_xlim(0, 1); axB.set_ylim(0, 1); axB.axis("off")
axB.text(0.0, 0.975, "把第 1、2 层展开：每层只算一次 r，按 0.7 折叠加起来", fontsize=13, weight="bold", color=INK)
axB.text(0.0, 0.905, "r_j 是第 j 段（0.5 s、10 个 50 ms 采样）的风险 + 速度项 + 换道惩罚；全是 0 或负数。",
         fontsize=8.6, color=GRAY)

root = (0.50, 0.80)
A = (0.27, 0.60); B = (0.73, 0.60)
kidsA = [(0.10, "A1", "−8.57", "−10.0", True, "第1步：更新最优 −10.0"),
         (0.27, "A2", "−280", "−200", False, "第2步：−200 ≤ −10 → 剪"),
         (0.44, "A3", "−122.9", "−90", False, "第3步：−90 ≤ −10 → 剪")]
kidsB = [(0.66, "B1", "0", "−40"), (0.82, "B2", "−28.6", "−60")]

node(axB, *root, "根", fs=8.8)
edge(axB, root, A, color=BLUE, lw=1.8)
edge(axB, root, B, color="#d6a79f", lw=1.2, ls="--")
node(axB, *A, "A", fc="#e8f0fe", ec=BLUE, tc=BLUE)
node(axB, *B, "B", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)
elabel(axB, (root[0] + A[0]) / 2 - 0.01, 0.720, "$r_1$ = −4.0", BLUE, 8.6)
elabel(axB, (root[0] + B[0]) / 2 + 0.01, 0.720, "$r_1$ = −40.0", GRAY, 8.6)
axB.text(A[0], 0.655, "前缀 $P_1$ = −4.0", fontsize=8.4, color=BLUE, ha="center", weight="bold")
axB.text(B[0], 0.655, "前缀 $P_1$ = −40.0", fontsize=8.4, color=GRAY, ha="center")

for x, name, r2, J, good, note in kidsA:
    p = (x, 0.40)
    edge(axB, A, p, color=BLUE if good else "#d0d7de", lw=1.7 if good else 1.0,
         ls="-" if good else "--")
    node(axB, *p, name, ec=BLUE if good else "#c9d1d9", tc=INK if good else GRAY)
    elabel(axB, (A[0] + x) / 2, 0.500, "$r_2$ = " + r2, BLUE if good else GRAY, 7.8)
    axB.text(x, 0.325, f"J = {J}", fontsize=9.4, color=BLUE if good else GRAY,
             ha="center", weight="bold")
    axB.text(x, 0.255, note, fontsize=7.6, color=GREEN if good else GRAY, ha="center")

for x, name, r2, J in kidsB:
    p = (x, 0.40)
    edge(axB, B, p, color="#e6e8eb", lw=0.9, ls=":")
    node(axB, *p, name, ec="#c9d1d9", tc=GRAY, bold=False)
    elabel(axB, (B[0] + x) / 2, 0.500, "$r_2$ = " + r2, "#b6bec6", 7.8)
    axB.text(x, 0.325, f"J = {J}", fontsize=9.2, color="#b6bec6", ha="center")
axB.text(0.74, 0.235, "第4步：$P_1$ = −40 ≤ −10 → 整枝剪掉，这两个节点根本不展开",
         fontsize=7.8, color=RED, ha="center")

axB.add_patch(FancyBboxPatch((0.02, 0.030), 0.47, 0.145, boxstyle="round,pad=0.006,rounding_size=0.012",
                             fc="#f7f9fc", ec="#c9d4e0", lw=1.0))
axB.text(0.035, 0.140, r"$P_1 = r_1 = -4.0$", fontsize=10, color=INK)
axB.text(0.035, 0.090, r"$P_2 = r_1 + \gamma r_2 = -4.0 + 0.7\times(-8.57) = -10.0$", fontsize=10, color=INK)
axB.text(0.035, 0.048, r"$J(\pi)=P_2$；第 $d$ 层只乘一次折扣 $\gamma^{\,d-1}$", fontsize=8.4, color=GRAY)

axB.add_patch(FancyBboxPatch((0.51, 0.030), 0.47, 0.145, boxstyle="round,pad=0.006,rounding_size=0.012",
                             fc="#eaf7ee", ec=GREEN, lw=1.0))
axB.text(0.525, 0.140, "剪枝为什么合法：$r_2 \\leq 0$，所以任何继续往下走的分都不可能比 $P_1$ 高。",
         fontsize=8.8, color=GREEN)
axB.text(0.525, 0.093, "深度 1 剪掉 $9^{5}$ = 59,049 个结局；深度 2 剪掉 $9^{4}$ = 6,561 个；",
         fontsize=8.8, color=GREEN)
axB.text(0.525, 0.050, "越早剪省得越多——这就是 99 条边能覆盖 531,441 条序列的原因。",
         fontsize=8.8, color=GREEN)

out = OUT / "T4_树展开一层.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
