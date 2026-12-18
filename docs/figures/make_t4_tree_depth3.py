# -*- coding: utf-8 -*-
"""三段树（3 层）示例：折扣、前缀上界、三个深度上的剪枝。"""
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

INK, GRAY, LIGHT = "#20262e", "#8b959e", "#b6bec6"
BLUE, RED, GREEN, AMBER = "#1f6feb", "#c0392b", "#1a7f37", "#b7791f"


def node(ax, x, y, label, fc="white", ec=INK, r=0.019, fs=8.2, tc=INK, bold=True, lw=1.2):
    ax.add_patch(Circle((x, y), r, fc=fc, ec=ec, lw=lw, zorder=5))
    ax.text(x, y, label, ha="center", va="center", fontsize=fs, color=tc,
            weight="bold" if bold else "normal", zorder=6)


def edge(ax, p, q, color="#b6bec6", lw=1.0, ls="-"):
    ax.plot([p[0], q[0]], [p[1], q[1]], color=color, lw=lw, ls=ls, zorder=1)


def label(ax, x, y, text, color=INK, fs=7.6, ha="center", bold=False):
    ax.text(x, y, text, ha=ha, va="center", fontsize=fs, color=color, zorder=7,
            weight="bold" if bold else "normal",
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.92))


def ghost_fan(ax, x, y, n=3, span=0.05, color="#dfe4e9"):
    """被剪掉的分支：只画三个小点表示“不再展开”。"""
    for k in range(n):
        gx = x + (k - 1) * span
        ax.plot([x, gx], [y - 0.019, y - 0.075], color=color, lw=0.8, ls=":", zorder=1)
        ax.add_patch(Circle((gx, y - 0.082), 0.004, fc="white", ec=color, lw=0.8, zorder=3))


fig = plt.figure(figsize=(16.2, 9.4), dpi=150)
fig.patch.set_facecolor("white")
ax = fig.add_axes([0.015, 0.255, 0.97, 0.715])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.0, 0.985, "三段树（3 层）：每层 0.5 s，折扣只在每层乘一次 0.7",
        fontsize=14, weight="bold", color=INK)
ax.text(0.0, 0.935, "满树 3×3×3 = 27 条序列；这次证明只访问了 12 条边。灰虚线 = 被剪掉、根本没展开的分支。",
        fontsize=8.8, color=GRAY)

# 根 / 第 1 层
root = (0.50, 0.86)
A = (0.50, 0.69); B = (0.10, 0.69); C = (0.90, 0.69)
node(ax, *root, "根", fs=8.8)
for n, color, lw, ls in ((A, BLUE, 1.8, "-"), (B, "#d6a79f", 1.1, "--"), (C, "#d6a79f", 1.1, "--")):
    edge(ax, root, n, color=color, lw=lw, ls=ls)
node(ax, *A, "A", fc="#e8f0fe", ec=BLUE, tc=BLUE)
ax.text(0.468, 0.712, "①", fontsize=7.0, color=GRAY)
node(ax, *B, "B", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)
node(ax, *C, "C", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)
label(ax, 0.50, 0.786, r"$r_1=-1.0$  $P_1=-1.0$", BLUE, 7.8, bold=True)
label(ax, 0.295, 0.786, r"$r_1=-6.0$  $P_1=-6.0$", GRAY, 7.4)
label(ax, 0.705, 0.786, r"$r_1=-12.0$  $P_1=-12.0$", GRAY, 7.4)
ghost_fan(ax, B[0], B[1]); ghost_fan(ax, C[0], C[1])
label(ax, B[0], 0.545, "第11步 剪：−6.0 ≤ −3.849", RED, 7.0)
label(ax, C[0], 0.545, "第12步 剪：−12.0 ≤ −3.849", RED, 7.0)
label(ax, B[0], 0.505, "9 条序列不展开", GRAY, 6.8)
label(ax, C[0], 0.505, "9 条序列不展开", GRAY, 6.8)

# 第 2 层：A 的三个孩子
A1 = (0.30, 0.50); A2 = (0.50, 0.50); A3 = (0.70, 0.50)
for ch, val in ((A1, "−2.0"), (A2, "−10.0"), (A3, "−4.0")):
    edge(ax, A, ch, color=BLUE if ch[0] != 0.50 else "#c9d1d9",
         lw=1.6 if ch[0] != 0.50 else 1.0, ls="-" if ch[0] != 0.50 else "--")
node(ax, *A1, "A1", ec=BLUE, tc=BLUE)
ax.text(0.268, 0.522, "②", fontsize=7.0, color=GRAY)
node(ax, *A2, "A2", ec="#c9d1d9", tc=GRAY)
node(ax, *A3, "A3", ec=BLUE, tc=BLUE)
ax.text(0.668, 0.522, "⑦", fontsize=7.0, color=GRAY)
label(ax, 0.395, 0.588, r"$r_2=-2.0$", BLUE, 7.2)
label(ax, 0.50, 0.588, r"$r_2=-10.0$", GRAY, 7.2)
label(ax, 0.605, 0.588, r"$r_2=-4.0$", BLUE, 7.2)
label(ax, 0.30, 0.443, r"$P_2=-2.4$", BLUE, 7.4)
label(ax, 0.50, 0.443, r"$P_2=-8.0$", RED, 7.4, bold=True)
label(ax, 0.70, 0.443, r"$P_2=-3.8$", BLUE, 7.4)
label(ax, 0.50, 0.405, "⑥ 剪：−8.0 ≤ −3.87", RED, 7.2)
label(ax, 0.50, 0.368, "A2 下面的 3 个叶子不展开", GRAY, 6.8)

# 第 3 层：A1 的三个叶子
L1 = [0.20, 0.30, 0.40]
vals1 = [("-3.0", "-3.87", "③ 更新最优 −3.87"),
         ("-20", "-12.2", "④ 剪"),
         ("-8", "-6.32", "⑤ 剪")]
for x, (r3, J, note) in zip(L1, vals1):
    edge(ax, A1, (x, 0.29), color=BLUE if J == "-3.87" else "#d0d7de",
         lw=1.6 if J == "-3.87" else 1.0, ls="-" if J == "-3.87" else "--")
    node(ax, x, 0.29, "A1" + "abc"[L1.index(x)], ec=BLUE if J == "-3.87" else "#c9d1d9",
         tc=INK if J == "-3.87" else GRAY, bold=J == "-3.87")
    label(ax, x, 0.222, f"$r_3$={r3}\nJ={J}", BLUE if J == "-3.87" else GRAY, 7.2)
    label(ax, x, 0.160, note, GREEN if J == "-3.87" else GRAY, 6.8)

# 第 3 层：A3 的三个叶子
L3 = [0.60, 0.70, 0.80]
vals3 = [("-1.0", "-4.29", "⑧ 剪"), ("-0.2", "-3.898", "⑨ 剪"), ("-0.1", "-3.849", "⑩ 刷新最优")]
for x, (r3, J, note) in zip(L3, vals3):
    best = J == "-3.849"
    edge(ax, A3, (x, 0.29), color=GREEN if best else "#d0d7de",
         lw=1.8 if best else 1.0, ls="-" if best else "--")
    node(ax, x, 0.29, "A3" + "abc"[L3.index(x)], ec=GREEN if best else "#c9d1d9",
         tc=INK if best else GRAY, bold=best)
    label(ax, x, 0.222, f"$r_3$={r3}\nJ={J}", GREEN if best else GRAY, 7.2)
    label(ax, x, 0.160, note, GREEN if best else GRAY, 6.8)

# 第 1 层左侧的顺序标注
label(ax, 0.70, 0.405, "⑦ 展开", BLUE, 7.0)

# 结论条
ax.add_patch(FancyBboxPatch((0.02, 0.035), 0.46, 0.095, boxstyle="round,pad=0.006,rounding_size=0.012",
                            fc="#eaf7ee", ec=GREEN, lw=1.1))
ax.text(0.035, 0.098, r"$P_1=r_1$，$P_2=r_1+0.7r_2$，$P_3=r_1+0.7r_2+0.49r_3$", fontsize=9.6, color=INK)
ax.text(0.035, 0.060, r"剪枝：$P_k \leq J_{\mathrm{best}}$ → 该节点下面所有完成都不可能更好",
        fontsize=8.8, color=GREEN)
ax.add_patch(FancyBboxPatch((0.52, 0.035), 0.46, 0.095, boxstyle="round,pad=0.006,rounding_size=0.012",
                            fc="#f7f9fc", ec="#c9d4e0", lw=1.1))
ax.text(0.535, 0.098, "本例最优 = A→A3→A3c，J = −3.849；证书 lower = upper",
        fontsize=9.2, color=INK, weight="bold")
ax.text(0.535, 0.060, "访问 12 条边（满树 39 条）：深度 3 剪 2 个、深度 2 剪 1 个、深度 1 剪 2 个",
        fontsize=8.6, color=GRAY)

# 底部公式与说明
axf = fig.add_axes([0.015, 0.02, 0.97, 0.215])
axf.set_xlim(0, 1); axf.set_ylim(0, 1); axf.axis("off")
axf.text(0.0, 0.86, "三层分数怎么加：每下一层多乘一次 0.7", fontsize=11.5, weight="bold", color=INK)
axf.text(0.0, 0.55,
         r"$J(\pi)=r_1+0.7\,r_2+0.49\,r_3=(-1.0)+0.7\times(-4.0)+0.49\times(-0.1)=-3.849$"
         r"（最优序列 A→A3→A3c）",
         fontsize=9.8, color=INK)
axf.text(0.0, 0.28,
         r"第 1 层就剪：$P_1=-6.0\leq-3.849$（B 整枝）"
         r"$\quad$第 2 层剪：$P_2=-8.0\leq-3.87$（A2 整枝）"
         r"$\quad$第 3 层剪：$P_3=-12.2\leq-3.87$（A1b）",
         fontsize=9.0, color=GREEN)
axf.text(0.0, 0.10,
         "三层剪枝都出现：越靠上剪掉的越多。代码里就是先算 child_prefix = prefix + γ^(d−1)·r_d，",
         fontsize=8.8, color=GRAY)
axf.text(0.0, 0.02,
         "再和当前最优比：child_prefix ≤ 最优就整枝丢掉，不再往下展开。",
         fontsize=8.8, color=GRAY)

out = OUT / "T4_三段树.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
