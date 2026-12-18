# -*- coding: utf-8 -*-
"""剪枝剪的是什么：任意深度的前缀 vs 已完成序列的值。"""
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


def node(ax, x, y, label, fc="white", ec=INK, r=0.024, fs=9, tc=INK, bold=True, lw=1.2):
    ax.add_patch(Circle((x, y), r, fc=fc, ec=ec, lw=lw, zorder=5))
    ax.text(x, y, label, ha="center", va="center", fontsize=fs, color=tc,
            weight="bold" if bold else "normal", zorder=6)


def edge(ax, p, q, color="#b6bec6", lw=1.2, ls="-"):
    ax.plot([p[0], q[0]], [p[1], q[1]], color=color, lw=lw, ls=ls, zorder=1)


def cut(ax, x, y, text):
    ax.plot([x - 0.05, x + 0.05], [y + 0.05, y - 0.05], color=RED, lw=2.0, zorder=8)
    ax.plot([x - 0.05, x + 0.05], [y - 0.05, y + 0.05], color=RED, lw=2.0, zorder=8)
    ax.text(x, y - 0.085, text, ha="center", fontsize=8.2, color=RED, zorder=9)


def note(ax, x, y, text, color=INK, fs=8.6, ha="center"):
    ax.text(x, y, text, ha=ha, va="center", fontsize=fs, color=color, zorder=7,
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.9))


fig = plt.figure(figsize=(13.6, 8.2), dpi=150)
fig.patch.set_facecolor("white")
ax = fig.add_axes([0.02, 0.20, 0.96, 0.78])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.0, 0.985, "剪枝剪的是“还没走完的分支”，比较对象是“已经走完的一条完整序列”",
        fontsize=13.5, weight="bold", color=INK)
ax.text(0.0, 0.930, "代码：进入每个节点时先判断 if (prefix <= best) return; —— 对 depth = 0…horizon-1 的节点都执行；best 只在 depth == horizon 时更新（实际 horizon = 6）",
        fontsize=8.6, color=GRAY)

root = (0.50, 0.83)
A = (0.34, 0.66); B = (0.80, 0.66)
A1 = (0.22, 0.48); A2 = (0.46, 0.48)
leaf = (0.14, 0.29)

node(ax, *root, "根")
edge(ax, root, A, color=BLUE, lw=1.8); edge(ax, root, B, color="#d6a79f", lw=1.2, ls="--")
node(ax, *A, "A", fc="#e8f0fe", ec=BLUE, tc=BLUE)
node(ax, *B, "B", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)
note(ax, 0.395, 0.760, r"$r_1=-1.0$", BLUE, 8.8)
note(ax, 0.680, 0.760, r"$r_1=-6.0$", GRAY, 8.8)

edge(ax, A, A1, color=BLUE, lw=1.8); edge(ax, A, A2, color="#c9d1d9", lw=1.0, ls="--")
node(ax, *A1, "A1", fc="#e8f0fe", ec=BLUE, tc=BLUE)
node(ax, *A2, "A2", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)
note(ax, 0.265, 0.575, r"$P_2=-2.4$", BLUE, 8.4)
note(ax, 0.475, 0.575, r"$P_2=-8.0$", RED, 8.4)

edge(ax, A1, leaf, color=GREEN, lw=2.0)
node(ax, *leaf, "A1a", fc="#eaf7ee", ec=GREEN, tc=GREEN)
note(ax, 0.135, 0.215, "J = −3.87\n本例 3 层即完整序列\n（实际系统 6 层）", GREEN, 8.2)
note(ax, 0.30, 0.215, "① 它先给出“当前最优”\n② 后面所有分支都跟它比", GREEN, 8.2)

# 深 2 剪
cut(ax, 0.52, 0.560, "")
ax.text(0.52, 0.500, "第 2 层剪", ha="center", fontsize=8.4, color=RED, weight="bold")
ax.text(0.52, 0.455, r"$P_2=-8.0 \leq -3.87$" "\n只走了 2 步，\n它的 3 个叶子不展开",
        ha="center", va="top", fontsize=7.8, color=RED)

# 深 1 剪
cut(ax, 0.75, 0.745, "")
ax.text(0.75, 0.690, "第 1 层剪", ha="center", fontsize=8.4, color=RED, weight="bold")
ax.text(0.75, 0.645, r"$P_1=-6.0 \leq -3.87$" "\n只走了 1 步，\n下面 9 条序列全部不展开",
        ha="center", va="top", fontsize=7.8, color=RED)

# 右侧说明
ax.add_patch(FancyBboxPatch((0.60, 0.20), 0.38, 0.30, boxstyle="round,pad=0.008,rounding_size=0.015",
                            fc="#f7f9fc", ec="#c9d4e0", lw=1.0))
ax.text(0.615, 0.445, "两个概念不要混：", fontsize=9.6, weight="bold", color=INK)
ax.text(0.615, 0.375, "剪枝对象：任意深度的前缀\n（走 1 步、2 步、5 步都可以剪）",
        fontsize=8.8, color=RED, va="top")
ax.text(0.615, 0.285, "比较基准：一条已走完的完整序列的值\n（best 只在 depth==6 更新，未走完的不能当基准）",
        fontsize=8.8, color=GREEN, va="top")

# 底部公式
ax.add_patch(FancyBboxPatch((0.02, 0.02), 0.96, 0.135, boxstyle="round,pad=0.006,rounding_size=0.015",
                            fc="#eaf7ee", ec=GREEN, lw=1.0))
ax.text(0.04, 0.115,
        r"为什么前缀能剪：$P_k = r_1 + \gamma r_2 + \dots + \gamma^{k-1} r_k$，后面每项都 $\leq 0$，"
        r"所以任何走完的 $J(\pi) \leq P_k$。",
        fontsize=9.4, color=INK)
ax.text(0.04, 0.065,
        r"$P_k \leq \mathrm{best}$ 时，这条分支下所有完成序列都不可能超过当前最优 → 整枝剪掉，不必走到 depth=6。",
        fontsize=9.4, color=GREEN)
ax.text(0.04, 0.028,
        "反之，若把“未走完的前缀值”当成最优去比较，就会把真正的最优剪掉——所以 best 必须是完整序列的值。",
        fontsize=8.6, color=GRAY)

out = OUT / "T4_剪枝对象与基准.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
