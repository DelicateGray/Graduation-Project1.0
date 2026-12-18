# -*- coding: utf-8 -*-
"""T-4 前后对比示意图：为什么“均值选动作”会选错，以及“多一步证明”改了什么。

数据来源：
  release_tau06_legacy/CH3_CI-01_MCTS_run1/search.log  （τ=0.6 图 + 旧均值输出）
  release_default/CH3_CI-01_MCTS_run1/search.log       （τ=0.6 图 + 证明输出）
  ch3_time_uct_validation_20261203/paired.csv          （同帧实车横移）
"""
import matplotlib
# 本机 anaconda 的 numpy 1.20 与 Pillow 12 不匹配：PIL 需要 numpy.typing.NDArray。
# 在导入 matplotlib 之前补一个占位别名即可。
import numpy as np
import numpy.typing as npt
if not hasattr(npt, "NDArray"):
    class _AnyArray:
        def __getitem__(self, key):
            return np.ndarray
    npt.NDArray = _AnyArray()
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle
from pathlib import Path

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

OUT = Path(__file__).resolve().parents[2] / "docs" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

INK = "#20262e"
GRAY = "#8b959e"
BLUE = "#1f6feb"
RED = "#c0392b"
GREEN = "#1a7f37"
BG = "#f4f7fb"


def box(ax, x, y, w, h, text, fc="white", ec=GRAY, fs=9, weight="normal", tc=INK, lw=1.0):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.008,rounding_size=0.012",
                                fc=fc, ec=ec, lw=lw, zorder=2))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs,
            color=tc, weight=weight, zorder=3, linespacing=1.35)


def arrow(ax, x1, y1, x2, y2, color=INK, lw=1.4, style="-|>", ms=9, ls="-"):
    ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle=style, mutation_scale=ms,
                                 color=color, lw=lw, linestyle=ls, zorder=1,
                                 shrinkA=1, shrinkB=1))


fig = plt.figure(figsize=(15.2, 8.4), dpi=150)
fig.patch.set_facecolor("white")

# ============ (a) 旧流程 ====================================================
ax = fig.add_axes([0.020, 0.06, 0.305, 0.86])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.0, 0.975, "① 改动前：UCT 按“均值”选动作", fontsize=13, weight="bold", color=INK)

ax.text(0.0, 0.905, "同一帧、同一张风险图（τ=0.6），150 次迭代", fontsize=8.6, color=GRAY)

# 根节点
ax.add_patch(plt.Circle((0.5, 0.815), 0.028, fc=INK, ec=INK, zorder=4))
ax.text(0.5, 0.815, "根", ha="center", va="center", fontsize=8, color="white", zorder=5)

acts = [
    ("0\n加速左", "gray"), ("1\nCK", "red"), ("2\n减速左", "gray"),
    ("3\n加速", "gray"), ("4\nCL", "blue"), ("5\n减速", "gray"),
    ("6\n加速右", "gray"), ("7\nCR", "gray"), ("8\n减速右", "gray"),
]
x0, dx, w, h = 0.012, 0.108, 0.096, 0.092
for i, (name, tag) in enumerate(acts):
    x = x0 + i * dx
    ec = {"gray": "#c9d1d9", "red": RED, "blue": BLUE}[tag]
    fc = {"gray": "#f4f6f8", "red": "#fdecea", "blue": "#e8f0fe"}[tag]
    box(ax, x, 0.690, w, h, name, fc=fc, ec=ec, fs=7.6,
        weight="bold" if tag != "gray" else "normal")
    arrow(ax, 0.5, 0.787, x + w / 2, 0.784, color="#c9d1d9", lw=0.7, ms=6)

# 关键两个动作的样本数与均值（单独放，避免挤在窄列里）
box(ax, 0.03, 0.575, 0.45, 0.075, "CK（1）：10 样本\nUCT 均值 −412.3",
    fc="#fdecea", ec=RED, fs=7.8, tc=RED, weight="bold")
box(ax, 0.52, 0.575, 0.45, 0.075, "CL（4）：127 样本\nUCT 均值 −71.9",
    fc="#e8f0fe", ec=BLUE, fs=7.8, tc=BLUE, weight="bold")
ax.text(0.5, 0.548, "其余 7 项各 1–3 样本，均值约 −862", ha="center", fontsize=7.0, color=GRAY)

box(ax, 0.03, 0.455, 0.94, 0.072,
    "UCT 记录的是“经过该动作的所有 rollout 的平均”，\n"
    "不是“以该动作开头的最优完成值”", fc="#fff8e6", ec="#e0b252", fs=8.4)

arrow(ax, 0.50, 0.455, 0.50, 0.424, color=BLUE)
box(ax, 0.10, 0.330, 0.80, 0.088,
    "按均值最大 → 选 CL（4）\n发布 4,4,4,4,4,4", fc="#e8f0fe", ec=BLUE, fs=9.2, weight="bold", tc=BLUE)
ax.text(0.5, 0.305, "3 s 末侧向 +3.58 m，0.5 s 参考横移 0.981 m",
        ha="center", fontsize=7.6, color=RED)

box(ax, 0.03, 0.185, 0.94, 0.088,
    "真相：这棵树里的最优是 CK（1）\nJ = −1.54e−5，比 CL 发布的方案更好",
    fc="#eaf7ee", ec=GREEN, fs=8.6, tc=GREEN)
ax.text(0.5, 0.150, "CK 的 10 个样本里混进了差续接，均值被压到 −412；\n"
                    "CL 的均值 −71.9 只是 127 次采样的平均。比均值 ≠ 比最优值。",
        ha="center", fontsize=7.2, color=GRAY, linespacing=1.4)

box(ax, 0.10, 0.030, 0.80, 0.075, "旧输出：照均值发布，\n发布了一条更差的序列",
    fc="#fdecea", ec=RED, fs=8.4, weight="bold", tc=RED)

# ============ (b) 新流程 ====================================================
ax = fig.add_axes([0.345, 0.06, 0.315, 0.86])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.0, 0.975, "② 改动后：UCT 之后多一步“证明”，并改写发布", fontsize=13, weight="bold", color=INK)
ax.text(0.0, 0.905, "UCT 部分与左图逐字节相同（同样的均值、同样的样本数）", fontsize=8.6, color=GRAY)

box(ax, 0.04, 0.775, 0.92, 0.085,
    "UCT 150 次迭代（探索 + 冻结碰撞/越界边）\nCK：10 样本 / 均值 −412.3      CL：127 样本 / 均值 −71.9",
    fc="#f6f8fa", ec="#c9d1d9", fs=8.4)

arrow(ax, 0.50, 0.775, 0.50, 0.735, color=GREEN)
box(ax, 0.04, 0.620, 0.92, 0.112,
    "新增：分支定界证明（同一棵树、同一评分）\n"
    "· 先用树里已完成的叶子取最优解作初始界\n"
    "· 再深度优先遍历，前缀分数只会更小 → 剪枝\n"
    "· 遍历完成 → lower == upper（证书）",
    fc="#eaf7ee", ec=GREEN, fs=8.4, tc=GREEN)

arrow(ax, 0.50, 0.620, 0.50, 0.580, color=GREEN)
box(ax, 0.10, 0.480, 0.80, 0.092,
    "证明结果：最优 = CK（1）\nJ = −1.54e−5，lower == upper，99 条边",
    fc="#eaf7ee", ec=GREEN, fs=9.0, weight="bold", tc=GREEN)

arrow(ax, 0.50, 0.480, 0.50, 0.440, color=GREEN)
box(ax, 0.10, 0.345, 0.80, 0.088,
    "发布 1,1,1,1,1,1（原地保持）", fc="#eaf7ee", ec=GREEN, fs=10, weight="bold", tc=GREEN)
ax.text(0.5, 0.315, "3 s 末侧向 0.000 m，0.5 s 参考横移 0.000 m",
        ha="center", fontsize=7.8, color=GREEN)

box(ax, 0.03, 0.185, 0.94, 0.100,
    "注意：这不是“只检查对错”\n"
    "证明会给出更好的可行序列并直接替换发布动作\n"
    "（若证明没走完 → 退回 UCT 最优见证：仍可行，但不保证最优）",
    fc="#fff8e6", ec="#e0b252", fs=8.2)

box(ax, 0.10, 0.045, 0.80, 0.100,
    "为什么便宜：所有奖励 ≤ 0，前缀分数只会越来越小，\n"
    "初始界足够好时能剪掉绝大部分分支\n"
    "实测 81–135 条边 / 帧，比 150 次 UCT 还少",
    fc="#eef3f8", ec="#9fb3c8", fs=8.0)

# ============ (c) 结果 ======================================================
ax = fig.add_axes([0.715, 0.10, 0.265, 0.78])
labels = ["0.5 s\n参考横移", "0.25 s\n实测", "2.5 s\n实测", "7 s\n实测"]
legacy = [0.981, 0.212, 3.176, 3.498]
new = [0.0, 0.0, 0.0, 0.0]
xpos = range(len(labels))
w = 0.36
ax.text(0.0, 1.045, "③ 同一帧、同一张图的实车结果", transform=ax.transAxes,
        fontsize=13, weight="bold", color=INK)
ax.bar([x - w / 2 for x in xpos], legacy, w, color="#f0b4ac", edgecolor=RED, label="旧输出")
ax.bar([x + w / 2 for x in xpos], new, w, color="#a7d8b4", edgecolor=GREEN, label="加证明后")
for i, v in enumerate(legacy):
    ax.text(i - w / 2, v + 0.06, f"{v:.2f}", ha="center", fontsize=8, color=RED)
for i, v in enumerate(new):
    ax.text(i + w / 2, v + 0.06, "0.00", ha="center", fontsize=8, color=GREEN)
ax.set_xticks(list(xpos))
ax.set_xticklabels(labels, fontsize=8.5)
ax.set_ylabel("侧向位移 / m", fontsize=9)
ax.set_ylim(0, 4.1)
ax.grid(axis="y", ls=":", color="#d0d7de", lw=0.8)
ax.set_axisbelow(True)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
ax.legend(fontsize=8.5, loc="upper left", frameon=False)
ax.annotate("同一条序列 4,4,4,4,4,4\n→ 1,1,1,1,1,1", xy=(2.9, 3.05), xytext=(1.35, 3.55),
            fontsize=8, color=INK,
            arrowprops=dict(arrowstyle="->", color=INK, lw=1.0))
ax.text(0.5, -0.20, "CI-01 首帧，τ=0.6 图，同种子；其余三场景见 paired.csv",
        transform=ax.transAxes, ha="center", fontsize=7.6, color=GRAY)

out = OUT / "T4_前后对比示意.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
