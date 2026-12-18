# -*- coding: utf-8 -*-
"""T-4 公式 + 具体树图：为什么“均值选动作”会选错，以及证明怎样改写输出。

上图公式与玩具树（3 结局 / 2 结局）；下图是 CI-01 首帧的真实数字。
"""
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
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Circle
from pathlib import Path

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

OUT = Path(__file__).resolve().parents[2] / "docs" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

INK, GRAY = "#20262e", "#8b959e"
BLUE, RED, GREEN, AMBER = "#1f6feb", "#c0392b", "#1a7f37", "#b7791f"


def box(ax, x, y, w, h, text, fc="white", ec=GRAY, fs=9, weight="normal", tc=INK, lw=1.1, ls="-"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.006,rounding_size=0.012",
                                fc=fc, ec=ec, lw=lw, linestyle=ls, zorder=3))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs,
            color=tc, weight=weight, zorder=4, linespacing=1.4)


def node(ax, x, y, label, value=None, fc="white", ec=INK, r=0.022, fs=8.6, tc=INK):
    ax.add_patch(Circle((x, y), r, fc=fc, ec=ec, lw=1.2, zorder=5))
    ax.text(x, y, label, ha="center", va="center", fontsize=fs, color=tc,
            weight="bold", zorder=6)
    if value is not None:
        ax.text(x + r + 0.010, y, value, ha="left", va="center", fontsize=8.2,
                color=RED, zorder=6)


def edge(ax, x1, y1, x2, y2, color="#b6bec6", lw=1.0, ls="-"):
    ax.plot([x1, x2], [y1, y2], color=color, lw=lw, ls=ls, zorder=1)


fig = plt.figure(figsize=(15.6, 10.2), dpi=150)
fig.patch.set_facecolor("white")

# ---------------- 公式条 -----------------------------------------------------
axf = fig.add_axes([0.02, 0.805, 0.96, 0.175])
axf.set_xlim(0, 1); axf.set_ylim(0, 1); axf.axis("off")
axf.add_patch(FancyBboxPatch((0.0, 0.02), 1.0, 0.96, boxstyle="round,pad=0.004,rounding_size=0.02",
                             fc="#f7f9fc", ec="#c9d4e0", lw=1.0))
axf.text(0.012, 0.90, "先把“分”和“选”写成公式", fontsize=11.5, weight="bold", color=INK)
# 1) 一条六段序列的总分
axf.text(0.020, 0.60,
         r"一条六段序列的总分：$J(\pi)=\sum_{d=1}^{6}\gamma^{\,d-1}r_d$"
         r"$,\quad \gamma=0.7,\quad r_d=-w\cdot \mathrm{risk}_d+R_e+R_f,\ w=200$",
         fontsize=10.2, color=INK)
axf.text(0.020, 0.33,
         r"关键：每个 $r_d\leq 0$（风险 $\geq 0$、速度项 $\leq 0$、换道惩罚 $\leq 0$）"
         r"$\rightarrow$ 序列越往后加分只会越少",
         fontsize=9.6, color=AMBER)
# 2) UCT 的均值
axf.text(0.545, 0.60,
         r"旧输出用的 $Q$：$Q(a)=\frac{1}{n_a}\sum_{j=1}^{n_a}J_j(a)$",
         fontsize=10.2, color=BLUE)
axf.text(0.545, 0.33,
         r"$J_j(a)$ 是“经过 $a$ 的第 $j$ 次 rollout”的值，不是 $a$ 的最优值",
         fontsize=9.2, color=GRAY)
# 3) 证明用的界
axf.text(0.545, 0.86,
         r"证明用的上界：$P_k=\sum_{d=1}^{k}\gamma^{\,d-1}r_d\ \ \geq\ \ J(\pi)$ 对任何完成都成立",
         fontsize=9.6, color=GREEN)
axf.text(0.545, 0.10,
         r"所以一旦 $P_k\leq J_{\mathrm{best}}$ 就剪枝；遍历完成时 $J_{\mathrm{lower}}=J_{\mathrm{upper}}$（证书）",
         fontsize=9.2, color=GREEN)

# ---------------- 左：只算均值 -------------------------------------------------
axL = fig.add_axes([0.015, 0.255, 0.475, 0.525])
axL.set_xlim(0, 1); axL.set_ylim(0, 1); axL.axis("off")
axL.text(0.0, 0.985, "① 旧输出：对子节点取平均", fontsize=12.5, weight="bold", color=INK)
axL.text(0.0, 0.925, "同一棵小树，2 个根动作、5 个结局（数字=该结局的 J）", fontsize=8.4, color=GRAY)

node(axL, 0.50, 0.80, "根")
edge(axL, 0.50, 0.80, 0.28, 0.62)
edge(axL, 0.50, 0.80, 0.72, 0.62)
node(axL, 0.28, 0.60, "A", fc="#e8f0fe", ec=BLUE, tc=BLUE)
node(axL, 0.72, 0.60, "B", fc="#fdecea", ec=RED, tc=RED)

A = [(0.10, "A1", "−10"), (0.28, "A2", "−200"), (0.46, "A3", "−90")]
for x, name, val in A:
    edge(axL, 0.28, 0.60, x, 0.36)
    node(axL, x, 0.34, name)
    axL.text(x, 0.275, val, ha="center", fontsize=9, color=RED, weight="bold")
B = [(0.64, "B1", "−40"), (0.82, "B2", "−60")]
for x, name, val in B:
    edge(axL, 0.72, 0.60, x, 0.36)
    node(axL, x, 0.34, name)
    axL.text(x, 0.275, val, ha="center", fontsize=9, color=RED, weight="bold")

box(axL, 0.02, 0.115, 0.44, 0.105,
    r"$Q(A)=\frac{-10-200-90}{3}=-100$" "\n" r"$Q(B)=\frac{-40-60}{2}=-50$",
    fc="#eef3f8", ec="#9fb3c8", fs=9.4)
box(axL, 0.52, 0.115, 0.46, 0.105,
    "旧输出：取均值最大 → B\n发布 B（−50）",
    fc="#fdecea", ec=RED, fs=9.6, weight="bold", tc=RED)
axL.text(0.5, 0.055, "但真正的最优在 A 底下：A1 = −10 ＞ B = −50。均值把 −10 和 −200 平均成了 −100。",
         ha="center", fontsize=8.8, color=INK)
axL.text(0.5, 0.012, "注意：这里 5 个结局都已经“看到过”，均值仍然会选错——问题不在采样量，在“取平均”本身。",
         ha="center", fontsize=8.4, color=GRAY)

# ---------------- 右：加证明 ---------------------------------------------------
axR = fig.add_axes([0.510, 0.255, 0.475, 0.525])
axR.set_xlim(0, 1); axR.set_ylim(0, 1); axR.axis("off")
axR.text(0.0, 0.985, "② 新输出：同一棵树上做证明", fontsize=12.5, weight="bold", color=INK)
axR.text(0.0, 0.925, "深度优先 + 上界剪枝；访问顺序 1→2→3→4→5", fontsize=8.4, color=GRAY)

node(axR, 0.50, 0.80, "根")
edge(axR, 0.50, 0.80, 0.28, 0.62)
edge(axR, 0.50, 0.80, 0.72, 0.62, color="#e6b0aa", ls="--")
node(axR, 0.28, 0.60, "A", fc="#e8f0fe", ec=BLUE, tc=BLUE)
node(axR, 0.72, 0.60, "B", fc="#f3f4f6", ec="#c9d1d9", tc=GRAY)

for (x, name, val), step in zip(A, [1, 2, 3]):
    xa = 0.28
    edge(axR, xa, 0.60, x, 0.36, color=BLUE if name == "A1" else "#c9d1d9",
         lw=1.6 if name == "A1" else 1.0, ls="-" if name == "A1" else "--")
    node(axR, x, 0.34, name)
    axR.text(x, 0.275, val, ha="center", fontsize=9,
             color=RED if name == "A1" else GRAY, weight="bold")
    axR.text(x, 0.225, f"第{step}步", ha="center", fontsize=7.2,
             color=GREEN if name == "A1" else GRAY)

for (x, name, val), step in zip(B, [4, 5]):
    edge(axR, 0.72, 0.60, x, 0.36, color="#c9d1d9", ls="--")
    node(axR, x, 0.34, name)
    axR.text(x, 0.275, val, ha="center", fontsize=9, color=GRAY)
    axR.text(x, 0.225, f"第{step}步", ha="center", fontsize=7.2, color=GRAY)

box(axR, 0.02, 0.100, 0.46, 0.108,
    "第1步 A1=−10 → 当前最优 −10\n第2步 A2=−200 ≤ −10 → 剪\n第3步 A3=−90 ≤ −10 → 剪",
    fc="#eaf7ee", ec=GREEN, fs=8.6, tc=GREEN)
box(axR, 0.52, 0.100, 0.46, 0.108,
    "第4步 B1=−40 ≤ −10 → 剪\n（B 整枝剪掉，因为 B 的每个结局\n都 ≤ −10 无法翻盘）",
    fc="#eaf7ee", ec=GREEN, fs=8.6, tc=GREEN)
axR.text(0.5, 0.052,
         r"结束条件：$J_{\mathrm{lower}}=J_{\mathrm{upper}}=-10$ → 证书；发布 A（A1 所在序列）",
         ha="center", fontsize=9.0, color=GREEN, weight="bold")
axR.text(0.5, 0.012,
         "剪枝合法的前提：所有 r_d ≤ 0，所以任何没走完的分支都不可能超过当前最优。",
         ha="center", fontsize=8.4, color=GRAY)

# ---------------- 下：真实 CI-01 首帧 ------------------------------------------
axB = fig.add_axes([0.02, 0.015, 0.96, 0.225])
axB.set_xlim(0, 1); axB.set_ylim(0, 1); axB.axis("off")
axB.add_patch(FancyBboxPatch((0.0, 0.02), 1.0, 0.94, boxstyle="round,pad=0.004,rounding_size=0.02",
                             fc="#fbfcfd", ec="#d5dde5", lw=1.0))
axB.text(0.012, 0.88, "③ 换成 CI-01 首帧的真实数字（同一张 τ=0.6 风险图）",
         fontsize=11.5, weight="bold", color=INK)

# 左：旧
axB.text(0.03, 0.72, "旧输出（只用均值）", fontsize=9.6, color=BLUE, weight="bold")
axB.text(0.03, 0.52,
         "9 个根动作里，CK 只采到 10 个样本（均值 −412.3），\n"
         "CL 采到 127 个样本（均值 −71.9）\n"
         "→ 均值最大的是 CL，发布 4,4,4,4,4,4",
         fontsize=8.8, color=INK, va="top")
axB.text(0.03, 0.06, "3 s 末侧向 +3.58 m", fontsize=8.8, color=RED, weight="bold")

# 中：证明
axB.text(0.37, 0.72, "新输出（UCT + 证明）", fontsize=9.6, color=GREEN, weight="bold")
axB.text(0.37, 0.52,
         "UCT 照旧（均值、样本数完全一样）\n"
         "证明在同一棵树上跑 99 条边，得到 CK 的真实最优值 −1.54e−5\n"
         "lower == upper → 证书；发布 1,1,1,1,1,1",
         fontsize=8.8, color=INK, va="top")
axB.text(0.37, 0.06, "3 s 末侧向 0.000 m", fontsize=8.8, color=GREEN, weight="bold")

# 右：一句话
box(axB, 0.72, 0.16, 0.26, 0.66,
    "旧：比“平均分”\n新：比“最好成绩”，\n并证明这个最好成绩\n已经是全队最高",
    fc="#fff8e6", ec="#e0b252", fs=9.4, weight="bold", tc=AMBER)

out = OUT / "T4_公式与树图.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
