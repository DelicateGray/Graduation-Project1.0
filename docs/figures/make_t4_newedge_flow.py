# -*- coding: utf-8 -*-
"""证明阶段“新算一条边”的流程：查缓存 → 未命中调用 edge() → 前缀 → 剪枝。"""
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
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from pathlib import Path

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
OUT = Path(__file__).resolve().parents[2] / "docs" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

INK, GRAY = "#20262e", "#8b959e"
BLUE, RED, GREEN, AMBER = "#1f6feb", "#c0392b", "#1a7f37", "#b7791f"


def box(ax, x, y, w, h, text, fc="white", ec=GRAY, fs=8.6, tc=INK, weight="normal", lw=1.1):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.006,rounding_size=0.012",
                                fc=fc, ec=ec, lw=lw, zorder=2))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, color=tc,
            weight=weight, zorder=3, linespacing=1.4)


def arrow(ax, p, q, color=INK, lw=1.3, ls="-"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=11, color=color,
                                 lw=lw, linestyle=ls, zorder=1, shrinkA=1, shrinkB=1))


fig = plt.figure(figsize=(14.6, 8.6), dpi=150)
fig.patch.set_facecolor("white")
ax = fig.add_axes([0.01, 0.01, 0.98, 0.98])
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.0, 0.975, "证明阶段“新算一条边”的流程", fontsize=14, weight="bold", color=INK)
ax.text(0.0, 0.925, "只有当 UCT 树里没有这条边（cache miss）才会真正调用 edge()；命中就直接复用 reward。",
        fontsize=8.8, color=GRAY)

# 左列：查缓存
box(ax, 0.03, 0.790, 0.26, 0.075, "DFS 进入一个节点\n（depth = d，持有父状态）", fc="#eef3f8", ec="#9fb3c8")
box(ax, 0.03, 0.665, 0.26, 0.085, "查 UCT 缓存\nchild = tree[parent].child[a]", fc="#eef3f8", ec="#9fb3c8")
arrow(ax, (0.16, 0.790), (0.16, 0.750))

# 命中分支
box(ax, 0.03, 0.520, 0.26, 0.080, "命中（child ≥ 0）\n直接返回 tree[child].reward", fc="#eaf7ee", ec=GREEN, tc=GREEN)
arrow(ax, (0.10, 0.665), (0.10, 0.600), color=GREEN)
ax.text(0.115, 0.632, "命中", fontsize=8, color=GREEN)

# 未命中分支
box(ax, 0.365, 0.640, 0.30, 0.110, "未命中（child = −1）\n调用 edge(state, a, prev, depth)\n→ 新算一次", fc="#fdecea", ec=RED, tc=RED)
arrow(ax, (0.29, 0.708), (0.365, 0.700), color=RED)
ax.text(0.322, 0.735, "未命中", fontsize=8, color=RED)

# edge 内部
ax.text(0.365, 0.610, "edge() 内部：", fontsize=8.4, color=INK, weight="bold")
steps = [
    "① 目标车道 d_tgt = (root_lane + kLat[a])·LW",
    "② 速度指令 v_cmd = clamp(v + kLon[a]·5, 0, 33)",
    "③ 10 个 0.05 s 子步：纯跟踪 δ → 加速度限幅 → 积分 s,d,φ,v",
    "④ 每个子步检查 violates_constraint（OBB/椭圆、道路边界、目标顺序）",
    "   违反 → failed=true，返回碰撞罚（不进可行集）",
    "⑤ 未违反 → 每个子步累加 query_risk（网格双线性插值）",
    "⑥ 末尾算 R_e = −40(v−v_des)²、R_f = 换道惩罚",
    "⑦ 返回 r_d = −200·risk + R_e + R_f",
]
for i, s in enumerate(steps):
    ax.text(0.365, 0.575 - i * 0.045, s, fontsize=7.8, color=INK if i != 4 else RED)

# 右侧：前缀与剪枝
box(ax, 0.70, 0.600, 0.27, 0.095, "child_prefix =\nprefix + γ^d · r_d", fc="#eef3f8", ec="#9fb3c8", fs=9)
arrow(ax, (0.665, 0.470), (0.70, 0.640), color=INK)
ax.text(0.640, 0.520, "r_d", fontsize=9, color=INK, weight="bold")

box(ax, 0.70, 0.455, 0.27, 0.090, "child_prefix ≤ best ?", fc="#fff8e6", ec=AMBER, fs=9.6)
arrow(ax, (0.835, 0.600), (0.835, 0.545))

box(ax, 0.70, 0.315, 0.27, 0.080, "是 → 整枝剪掉\n（不进入下一层）", fc="#fdecea", ec=RED, tc=RED)
arrow(ax, (0.790, 0.455), (0.790, 0.395), color=RED)
box(ax, 0.70, 0.160, 0.27, 0.090, "否 → depth+1 继续\n（到 depth==horizon 就更新 best）", fc="#eaf7ee", ec=GREEN, tc=GREEN)
arrow(ax, (0.880, 0.455), (0.880, 0.250), color=GREEN)

# 底部说明
ax.add_patch(FancyBboxPatch((0.03, 0.020), 0.94, 0.105, boxstyle="round,pad=0.006,rounding_size=0.015",
                            fc="#f7f9fc", ec="#c9d4e0", lw=1.0))
ax.text(0.050, 0.090, "新算的边不写回 UCT 树（树是只读的）；DFS 每个前缀只访问一次，所以同一条边不会重复算。",
        fontsize=8.8, color=INK)
ax.text(0.050, 0.055, "深度 1 的 9 条边 UCT 前 9 次迭代一定算过 → 永远命中；新算主要出现在深度 ≥2 的未展开分支。",
        fontsize=8.8, color=GRAY)

out = OUT / "T4_新算一条边的流程.png"
fig.savefig(out, bbox_inches="tight", facecolor="white")
print("saved", out)
