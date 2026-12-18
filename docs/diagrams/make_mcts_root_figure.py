"""生成“MCTS 根节点决策：修改前 vs 修改后”示意图（Pillow 版）。"""
import math
import os

from PIL import Image, ImageDraw, ImageFont

W, H = 2550, 1580
img = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(img)

FR = "C:/Windows/Fonts/msyh.ttc"
FB = "C:/Windows/Fonts/msyhbd.ttc"


def font(size, bold=False):
    return ImageFont.truetype(FB if bold else FR, size)


def ctext(x, y, s, size, fill, bold=False, spacing=8, maxw=None):
    if maxw:
        while size > 12:
            f = font(size, bold)
            bb = d.multiline_textbbox((0, 0), s, font=f, spacing=spacing, align="center")
            if bb[2] - bb[0] <= maxw:
                break
            size -= 1
    d.multiline_text((x, y), s, font=font(size, bold), fill=fill,
                     anchor="mm", align="center", spacing=spacing)


def ltext(x, y, s, size, fill, bold=False):
    d.text((x, y), s, font=font(size, bold), fill=fill, anchor="lm")


def rbox(x0, y0, x1, y1, r, fill, outline, width=3):
    d.rounded_rectangle([x0, y0, x1, y1], radius=r, fill=fill, outline=outline, width=width)


def boxc(cx, cy, w, h, text, fill, outline, size=30, bold=False, tc="#111", width=3, maxw=None):
    rbox(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, 16, fill, outline, width)
    ctext(cx, cy, text, size, tc, bold=bold, maxw=(maxw if maxw else w - 28))


def arrow(p1, p2, color, width=5, head=24):
    d.line([p1, p2], fill=color, width=width)
    ang = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
    a1 = ang + math.radians(155)
    a2 = ang - math.radians(155)
    d.polygon([p2,
               (p2[0] + head * math.cos(a1), p2[1] + head * math.sin(a1)),
               (p2[0] + head * math.cos(a2), p2[1] + head * math.sin(a2))], fill=color)


def ring(cx, cy, w, h, color):
    rbox(cx - w / 2 - 14, cy - h / 2 - 14, cx + w / 2 + 14, cy + h / 2 + 14, 20, None, color, 6)


def seq(cx, cy, acts, tree_n=1, w=46, h=52, gap=6):
    n = len(acts)
    total = n * w + (n - 1) * gap
    x0 = cx - total / 2
    for i, a in enumerate(acts):
        blue = i < tree_n
        rbox(x0 + i * (w + gap), cy - h / 2, x0 + i * (w + gap) + w, cy + h / 2, 10,
             "#bbdefb" if blue else "#ffe0b2",
             "#1565c0" if blue else "#ef6c00", 2)
        ctext(x0 + i * (w + gap) + w / 2, cy, a, 26, "#111")


C_BG, C_BORDER = "#fbfbfb", "#cfd8dc"
C_ROOT_F, C_ROOT_E = "#eceff1", "#37474f"
C_CK_F, C_CK_E = "#e8f5e9", "#2e7d32"
C_CL_F, C_CL_E = "#e3f2fd", "#1565c0"
C_CR_F, C_CR_E = "#fff3e0", "#ef6c00"
C_BAD_F, C_BAD_E = "#ffebee", "#c62828"
C_GOOD, C_BAD = "#1b5e20", "#b71c1c"
C_GRAY = "#90a4ae"

# ---------------- 标题 ----------------
ctext(W / 2, 48, "MCTS 根节点决策：修改前 vs 修改后（S1-dense，t = 8.5 s，同一状态）",
      44, "#111", bold=True)

# ---------------- 左面板 ----------------
LX0, LY0, LX1, LY1 = 35, 90, 1255, 1405
rbox(LX0, LY0, LX1, LY1, 24, C_BG, C_BORDER, 3)
ctext((LX0 + LX1) / 2, 140, "修改前：根节点按子节点“均值 V”选动作", 36, C_BAD, bold=True)

LX, RX, CX = 255, 1060, 645
boxc(CX, 255, 640, 100, "根状态 s0（中道，t = 8.5 s）", C_ROOT_F, C_ROOT_E, 30, True)

acts = [("CK 保持中道\nN = 2", C_CK_F, C_CK_E),
        ("CL 左变道\nN = 130", C_CL_F, C_CL_E),
        ("CR 右变道\nN = 1", C_CR_F, C_CR_E)]
AY, AH, AW = 405, 110, 340
for x, (t, fc, ec) in zip([LX, CX, RX], acts):
    boxc(x, AY, AW, AH, t, fc, ec, 28)
    arrow((CX, 305), (x, AY - AH / 2 - 2), C_GRAY, 4)
arrow((CX, 305), (CX, AY - AH / 2 - 2), C_BAD, 8)
ltext(CX + 18, 335, "选 CL", 30, C_BAD, True)
ring(CX, AY, AW, AH, C_BAD)

# CK 样本
boxc(LX, 570, 360, 75, "样本 1：−53.2（6×CK）", "white", C_CK_E, 26)
boxc(LX, 665, 360, 80, "样本 2：−3132.4\nCK→加速右转→撞 a3", C_BAD_F, C_BAD_E, 24, tc=C_BAD_E)
boxc(LX, 800, 380, 115, "mean V = −1592.8\n= (−53.2 + −3132.4) / 2", C_BAD_F, C_BAD_E, 26, True, C_BAD_E)
arrow((LX, 607), (LX, 625), C_GRAY, 3)
arrow((LX, 705), (LX, 742), C_BAD_E, 4)

# CL 样本
boxc(CX, 570, 360, 75, "样本：−197.3（最好）", "white", C_CL_E, 26)
boxc(CX, 665, 360, 75, "样本：−3180.0（最差）", "white", C_CL_E, 26)
boxc(CX, 800, 360, 100, "mean V = −612.2\n（130 次访问）", C_CL_F, C_CL_E, 26, True, C_CL_E)
arrow((CX, 607), (CX, 627), C_GRAY, 3)
arrow((CX, 702), (CX, 750), C_GRAY, 3)

# CR 样本
boxc(RX, 570, 360, 75, "样本：−4563.6（仅 1 次）", "white", C_CR_E, 26)
boxc(RX, 665, 360, 75, "mean V = −4563.6", C_CR_F, C_CR_E, 26, True, C_CR_E)
arrow((RX, 607), (RX, 627), C_GRAY, 3)

ctext(CX, 970,
      "均值把 1 次撞车续段（−3132.4）算进了 CK：CK 只有 2 次访问，\n"
      "均值被拉到 −1592.8，成为三者中最差。\n"
      "→ 根节点按均值比较，选 CL，产生多余左变道。",
      28, "#333", spacing=14)
ctext(CX, 1115, "坏样本只影响“平均”，却决定了根动作", 30, C_BAD, True)

rbox(380, 1205, 910, 1295, 14, "#fff5f5", "#e57373", 3)
ctext(CX, 1250, "UCB 按均值分配搜索，根决策也按均值", 24, "#b71c1c")

# ---------------- 右面板 ----------------
RX0, RY0, RX1, RY1 = 1295, 90, 2515, 1405
rbox(RX0, RY0, RX1, RY1, 24, C_BG, C_BORDER, 3)
ctext((RX0 + RX1) / 2, 140, "修改后：每个首动作保留“最优完整序列”", 36, C_GOOD, bold=True)

RCX = 1905
L2, R2, C2 = 1500, 2310, 1905
boxc(C2, 255, 640, 100, "根状态 s0（同一时刻）", C_ROOT_F, C_ROOT_E, 30, True)

acts2 = [("CK\nbest = −53.2", C_CK_F, C_CK_E),
         ("CL\nbest = −197.3", C_CL_F, C_CL_E),
         ("CR\nbest = −4563.6", C_CR_F, C_CR_E)]
for x, (t, fc, ec) in zip([L2, C2, R2], acts2):
    boxc(x, AY, AW, AH, t, fc, ec, 26, True)
    arrow((C2, 305), (x, AY - AH / 2 - 2), C_GRAY, 4)
arrow((C2, 305), (L2, AY - AH / 2 - 2), C_GOOD, 8)
ltext(1462, 318, "选 CK", 28, C_GOOD, True)
ring(L2, AY, AW, AH, C_GOOD)

seq(L2, 570, ["CK"] * 6)
seq(C2, 570, ["CL", "CK", "CK", "CK", "CK", "CK"])
seq(R2, 570, ["CR", "CK", "CK", "CK", "CK", "CK"])
ctext(L2, 650, "整条序列 J = −53.2", 28, C_GOOD, True)
ctext(C2, 650, "整条序列 J = −197.3", 28, C_CL_E, True)
ctext(R2, 650, "整条序列 J = −4563.6", 26, C_CR_E, True)

# 图例
rbox(1465, 715, 1505, 755, 6, "#bbdefb", "#1565c0", 2)
ltext(1518, 735, "树路径上的动作", 26, "#333")
rbox(1905, 715, 1945, 755, 6, "#ffe0b2", "#ef6c00", 2)
ltext(1958, 735, "rollout 续段", 26, "#333")

ctext(C2, 880,
      "每条样本 = 树路径 + rollout 续段，保存 6 段动作与阶段末状态；\n"
      "根节点比较的是每个首动作的 max（最优完整序列），不是 mean。\n"
      "−3132 仍被采样、仍更新 UCB，但只能成为 CK 的次优值，不进入决策。",
      28, "#333", spacing=14)
ctext(C2, 1035, "坏样本不再决定根动作", 30, C_GOOD, True)
rbox(1470, 1080, 2340, 1200, 14, "#f1f8e9", "#aed581", 3)
ctext(C2, 1145, "树内 UCB / 均值备份不变，只有“根节点决策”改用 best-sequence",
      26, "#33691e")
ctext(C2, 1290, "注：−53.2 / −197.3 为同一旧巡航语义下的 max，用于隔离“选动作规则”；\n恢复巡航后 CK 实际为 −37.1",
      22, "#666", spacing=10)

# ---------------- 底部 ----------------
ctext(W / 2, 1470,
      "t = 8.5 s：mean 规则选 CL（−612.2 > −1592.8）  →  best-seq 规则选 CK（−53.2 > −197.3）",
      30, "#222")
ctext(W / 2, 1535,
      "t = 21 s：mean 规则选 CR（−235.9 > −463.4）  →  best-seq 规则选 CK（−2.8 > −174.1）"
      "　｜　闭环：S1-dense 三 seed 换道次数 5 / 5 / 4 → 2 / 2 / 2",
      27, "#222")

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mcts_root_before_after.png")
img.save(out)
print("saved:", out)



