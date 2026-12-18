# HANDOFF（三轮）· 第四章控制器调校：两章总目标、CBF 核 v2、实验与验收

> 版本：2026-12-09。**取代同日二轮版本**。
> 已确认：论文数据源以 C++ 为准；第四章允许横向逃逸；放弃“第四章单独避让 CI-7”的旧 claim 表述，改为“回放可见的独立避让”；不考虑 MG；第三章当前参数即最佳基线，**必须冻结**。

---

# 第 0 章 · 两章实验总目标（本轮的验收基准）

## 0.1 第四章总目标：单独运行时，回放中能直接看出独立避让

> 对**横向切入**车辆与**正前方急刹**车辆，单独运行第四章（`LANE` 参考 + CBF-MPC）时能看出明确的避让动作，且指标不劣于基础椭圆 CBF。

“回放可看出”必须落到可判定的现象上（否则无法验收）：

| 场景 | 回放中应看到 | 数值判据 |
|---|---|---|
| CI-6（35 m 逼近切入） | 自车在冲突前完成一次**明确的横向或纵向避让** | `max\|Δy\| ≥ 1.5 m` 或 `Δv ≥ 10 km/h`，且发生在 `min_gap` 时刻之前 ≥0.5 s |
| CI-7（20 m 逼近切入） | 至少出现明显制动，不出现“全程 60 km/h 撞上去” | `v_min ≤ 45 km/h` 或 `min_gap ≥ 1 m`；**允许碰撞**（场景物理极限，如实报告） |
| BR-02（同道急刹） | 明显减速并保持净距 | `v_min ≤ 25 km/h` 且 `min_gap ≥ 1.5 m` |
| CI-4 / CI-5（切入车在**拉开**） | **不应有任何横移或减速** | `max\|Δy\| ≤ 0.1 m`，`v_min ≥ 59 km/h` |

## 0.2 第五章总目标：1 + 1 略微大于 2

拆成三条可判定的子目标：

**G5-1 不退化第四章（单独能力保住）**
在第四章场景家族（CI、BR）上，联合仿真与第四章单独的避让效果相当：
`collision` 不增、`min_gap` ≥ 单独 − 0.3 m、`min_ttc` ≥ 单独 − 0.2 s。

**G5-2 不干扰第三章（行为基本一致）**
在第三章典型场景家族（S1 / CO / LC / DN / BS / CH）上，联合仿真与第三章单独“基本完全一致，只有 metric 数值上的差别”：

| 维度 | 判据 |
|---|---|
| 轨迹 | 自车横向轨迹 RMS 差 ≤ 0.2 m；换道发生时刻差 ≤ 0.5 s |
| 决策 | `lane_changes` 相同；`plan_switches` 差 ≤ 1 |
| 效率 | `v_mean` 相对差 ≤ 1%；`t_goal` 相对差 ≤ 2%；`dx` 相对差 ≤ 1% |
| 舒适 | `delta_max`、`jerk_rms` 不劣于 ch3only（允许 +5%） |
| 安全 | `min_gap` 不低于 ch3only；`collision` 不增 |

**G5-3 安全略优（“>2”的部分）**
在**并集**场景上：`joint` 的碰撞数 ≤ min(ch3only, ch4only)，且 `min_gap` 均值 ≥ ch3only，并且**至少在一个场景家族上严格更优**（预期是 CI/BR 家族：`min_ttc` 提升 ≥10%）。

> **“1+1 略大于 2”的可判定形式**：`joint` 在第三章家族上不劣于 `ch3only`、在第四章家族上不劣于 `ch4only`，且在至少一个家族上严格更优。**只要出现“某一族上 joint 比两个单域都差”，即判不达标。**

## 0.3 两章的分工口径

| | 第三章 | 第四章 | 第五章 |
|---|---|---|---|
| 效果 | 1（已具备，冻结） | 1（本轮目标：回放可见的独立避让） | 1+1 略大于 2 |
| 角色 | 决策（3 s、离散动作序列） | 兜底（1.25 s、连续控制） | 决策 + 兜底 |
| 本轮是否改动 | **否** | 是 | 只做实验 |

---

# 第 1 章 · 目标 → 判据：为什么必须先解三个病根

| 观察 | 病根 | 违背哪条目标 |
|---|---|---|
| CI 超车前就减速 | ① 横向核泄漏到旁车道（`3.5 m = 1.94σ_t`，泄漏 15%）让**旁车**参与纵向约束；② 同道前车在 15–20 m 就触发约束 | G5-2 |
| 并排时过度侧避 | ① 同一个横向泄漏 | G5-2、0.1 的 CI-4/5 |
| 切入起控太晚 | ③ 纵向尺度 7.5 m（0.45 s）+ 幅值正比于周车速度²（慢车最轻） | 0.1 的 CI-6/7 |

**结论：三个病根必须一起治，单独治任何一个都会把问题推到另一个场景。**

- 只缩 σ_l → 切入更晚（牺牲 0.1）；
- 只加 σ_l → 跟驰/超车更早减速（牺牲 G5-2）；
- 只收窄横向 → 切入完全看不见（牺牲 0.1）。

**唯一能同时满足的组合是“三个自由度分开”**：横向用**紧支撑**（判别是否同车道）、纵向用**长尺度**（保证提前量）、幅值用**冲突度**（保证长尺度只在真冲突时生效）。

---

# 第 2 章 · 方案：CBF 核 v2

## 2.1 三件事

| # | 改动 | 自由度 | 是否需要重建 |
|---|---|---|---|
| M1 | 横向改**体坐标系紧支撑**（旋转核 + 三次核） | 横向判别 | **是**（旋转求解器，NP=34） |
| M2 | 幅值默认改**冲突度**（`a = a_base + gain·conflict`） | 纵向激活 | 否（纯 C++，已实现） |
| M3 | 解除 `rotation × conflict` **互斥**，允许叠加 | 组合 | 否（改两个守卫） |

配套（运行参数，不重建）：`sigma_min` 1.5 → **3.0**（σ_l=15 m）、`a_base` → **0**、`gain`/`t_ref`/`d_enter` 扫参。

## 2.2 为什么这个组合能同时达标（逐场景核算）

记 `a` 为幅值、`lat` 为横向紧支撑、`exp(-dl²/2σ_l²)` 为纵向因子，σ_l=15 m。

| 场景 | conflict | a | lat | 纵向因子 | rnorm | 结论 |
|---|---|---|---|---|---|---|
| 同道同速跟驰 20 m | 0（无接近） | 0 | 1.0 | 0.41 | **0** | 不减速 ✅ G5-2 |
| 同道慢车 20 m（闭合 5.5 m/s，TTC 3.6 s） | 0.10 | 0.15 | 1.0 | 0.41 | 0.05 | 不减速，交给规划器超车 ✅ G5-2 |
| 同道慢车 12 m（TTC 2.2 s） | 0.45 | 0.68 | 1.0 | 0.73 | 0.33 | 制动 ✅ 0.1 |
| 旁车道并行（3.5 m，中段） | 0 | 0 | **0** | — | **0** | 不侧避 ✅ 0.1 |
| 切入车 20 m、φ=8°（闭合 5.5） | 0.68 | 1.02 | 0.73 | 0.41 | **0.24** | **起控** ✅ 0.1 的提前量 |
| 切入车已进本车道 10 m | 高 | 1.5 | 1.0 | 0.80 | 0.55 | 强制动/横向逃逸 ✅ |

关键对比（**旋转核 + 紧支撑**为什么必须一起有）：
- 世界轴核 + 紧支撑 R=2.2：切入车在 3.5 m 处 `lat=0` → **完全看不见**，直到它进入 2.2 m；
- 旋转核 + 无紧支撑：并排车 `dt=3.5` 仍有 0.15 泄漏 → 侧避复活；
- 旋转核 + 紧支撑：切入车 `dt=-0.69`（φ=8°）→ `lat=0.73`，并排车 `dt=3.5` → `lat=0`。**只有这个组合能区分“斜着指过来”和“平行行驶”。**

## 2.3 与旧方案的关系

- 上一轮建议的“相对速度 ḣ（+10 参数）”：**本轮不做**。M2 的冲突度已让“无接近 ⇒ 幅值为 0”，等效地解决了跟驰拖速，且零参数改动。
- “位置型约束（去掉 ∇r·v）”：**不做**。会削弱 CBF 的方法叙事（退化为状态约束）。
- `full_rotated`（只旋转、不加紧支撑、不用冲突度）：保留为**消融**，不进入主配置。

---

# 第 3 章 · P0 · 冻结第三章基线（第一件事，0.5 天）

用户已调整第三章参数且效果最佳，**本轮不允许再改第三章任何参数**。需要固化的证据：

```powershell
cd G:\risk\final\experiments
$R = ".\out\build\typical20_release\rp_sim_runner.exe"
# 1) 导出当前生效配置（每 case 一份，可作为“同一套参数”的书面证据）
& $R --suite v2ch3 --manifest .\results_cpp\baseline_ch3_frozen\manifest_v2ch3.csv
# 2) 跑一遍当前基线（6 场景 × 3 种子 × MCTS + DP）
& $R --suite v2ch3 --plant bicycle --out .\results_cpp\baseline_ch3_frozen\bicycle
# 3) 记录二进制与求解器指纹
Get-FileHash .\out\build\typical20_release\rp_sim_runner.exe | Out-File .\results_cpp\baseline_ch3_frozen\exe.sha256
Get-FileHash .\MCTS_risk-based-CBF_exp\c_generated_code_5obs_footprint\acados_solver_cbf_mpc_model.c |
    Out-File .\results_cpp\baseline_ch3_frozen\solver.sha256
```

**冻结规则**：
- 后续所有联合实验的 `ch3only` 行，必须能用**同一份 exe + 同一份 manifest** 复现；
- 一旦有人改了 `--time-tau / --mcts-gamma / --w-*`，本次基线作废，需要重新冻结；
- 二轮 handoff 里的 Ch3 扫描（τ/γ）**推迟**到两章目标达成之后，避免与冻结冲突。

## 3.1 P0-b · 单域失效证据：仅第三章在 CI-7 是否真的失效

`>2` 的立论前提是“单域在 CI-7 上做不到”。这个前提**必须先验证**，否则后面所有投入可能建在一个不成立的前提上（如果 Ch3 单独也能避 CI-7，CI-7 就不能作为证据点）。

Ch5 目录里已有 `ch3only`（MCTS + 纯跟踪），CI-7 也在其中，直接跑：

```powershell
$R = ".\out\build\typical20_release\rp_sim_runner.exe"
$O = ".\results_cpp\single_domain\ch3only_ci"

& $R --suite v2ch5 --plant bicycle --method ch3only --scenario CI-7 --out $O\ci7
& $R --suite v2ch5 --plant bicycle --method ch3only --scenario CI-6 --out $O\ci6
& $R --suite v2ch5 --plant bicycle --method ch4only --scenario CI-7 --out $O\ci7_ch4only
```

**判据（决定 CI-7 能否作为 >2 的证据点）**：

| 结果 | 结论 |
|---|---|
| `collision = 1`，或 `min_gap < 1.0 m`，或 `min_ttc < 1.0 s` | ✅ 单域失效成立，CI-7 可作为证据点 |
| 无碰撞且 `min_gap ≥ 2 m` | ❌ 单域并不失效 → **改用 BR-01 或 BS-01** 作证据点，或把 CI-7 的 `d0` 收紧（如 15 m） |
| 介于两者之间 | 记录数值，在 §9.2 的 B4a 里用“相对改进”而非“无碰撞”作判据 |

> 注意：`v2ch5` 的 CI-7 用的是 `make_scenario_ci(20, 20, 0.5)`（`t_lc = 7 s`）与 `stop_time = 15 s`，与第四章 CI-7 是同一个场景定义。若要用 20 s 观察窗，加 `--typical`。

---

# 第 4 章 · P0.5 · 诊断（30 分钟，可选但强烈建议）

在动模型之前，确认“超车前减速”到底来自 CBF 还是前车制动监督器。

在 `MpcController::evaluate_stage0_cbf` 里临时追加（只写日志，不改行为）：

```cpp
// 记录 cbf_res 的两项，判断谁在压
std::fprintf(stderr, "[CBF] t=%.3f h=%.4f gamma_h=%.5f grad_v=%.5f res=%.5f\n",
             obs.t, h_val, p0[kSettings + 1] * h_val,
             d_norm * (gx * vwx + gy * vwy), cbf_res);
```

判读：
- 若 `|grad_v| > gamma_h` 且发生在 15–20 m → **CBF 纵向过远**，按本方案改；
- 若 `gamma_h > |grad_v|`（约束本来就满足）却仍在减速 → **不是 CBF**，去查 `LeadBrakeSupervisor`（`safety_stage ≥ 2` 时它对同道前车限速），此时改 CBF 无效。

---

# 第 5 章 · P1 · 模型改动（一次重建，只改旋转求解器）

文件：`experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m`

## 5.1 横向紧支撑（替换 `:60-75` 的风险段）

```matlab
%% 控制域节点风险：体坐标（周车航向）+ 横向紧支撑
zeta_long = 5.0;
lane_half = p(parameter_dimension);   % 提升为参数，便于一次重建后扫参（见 §5.1.1）
risk_raw = 0;
for i = 1:N_obs
    b  = 4*(i-1);
    sl = zeta_long * p(b+4);
    dx = SV(1) - p(b+1);
    dy = SV(2) - p(b+2);
    if yaw_kernel
        phi = p(yaw_offset+i);
        dl  =  cos(phi)*dx + sin(phi)*dy;
        dt_ = -sin(phi)*dx + cos(phi)*dy;
    else
        dl = dx; dt_ = dy;
    end
    lat = fmax(0, 1 - (dt_/lane_half)^2)^3;      % C² 紧支撑，边界导数为 0
    risk_raw = risk_raw + p(b+3) * lat * exp(-(dl^2)/(2*sl^2));
end
```

### 5.1.1 `lane_half` 提升为参数（建议，用于扫参）

用户要求“多跑几组数据”，而 `lane_half` 原本是模型常量 → 每个取值都要重跑一次 MATLAB 重建（约 5–10 min）+ CMake。既然本轮本来就要重建，顺手把它变成**每 stage 重复 1 个参数**，之后扫参只需命令行。

```matlab
yaw_offset = settings + 4 + 5*double(footprint);
parameter_dimension = yaw_offset + N_obs*double(yaw_kernel) + 1;   % +1 = lane_half
```

新布局（旋转构建）：

| 下标 | 内容 |
|---|---|
| 0–19 | 周车 `[x y a sigma] × 5` |
| 20–23 | `w_scale / gamma_cbf / r_thr / gamma_ell` |
| 24–28 | 路缘几何 `nx, ny, offset, L/2, W/2` |
| 29–33 | 逐周车航向 `phi_i` |
| **34** | **`lane_half`** |

`NP`：旋转构建 34 → **35**；非旋转构建保持 29（走旧的各向异性高斯，不编译紧支撑）。

`exp_build_solver.m` 的 `p0` 追加一行（`:54-56` 的 yaw 分支之后）：

```matlab
if opt.yaw_kernel
    p0 = [p0; zeros(N_obs,1); 2.2];   % 最后一维 = lane_half 默认值
end
```

### `lane_half` 是什么（与 `σ_l` 的区别）

| 参数 | 管什么 | 数学形态 | 改它要重建吗 |
|---|---|---|---|
| `σ_l`（由 `sigma_min` 决定） | **纵向**多远还有多强 | 高斯，尾巴无限长 | 不用（运行参数） |
| `lane_half` | **横向**多宽之外恒为 0 | 三次紧支撑，边界归零 | **要**（模型常量） |

`σ_l` 决定“沿车道方向的影响距离”，`lane_half` 决定“核横向覆盖到哪条车道”。相邻车道横向差 3.5 m，只要 `lane_half < 3.5` 其 `lat` 恒为 0——这就是“只在本车道生效”的实现方式。

**敏感性**（`dt_` 越小 `lat` 越大）：

| 周车状态 | `dt_` | R=2.0 | R=2.2 | R=2.6 |
|---|---|---|---|---|
| 旁车道并行 | 3.5 | **0** | **0** | **0** |
| 切入车 φ=5°、20 m | 1.75 | 0.013 | 0.049 | 0.164 |
| 切入车 φ=8°、20 m | 0.69 | 0.684 | 0.725 | 0.765 |

R 从 2.0 到 2.6，对“已斜过来”的车几乎无影响（0.68→0.77），只影响“刚有一点斜”的区间。**真正的敏感源是 φ 的估计精度**（5° 与 8° 之间 `lat` 差 15 倍），防抖应靠 `d_enter` 滞环或 `conflict` 低通，不是靠调 R。

设计约束（写进注释，避免后人改坏）：
- `lane_half < lane_width`（3.5）——否则相邻车道复活；
- `lane_half > 1.0`——否则切入车在 φ 很小时 `dt_` 落在边界上；
- 三次幂保证支撑边界的一阶/二阶导连续，避免横向梯度尖峰；
- 非旋转构建（NP=29）**不编译**紧支撑，保持旧行为，避免影响 `v2ch3`/`v2ch4` 的既有结果。

## 5.2 不变的部分

- `risk_norm`、`cbf_risk = -∇r·v + γh`、`cbf_ell`、侧偏角、路缘四角、`nh=12`、`NP=34` 全部不动；
- **不要**改成位置型约束，**不要**加 `v_obs` 参数。

## 5.3 C++ 诊断核必须同步

`src/mpc_controller.cpp:206-233` 的 `evaluate_stage0_cbf` 是独立复算的一份核（用于 `h_min/cbf_res_min/rnorm_max`）。按同一公式重写，含解析梯度：

```cpp
// 体坐标
const double phi = kHasKernelYaw ? p0[kYawOffset + i] : 0.0;
const double lane_half = kHasLaneHalf ? p0[kLaneHalfOffset] : 0.0;   // 新参数
const double cp = std::cos(phi), sp = std::sin(phi);
const double dl =  cp*ex + sp*ey;
const double dtv = -sp*ex + cp*ey;
const double rho = dtv / lane_half;
const double inside = std::max(0.0, 1.0 - rho*rho);
const double lat = inside*inside*inside;
const double dlat = inside > 0.0 ? -6.0*dtv/(lane_half*lane_half)*inside*inside : 0.0;
const double g = std::exp(-0.5*(dl/sl)*(dl/sl));
const double ri = a * lat * g;
gx += a * (dlat*(-sp)*g + lat*g*(-dl/(sl*sl))*cp);
gy += a * (dlat*( cp)*g + lat*g*(-dl/(sl*sl))*sp);
```

C++ 侧布局常量（`mpc_controller.cpp:15-29`）：

```cpp
constexpr int kYawOffset = kSettings + 4 + (kRoadCorners ? 5 : 0);
constexpr int kLaneHalfOffset = kYawOffset + kControllerActors;
constexpr bool kHasLaneHalf = kHasKernelYaw && CBF_MPC_MODEL_NP == kLaneHalfOffset + 1;
static_assert((CBF_MPC_MODEL_NP == kYawOffset) || (kHasKernelYaw && !kHasLaneHalf) || kHasLaneHalf, ...);
```

## 5.4 重建（只重建旋转版）

```powershell
cd G:\risk\final\experiments
xcopy /E /I /Y MCTS_risk-based-CBF_exp\c_generated_code_5obs_footprint_rotated `
              MCTS_risk-based-CBF_exp\c_generated_code_5obs_footprint_rotated_bak_<tag>
matlab -batch "cd('G:\risk\final\experiments\MCTS_risk-based-CBF_exp');acados_env_variables_windows;exp_build_solver('obstacles',5,'footprint',true,'yaw_kernel',true)"
cd cpp_port
cmake --preset ch4-rotated ; cmake --build --preset ch4-rotated
```

自检必须确认：`NP=35`（旋转构建）、`NH=12`、`SAMPLINGTIME=0.025`、单步 `time_tot < 20 ms`。
若 `NP` 仍是 34，说明 `parameter_dimension` 的 `+1` 没生效，`lane_half` 会读到越界值。

> 默认（世界轴）求解器 **不动**，`v2ch3`/`v2ch4` 的既有结果继续可用。

---

# 第 6 章 · P2 · C++ 改动（不重建）

## 6.1 解除互斥（M3）

`src/mpc_controller.hpp` / `.cpp`：删除两处守卫（保留诊断清零）：

```cpp
rp_status MpcController::enable_conflict_amplitude(const ConflictAmplitudeOptions &options) {
    // 删除: if (front_rotated_) return RP_ERR_STATE;
    ...
}
rp_status MpcController::enable_front_rotated_kernel() {
    // 删除: if (conflict_enabled_) return RP_ERR_STATE;
    ...
}
```

理由：两者写入 `p` 的不同位置（幅值 `p[4i+2]` vs 航向 `p[kYawOffset+i]`），互不影响；互斥只是初版保守。

## 6.2 新增方法名与目录

在 `build_ch4_kernel_cases()` / `build_ch5_kernel_cases()` 里增加一个**组合方法**（命名 `full_k2` / `joint_k2`，viewer 标签“CBF 核 v2：旋转 + 紧支撑 + 冲突幅值”）：

```cpp
const bool k2 = method == "full_k2" || method == "joint_k2";
// 创建 planner 后：
if (k2) {
    planner->enable_front_rotated_kernel();
    planner->enable_conflict_amplitude(conflict_options);
}
```

并在 `uses_front_rotated_kernel()` 里把 `full_k2` / `joint_k2` 归入旋转分支（决定用哪个求解器构建）。

## 6.3 默认运行参数（写入 case 配置，不用命令行记忆）

```cpp
// k2 方法的默认值
c.rp_cfg.ctl.sigma_min = 3.0;   // σ_l = 15 m
c.rp_cfg.ctl.a_base    = 0.0;   // 无冲突即零风险
conflict = {gain = 1.5, t_ref = 4.0, d_enter = 1.75};
lane_half = 2.2;                // 新参数，见 §6.4
```

命令行仍可覆盖，但**默认值必须让 `--suite ch4kernel` 直接跑出正确结果**，否则实验批次之间会产生配置漂移。

## 6.4 `lane_half` 的 C++ 侧钩子与 CLI

`src/kernel_orientation.hpp` 增加（与 `configure_front_rotated_kernel` 同风格）：

```cpp
// 返回 RP_ERR_NOT_IMPLEMENTED 表示求解器没有 lane_half 参数（NP=34）。
bool lane_half_supported();
rp_status configure_lane_half(rp_planner *planner, double lane_half_m);
```

`MpcController` 增加成员 `double lane_half_ = 2.2;`，在 `compute_ctl_params` 的逐 stage 循环末尾写入：

```cpp
if (kHasLaneHalf) pk[kLaneHalfOffset] = lane_half_;
```

runner 增加 `--cbf-lane-half <m>`（校验 `1.0 < x < 3.5`，且只允许 `ch4kernel`/`ch5kernel`），并写进 `.scenario.json`。

---

# 第 7 章 · P3 · 标定（2 天）

只在新构建上、只跑 4 个工况（CI-6、CI-7、BR-02、SIDE-01），逐档淘汰：

| 轮次 | 扫描 | 目的 |
|---|---|---|
| R1 | **`lane_half ∈ {1.8, 2.0, 2.2, 2.4, 2.6}`**（已是运行参数，零重建） | 找“超车不减速 / 切入起控”的交点；同时看 φ 敏感度 |
| R2 | `sigma_min ∈ {2.0, 2.5, 3.0}` | 纵向提前量 |
| R3 | `gain ∈ {1.0, 1.5, 2.0}` × `t_ref ∈ {3, 4, 5}` | 切入起控距离 |
| R4 | `d_enter ∈ {1.5, 1.75, 2.5}` | 切入判定稳定性（看横移方向反转次数） |
| R5 | `r_thr ∈ {0.15, 0.20, 0.30}`、`gamma_cbf ∈ {0.25, 0.5}` | 约束强度 |

**R1 的执行方式**（一次重建后全扫）：

```powershell
foreach ($lh in 1.8, 2.0, 2.2, 2.4, 2.6) {
  & $R --suite ch4kernel --plant bicycle --method full_k2 --cbf-lane-half $lh `
      --scenario CI-6  --out "$O\sweep_lh$lh\ci6"
  & $R --suite ch4kernel --plant bicycle --method full_k2 --cbf-lane-half $lh `
      --scenario SIDE-01 --out "$O\sweep_lh$lh\side"
}
```

> 4 个工况 × 5 个取值 × 3 种子 ≈ 60 条 bicycle，约 15 分钟。输出一张 `lane_half × {SIDE-01 泄漏, CI-6 起控} `的二维表，用它定档。

**逐轮判据**（全部满足才进下一轮）：

- CI-4/CI-5：`max|Δy| ≤ 0.1 m` 且 `v_min ≥ 59 km/h`；
- SIDE-01：`rnorm_max ≤ 0.02`、`max|Δy| ≤ 0.1 m`；
- CI-6：`max|Δy| ≥ 1.5 m` 或 `Δv ≥ 10 km/h`，且 `min_gap ≥ 1.0 m`；
- BR-02：`min_gap ≥ 1.5 m` 且 `v_min ≤ 25 km/h`；
- 求解：`mpc_ms_max ≤ 22 ms`、`solver_nonzero = 0`。

---

# 第 8 章 · 实验（3 天）

## 8.1 第四章单独（`ch4kernel`，含回放）

```powershell
$R = ".\out\build\ch4_rotated_release\rp_sim_runner.exe"   # 核 v2 在旋转构建里
$O = ".\results_cpp\ch4_k2"
# 主配置（12 个 CI 网格 + BR-02 + BS-01 + 两个负对照）× 3 种子
& $R --suite ch4kernel --plant bicycle --method full_k2 --viewer --out $O\bicycle
# 消融：只旋转 / 只冲突度 / 专利幅值（三条对照）
& $R --suite ch4kernel --plant bicycle --method full_rotated  --out $O\abl_rotated
& $R --suite ch4kernel --plant bicycle --method full_conflict --out $O\abl_conflict
& $R --suite ch4kernel --plant bicycle --method full          --out $O\abl_patent
# 通过判据后上 CarSim
```

**回放验收（人工 + 脚本各一次）**：
- 打开 viewer 的“第四章 · CBF 核验证”，选 `CI-6 / BR-02 / SIDE-01` 三个 case，播放确认 §0.1 的现象；
- 脚本化：从 `traj/*.csv` 计算 `max|Δy|`、`v_min`、`min_gap` 与“避让发生时刻相对冲突时刻的提前量”。

## 8.2 第五章联合（`ch5kernel`）

```powershell
$R = ".\out\build\typical20_release\rp_sim_runner.exe"
$O = ".\results_cpp\ch5_k2"
# 第三、四章场景并集：v2ch3 六场景 + ch5 四场景 + ch4 的 CI/BR
& $R --suite v2ch3     --plant bicycle --out $O\ch3_family        # ch3only 基准
& $R --suite ch5kernel --plant bicycle --out $O\joint_family      # ch3only / joint / joint_k2
```

**分层报告**（这是 G5-1/2/3 的证据）：
1. **ch3 家族**（S1/CO/LC/DN/BS/CH）：`joint_k2` vs `ch3only` → 行为一致性（轨迹 RMS、换道时刻、`lane_changes`）+ 效率/舒适不劣化；
2. **ch4 家族**（CI/BR）：`joint_k2` vs `ch4only` → 避让不退化；
3. **并集汇总**：碰撞数、`min_gap` 均值、`min_ttc` 均值 → “>2” 的证据。

## 8.3 一致性指标（G5-2 需要，半天）

`RunMetrics` 增加两项（二轮 handoff 已给公式，此处不重复）：
- `cbf_intervene_ratio`（CBF 介入帧占比）；
- `lateral_track_err_m`（与已发布 plan 的横向偏差 RMS，需 `rp_get_last_plan_time()` + `StepSample.plan_time`）。

---

# 第 9 章 · 验收矩阵（逐条对应两章目标）

## 9.1 第四章（单独）

| # | 检查 | 判据 |
|---|---|---|
| A1 | CI-4 / CI-5 / SIDE-01 横移与速度 | `max|Δy| ≤ 0.1 m`、`v_min ≥ 59 km/h` |
| A2 | CI-6 回放可见避让 | `max|Δy| ≥ 1.5 m` 或 `Δv ≥ 10 km/h`，且早于 `min_gap` 时刻 ≥0.5 s |
| A3 | CI-7 | 允许碰撞，但 `v_min ≤ 45 km/h`（不再全程 60） |
| A4 | BR-02 | `min_gap ≥ 1.5 m`、`v_min ≤ 25 km/h` |
| A5 | 对椭圆基线 | `min_gap` 不低于 ellipse；`ax_max` 不高于 ellipse |
| A6 | 求解 | `mpc_ms_max ≤ 22 ms`，`solver_nonzero = 0` |

## 9.2 第五章（联合）

| # | 检查 | 判据 |
|---|---|---|
| B1 | G5-2 行为一致（ch3 家族） | 轨迹 RMS ≤0.2 m、换道时刻差 ≤0.5 s、`lane_changes` 相同、`plan_switches` 差 ≤1 |
| B2 | G5-2 效率舒适 | `v_mean` 相对差 ≤1%、`t_goal` ≤2%、`delta_max`/`jerk_rms` 不劣于 +5% |
| B3 | G5-1 不退化（ch4 家族，行对比 `ch4only`） | `collision` 不增；`min_gap ≥ ch4only − 0.3 m`；`min_ttc ≥ ch4only − 0.2 s` |
| **B4** | G5-3 略优 | 并集碰撞数 ≤ min(两单域)；`min_gap` 均值 ≥ ch3only；且**至少一条**：某族 `min_ttc` +10% / CI-7 无碰撞 / CI-7 `min_gap` +50% / CI-7 `v_min` +10 km/h |
| **B4a** | “>2”的优先证据点 | **CI-7**：联合相对 `ch3only` 与 `ch4only` 至少一项显著更优（见第 12 章 12.1）。若 CI-7 不达标，改由 BR-01 或 BS-01 承担，判据不变 |
| B5 | 反向红线 | **不允许任何一族上 joint 同时差于两个单域** |

---

# 第 10 章 · 风险与回退

| 风险 | 触发信号 | 处理 |
|---|---|---|
| 紧支撑 R=2.2 让切入“看不见” | A2 不过且 CI-6 的 `rnorm_max < 0.1` | 把 `lane_half` 提到 2.6（仍 <3.5）；或提高 `gain` |
| 切入判定抖动（φ 小、R 边界） | A2 的横移方向反转 ≥2 次 | `d_enter` 加 0.2 m 滞环，或对 `conflict` 做一阶低通（α=0.2） |
| σ_l=15 让 BR-02 过早急刹 | A4 的 `ax_min < −6 m/s²` | 降 `sigma_min` 到 2.0；或降 `gain` |
| 冲突度对预测误差敏感（第五章 LSTM） | 注入 `iid0.5` 出现幽灵刹车 | 第四章先定稿；第五章单独报误差注入，按“前提条件”写 |
| 旋转核求解变慢 | `mpc_ms_max > 22 ms` | 降 `qp_solver_cond_N` 或只对前 3 车旋转 |
| 第三章基线被动 | 有人改了 mcts/time-tau | 用 §3 的 manifest+sha 复现；作废重跑 |

**回退**：`full_k2` 是**新方法**，不改默认路径；删掉 `--method full_k2` 即回到二轮状态。求解器回退拷回 `..._rotated_bak_<tag>`。

---

# 第 11 章 · 时间表

| 天 | 任务 | 交付 |
|---|---|---|
| D1 上午 | P0 冻结第三章基线 + **P0-b 单域失效证据** + P0.5 诊断 | manifest/sha、`ch3only` 在 CI-7 的结果、诊断日志 |
| D1 下午 | P1 模型改动 + 重建 + ctest | 核 v2 求解器（NP=35） |
| D2 | P2 C++ 改动（解锁互斥、`full_k2/joint_k2`、`--cbf-lane-half`） | 可跑的方法 |
| D2–D3 | P3 标定 R1–R5（R1 为 `lane_half` 五点扫参） | 定档参数 |
| D3–D4 | 8.1 第四章单独（bicycle→CarSim）+ 回放验收 | 表 4-x |
| D4–D5 | 8.2 联合 + 8.3 一致性指标 | 表 5-x、G5-1/2/3 证据 |

---

# 第 12 章 · 决策记录

| # | 事项 | 决定 | 依据 |
|---|---|---|---|
| 1 | `joint_k2` 是否保留 `ch4only` 行 | **保留** ✅ | 同批次、同二进制、同场景文件下比较，G5-1 不需要跨批次；避免“配置漂移导致结论不可信”这一最常见质疑 |
| 2 | `lane_half` 初值 | **2.2 m** ✅，并**提升为参数**后扫 `{1.8, 2.0, 2.2, 2.4, 2.6}` | 用户要求“多跑几组”；做成参数可一次重建全扫（§5.1.1、§7 R1） |
| 3 | CI-7 验收口径 | **A：允许碰撞，但要求 `v_min ≤ 45 km/h`** ✅ | 见 12.1 |
| 4 | CI-7 作为 `>2` 证据点的**前提** | **P0-b 先验证 `ch3only` 在 CI-7 确实失效** | 若 Ch3 单独也能避，则证据点不成立，改用 BR-01/BS-01（§3.1） |

## 12.1 为什么 CI-7 选 A（允许碰撞）而不是 B（改场景到 `t_lc=4.5`）

| | A：允许碰撞，`v_min ≤ 45 km/h` | B：必须无碰撞（`--ci-tlc 4.5`） |
|---|---|---|
| 表 4a 场景定义 | 不变 | 要改，历史 CI 数据作废 |
| ellipse/tracking 基线 | 可复用 | **必须全部重跑** |
| 第四章结论 | “TTC 3.6 s 的极限切入下完成了制动，但物理上不足” | “真实变道时长下可独立避免” |
| 对 `1+1>2` | **有利**：单章做不到、联合做得到，正是 >2 的证据点 | **不利**：单章已能避，联合增量只剩“不退化”，退化为 1+1=2 |
| 审查风险 | 需一句话划清权限边界 | 需论证“为什么把切入时长从 7 s 改成 4.5 s” |

**判断**：`>2` 需要至少一个“单域失效、联合有效”的场景。CI-7 是该候选（单章 1.25 s 占用型 CBF 来不及，第三章 3 s 规划能看到横穿趋势）。B 把 CI-7 改温和到单章可解，等于亲手抹掉 >2 的证据点。

**A 口径下的附加要求**（写入 §9.2 的 B4a）：联合必须在 CI-7 上有可测改进，任一即可——
无碰撞 / `min_gap` +50% / `v_min` 提高 ≥10 km/h / `min_ttc` +30%。

**前置条件（P0-b，§3.1）**：CI-7 能当证据点的前提是“单域确实失效”。若 `ch3only` 在 CI-7 上不碰撞且 `min_gap ≥ 2 m`，则改用 **BR-01 或 BS-01** 作证据点；若介于中间，用“相对改进”而非“无碰撞”作判据。

> 现状对照：CI-7 目前是 `v_min = 59.5 km/h`、`ax_max = 0.11 m/s²`（**完全没反应**）。做到“看得出在刹”本身已是可回放的进步。
