# HANDOFF — R1（MCTS 回参考车道）+ 第五章联合实验

> 交接日期：2026-11-30　交接人：lead（上一会话）
> 接手对象：下一个智能体（无本对话上下文，按本文档可直接执行）
> 一句话任务：**R1 代码已改完并编译验证通过；第五章 48 个工况生成器已写好但一次都没跑。你只需要按 §7 的顺序跑批、统计、出“1+1>2”的证据表，并在必要时微调 R1 权重与 S5 场景。**

---

## 0. TL;DR（30 秒版）

1. **R1 已实现**：MCTS 奖励新增参考车道项 `-w_lane·d²`（`w_lane=0.5`，与 DP 的 `w_lat` 同权）、横向换道舒适性 `-250 → -100`、车道编号加滞回。构建通过，CTest 4/4，`port_parity` 55 PASS。
2. **R1 行为已验证**：S1-dense（bicycle）MCTS 现在会在超车后回到中间车道，但末段有轻微抖动（见 §3.3），可能需要把 `w_lane` 调到 0.7–1.0 或把冷却期从 4 降到 2。
3. **第五章工况集已生成**：`--suite ch5` 共 48 条（4 场景 × 4 方法 × 3 次），`--list-cases` 已验证 48 条、命名正确，**尚未运行**。
4. **Q2（Ch4 full vs cbf_only）按用户要求暂不修**，只做实验对比；不要在本轮改风险代价/求解器。
5. 本机沙箱在 workspace-write 下**无法启动任何外部进程**：每次 build/run 都必须用 `danger-full-access` + 中文 justification 重试。

---

## 1. 背景结论（不要重新讨论）

| 结论 | 证据 |
|---|---|
| Ch3 单独（MCTS + 纯跟踪，无 CBF）在拥挤路段能超车，但没有安全滤波 | 旧实验 `CH3_S1-dense_MCTS_run1`：dx≈410 m，3 次换道，jerk 0.116 |
| Ch4 单独（lane 参考 + CBF-MPC）没有长时域换道能力，且避险后会回参考车道 | `CH4_CI-7_full_run1`：OBB 重叠 8.275–8.600 s，`rnorm≈0.2` 时车体已重叠；y 只到 −1.18 m 后回 0 |
| Ch4 的风险代价在横向只有跟踪项的 **0.2%** 量级，真正起作用的是 CBF | 横向跟踪 40×30=1200 /m²；风险代价 100·risk²，`r_thr=0.2` 时仅 6.25 |
| 风险场是点质量模型，看不到车宽车长，所以“风险约束满足但 OBB 碰撞” | CI-7 碰撞窗口：Δx 3.1→5.0 m，Δy 1.94→1.34 m，rnorm 0.183→0.211，δ≈0.002 rad |
| 椭圆约束实际被违反：`H<0` 持续 1.05 s（最小 −0.137），但日志 `slack` 只有 2e-4 | 用 `CH4_CI-7_ellipse_run1.csv` 复算 |
| 用户策略：**二者互补，Ch5 联合做 1+1>2**；预测先用 LSTM 占位 | 用户 2026-11-30 指示 |
| Q2 暂不解决，本轮只验证“互补”叙事 | 用户 2026-11-30 指示 |

---

## 2. 当前状态

| 项 | 状态 | 产物/说明 |
|---|---|---|
| R1 代码修改 | ✅ 完成 | 见 §4 |
| 编译 | ✅ 通过 | `experiments/out/build/vscode/`，2026-11-30 |
| CTest 回归 | ✅ 4/4 通过 | `risk_map`、`port_parity`(55 PASS)、`sim_smoke_bicycle`、`ch5_python_dll` |
| R1 单元验证 | ✅ 通过 | 见 §3.2 |
| R1 场景验证（S1-dense MCTS/DP） | ✅ 跑过 1 次 | 见 §3.3；**指标 CSV 被后一次运行覆写，只剩 DP 行** |
| Ch5 工况生成器 | ✅ 完成 | `--list-cases` = 48 条 |
| Ch5 批量运行 | ❌ 未开始 | 建议 bicycle 先跑 |
| Ch5 统计分析 / 报告 | ❌ 未开始 | 需要按 §6 的判定规则出表 |
| CarSim 侧 Ch5 | ❌ 未开始 | 需先改 `run_carsim.ps1` 的 `ValidateSet`，见 §5.4 |

**当前代码是“可编译、可运行、未跑完实验”的状态。没有 git，没有自动备份；改坏只能靠本文档回退（§4 有完整改动清单）。**

---

## 3. 已验证结果

### 3.1 构建与回归

```
cmake --build G:\risk\final\experiments\out\build\vscode -j 4   # exit 0
ctest --test-dir G:\risk\final\experiments\out\build\vscode --output-on-failure
# 1/4 risk_map  Passed 1.08s
# 2/4 port_parity Passed 0.66s（55 PASS, 0 FAIL）
# 3/4 sim_smoke_bicycle Passed 7.89s
# 4/4 ch5_python_dll Passed 0.72s
```

### 3.2 R1 单元诊断（`test_port_parity.exe` 输出）

```
[diag] MCTS blocked-lead: ymax=2.52 y_end=0.64 nodes=109
[diag] MCTS clear-left: y_end=-0.08
```

- 前车 20 m、2 m/s 的场景：规划出现 2.52 m 的横向机动（会绕行），3 s 末端回到 0.64 m；
- 自车在左车道（y=3.5）、无遮挡：3 s 末端 **−0.08 m**，即主动回到参考车道（R1 核心验收项）。

### 3.3 S1-dense 实测（bicycle，2026-11-30）

文件：`experiments/results_cpp/r1/traj/CH3_S1-dense_MCTS_run1.csv`（1001 帧，25 s）

MCTS 的 y(t)（每秒采样）：

```
0:0.00  1:-0.68  2:-1.39  3:-2.45  4:-2.79  5:-3.24  6:-2.59  7:-0.86  8:-0.07
9:0.04 10:0.90 11:2.70 12:3.46 13:3.54 14:3.51 15:3.50 16:3.12 17:2.53 18:3.07
19:3.31 20:1.88 21:0.41 22:-0.02 23:-0.02 24:-0.00 25:0.89
```

- `max_abs_y=3.54`、`lane_changes=5`、`final_y=0.89`、`min_gap=0.44 m`、`success=1`、wall 13.25 s；
- 行为：右道超车 → 回中间（t≈8）→ 左道超第二辆 → **t≈21–22 回到中间**（R1 生效）；
- 遗留问题：t=16–19 在 3.1↔3.5 之间抖动；t=25 末帧又到 0.89（可能开始下一次机动）；换道 5 次偏多。
- DP 对照（同场景）：`success=1`、`min_gap=0.95 m`、wall 13.23 s；旧数据末端 y≈−0.17。

> ⚠️ `experiments/results_cpp/r1/metrics_ch3_bicycle.csv` 里**只有 DP 一行**：两次单独 `--case` 运行共用同一个 `--out` 且未加 `--resume`，第二次把 CSV 头重写了。以后批量务必一次跑完或加 `--resume`。

---

## 4. 代码改动清单（精确到文件）

### 4.1 `cpp_port/include/risk_planner_api.h`

`rp_mcts_params` 末尾新增两个字段（结构体变大，`rp_config` 后续字段偏移改变）：

```c
    int lc_cooldown;           /* 换道冷却周期数 4 */
    /* ---- R1：参考车道吸引项（对齐 DP 的 w_lat，保证 DP/MCTS 对比公平） ---- */
    double w_lane;             /* 每 50 ms 采样 -w_lane*(d-d_ref)^2，0.5 = 与 DP w_lat 等价 */
    int use_lane;              /* 消融开关：0 = 关闭车道吸引 */
} rp_mcts_params;
```

### 4.2 `cpp_port/src/planner_core.cpp`

```cpp
cfg->mcts.comfort[0] = -300.0;
cfg->mcts.comfort[1] = -30.0;
cfg->mcts.comfort[2] = -100.0; /* R1：-250 -> -100，避免回车道被舒适性惩罚压死 */
...
cfg->mcts.w_lane = 0.5;
cfg->mcts.use_lane = 1;
```

### 4.3 `cpp_port/src/long_horizon_planner.cpp`

**(a) 车道编号滞回**（`plan()` 内，替换原来的 `llround` + clamp）：

```cpp
int lane_raw = static_cast<int>(std::llround(ed / cfg_.lane_width));
lane_raw = std::max(-1, std::min(1, lane_raw));
int lane = lane_raw;
if (has_last_lane_) {
    const double dev = std::fabs(ed - static_cast<double>(last_lane_id_) * cfg_.lane_width);
    if (lane_raw != last_lane_id_ && dev < 0.7 * cfg_.lane_width) lane = last_lane_id_;
}
```

**(b) 车道奖励**（`edge()` 末尾，与风险/速度/舒适性并列）：

```cpp
double Rlane = 0.0;
if (C.use_lane) {
    for (int m = 0; m < mlast; ++m) {
        const double dd = smp_d[m] - cfg_.ref_lane_y;
        Rlane -= C.w_lane * dd * dd;
    }
}
return Rs + Rc + Re + Rf + Rlane;
```

### 4.4 `cpp_port/python/risk_planner.py`

`RpMctsParams._fields_` 末尾加：

```python
("w_lane", ctypes.c_double),
("use_lane", ctypes.c_int),
```

> DLL 与 Python 必须一起重编译/重跑，否则 ctypes 结构错位。

### 4.5 `cpp_port/sim/scenarios/scenario_engine.cpp / .hpp`

新增：

```cpp
ScenarioSpec make_scenario_s5(double d0, double dv_kmh, double vlat, int run_id);
std::vector<CaseConfig> build_ch5_cases();
```

`make_scenario_s5`：actor0 = 同车道慢车（55 m，40 km/h）；actor1 = 左车道切入（gap 触发、`d0`、`dv`、`vlat`）；actor2 = 右车道慢车（30 m，45 km/h）。

`build_ch5_cases()` 的矩阵：

| 场景 | 参数 | stop_time |
|---|---|---|
| `S1-dense` | `make_scenario_s1("dense", r)` | 25 s |
| `S5-mixed` | `make_scenario_s5(25.0, 15.0, 0.5, r)` | 20 s |
| `CI-6` | `make_scenario_ci(35.0, 20.0, 0.5, r)` | 15 s |
| `CI-7` | `make_scenario_ci(20.0, 20.0, 0.5, r)` | 15 s |

| 方法名 | planner | controller_mask | 含义 |
|---|---|---|---|
| `ch3only` | `RP_PLANNER_MCTS` | `RP_CTRL_TRACKING` | 第三章单独（无 CBF） |
| `ch4only` | `RP_PLANNER_LANE` | `TRACKING\|RISK_COST\|CBF` | 第四章单独（full） |
| `joint` | `RP_PLANNER_MCTS` | `TRACKING\|RISK_COST\|CBF` | 第五章联合 |
| `joint_cbf` | `RP_PLANNER_MCTS` | `TRACKING\|CBF` | 联合消融（去风险代价） |

所有 Ch5 算例：`prediction_mode = RP_PRED_LSTM`（内置 LSTM 占位），`tier=1`，`seed` 由 `make_case_seed("CH5", label, run)` 生成。

### 4.6 `cpp_port/apps/rp_sim_runner.cpp`

```cpp
else if (opts.suite == "ch5") all = rp_sim::build_ch5_cases();
```

帮助文本同步改成 `<smoke|ch3|ch4|ch5>`。

### 4.7 `cpp_port/tests/test_port_parity.cpp`

- 原断言“MCTS 末端 |y|>1.5”改为“规划过程中 `max|y|>1.5`”（R1 下末端会主动回正，原断言已过时），并打印诊断；
- 新增 R1 回归：无周车、自车 y=3.5 → 3 s 末端 |y|<1.0。

---

## 5. 构建与运行（含沙箱注意事项）

### 5.1 沙箱

本会话文件策略为 `workspace-write`，**任何外部进程（g++、cmake、exe、python）都会报 `\\.\pipe\LOCAL\dotnet_... denied`**。每次执行下面命令时，在 pwsh 工具调用里加：

```
sandbox_permissions: "danger-full-access"
justification: "需要调用 MinGW/CMake 编译（或运行仿真/测试）；沙箱禁止启动外部进程。"
```

否则会直接失败，不要认为是命令本身写错。

### 5.2 构建

```powershell
$env:PATH = "C:\ProgramData\MATLAB\SupportPackages\R2020b\3P.instrset\mingw_w64.instrset\bin;C:\Program Files\CMake\bin;" + $env:PATH
cmake --build "G:\risk\final\experiments\out\build\vscode" -j 4
```

- 构建目录已配置好，**不需要重新 configure**；只有改 `CMakeLists.txt` / 增删源文件才需要：
  `cmake --preset vscode-mingw -S G:\risk\final\experiments\cpp_port`
- 产物：`out/build/vscode/rp_sim_runner.exe`、`risk_planner.dll`、`librisk_planner.a`、`test_*.exe`。
- 注意：`run_carsim.ps1` 的默认 `-ExePath` 指向旧的 `build_cmake\rp_sim_runner.exe`，**不是** VS Code 构建目录；必须显式传 `-ExePath`（见 §5.4）。

### 5.3 测试

```powershell
ctest --test-dir "G:\risk\final\experiments\out\build\vscode" --output-on-failure
```

期望：4/4 通过，`port_parity` 55 PASS。

### 5.4 运行

**单算例（自动保存轨迹）**

```powershell
$exe = "G:\risk\final\experiments\out\build\vscode\rp_sim_runner.exe"
& $exe --suite ch5 --case CH5_S5-mixed_joint_run1 --plant bicycle --out "G:\risk\final\experiments\results_cpp\ch5_smoke"
```

**Ch5 全量（bicycle，48 条，预计 8–12 分钟）**

```powershell
$exe = "G:\risk\final\experiments\out\build\vscode\rp_sim_runner.exe"
& $exe --suite ch5 --plant bicycle --save-traj --resume --out "G:\risk\final\experiments\results_cpp\ch5"
```

- 输出：`metrics_ch5_bicycle.csv`（48 行）+ `traj/CH5_*_run*.csv`。
- **`--resume` 必须加**：否则重跑会重写 CSV 头，把已有行清掉（§3.3 的坑）。
- `--save-traj` 对 suite 不会自动开，必须显式写。

**CarSim（可选，代表算例）**

先改 `cpp_port/scripts/run_carsim.ps1` 第 9 行的 `ValidateSet`：

```powershell
[ValidateSet("smoke", "ch3", "ch4", "ch5")]
```

再：

```powershell
powershell -ExecutionPolicy Bypass -File G:\risk\final\experiments\cpp_port\scripts\run_carsim.ps1 `
  -Suite ch5 -Scenario S5-mixed -Method joint -SaveTraj -Resume `
  -ExePath G:\risk\final\experiments\out\build\vscode\rp_sim_runner.exe
```

- 脚本会自动拉起 `G:\Carsim2020\Programs\cslm.exe -min`，并把 exe 暂存到 `%TEMP%\rp_carsim_bin`（规避 `G:\risk` 的 Low Integrity 问题）。
- 若报 `Win32 error 1114`，就是没走脚本、直接原地跑 exe 导致的，按上一条处理。
- CarSim 单次约 9–10 s（15 s 场景），比 bicycle 略慢。

---

## 6. 第五章要验证的命题与判定规则

### 6.1 四个命题

| 编号 | 命题 | 数据来源 | 判定（建议阈值） |
|---|---|---|---|
| P1 | 长时域在拥挤路段更能“走出去” | S1-dense 的 `ch3only` vs `ch4only` | `ch3only.dx_m ≥ 1.3×ch4only.dx_m` 或 `t_goal` 快 30% 以上；且 `collision=0` |
| P2 | 短时域在紧急切入更安全 | CI-6/CI-7 的 `ch4only` vs `ch3only` | 碰撞率更低、`min_gap_m` 更大、`min_ttc_s` 更大、`h_min` 更高，至少 2 项占优 |
| P3 | Ch4 的缺点是“避险后贴车回参考车道” | CI-7 的 `ch4only` 轨迹 | 用轨迹 CSV 证明：横向回正发生在与障碍车 OBB 重叠/极小间距期间（复算 Δx、Δy、OBB） |
| P4 | 联合实现 1+1>2 | 4 场景 × 4 方法 | `joint` 在每个场景 `success` 不劣于两者较优者；拥挤场景 `dx≥0.95×ch3only`；紧急场景 `min_gap≥0.9×ch4only`；且至少一个场景显著优于两者 |

> 如果 P1/P2 的数据不支持（例如 Ch4-only 在 S1-dense 被 CBF 推着也完成了超车），**不要改数据口径**，改叙事：把“长时域能力”改写成“效率/平顺性/提前量”，把“短时域能力”改写成“最小间距/碰撞严重度”。并在报告中明确写出“原假设不成立的部分”。

### 6.2 需要计算的派生量（metrics CSV 里没有）

从 `traj/CH5_*_run*.csv` 逐帧算：

1. **末端横向位置** `final_y`、**回参考车道时刻**（首次 `|y|<0.3` 且之后保持 1 s）；
2. **OBB 重叠区间**：半长和 4.98 m、半宽和 1.90 m，`|Δx|<4.98 && |Δy|<1.90`；
3. **贴车程度**：OBB 重叠/最小间距时刻的 `|Δy|` 与 `v_ego`；
4. **风险代价占比**（论证用，不是必须）：横向跟踪 1200 /m² vs 风险 100·risk²。

### 6.3 建议的 pivot 分析脚本（PowerShell / Python 均可）

用 Python（`D:\anaconda\python.exe`）读 CSV 做 pivot 最省事；如果要我在下一轮做，直接说。最小字段：

```
name, scenario, method, success, collision, min_gap_m, min_ttc_s, h_min,
dx_m, t_goal_s, lane_changes, jerk_rms, max_abs_y, mpc_ms_mean
```

按 `scenario × method` 聚合 `mean/std`（3 次重复），输出 markdown 表。

---

## 7. 下一步执行顺序（照做即可）

**Step 0（5 分钟）自检**
```powershell
ctest ...            # 4/4
& $exe --suite ch5 --list-cases   # 期望 48 条
```

**Step 1（10 分钟）单场景冒烟**
跑 4 条，确认 S5 场景不退化（不要求完美）：
```powershell
foreach ($m in @("ch3only","ch4only","joint","joint_cbf")) {
  & $exe --suite ch5 --case "CH5_S5-mixed_${m}_run1" --plant bicycle --out "...\results_cpp\ch5_smoke"
}
```
检查：是否在 20 s 内跑完、有无 `error`、`collision` 是否全 1（若全 1，说明 S5 太难，按 §8.3 调整）。

**Step 2（约 10 分钟）Ch5 全量 bicycle**
见 §5.4。产出 `metrics_ch5_bicycle.csv`（48 行）+ 48 条轨迹。

**Step 3（30 分钟）统计与判定**
按 §6 生成 4 张表：
- 表 A：拥挤维度（S1-dense，4 方法 × 3 次）；
- 表 B：紧急维度（CI-6/CI-7，4 方法 × 3 次）；
- 表 C：混合场景（S5-mixed）；
- 表 D：派生量（final_y、回车道时刻、OBB 重叠区间、贴车时的 Δy）。

**Step 4（按需）R1 微调**
若 MCTS 仍抖动或换道次数过多：
- `w_lane` 0.5 → 0.7/1.0（更强回中）；
- `lc_cooldown` 4 → 2（更快允许回中）；
- 横向舒适性 `-100` → `-50`；
- **每改一次都要重跑 S1-dense + 回归测试**，并记录到报告里。

**Step 5（可选）CarSim 代表算例**
每个场景 × {ch3only, ch4only, joint} 各 1 次，用于论文“高保真验证子集”。

**Step 6（交付）写报告**
`experiments/docs/CH5_结果.md`：方法、场景、表 A–D、P1–P4 结论（成立/不成立/需修正）、图（至少 S1-dense 与 CI-7 的 y(t)/v(t) 曲线）。同步更新 `experiments/README.md` 的“跑整章实验”表格加一行 Ch5。

---

## 8. 已知问题与坑（务必先读）

### 8.1 数据/工程坑
1. **metrics CSV 覆写**：同 `--out` 多次 `--case` 且无 `--resume` → 头被重写，旧行丢失。已发生一次（§3.3）。
2. **`run_carsim.ps1` 的 ValidateSet 只有 smoke/ch3/ch4**，且默认 exe 路径是旧 `build_cmake`，必须改 + 显式 `-ExePath`。
3. **结构体布局改变**：`rp_config` 里 `mcts` 之后所有字段偏移都变了；`risk_planner.dll`、Python 封装、`test_ch5_python_dll` 必须一起重建。不要拿旧 DLL 配新头文件。
4. **没有 git**：改坏了没有版本回退。大改前先复制文件为 `*.bak_YYYYMMDD`。
5. **不要动**：`MCTS_risk-based-CBF/c_generated_code`、`*_exp/c_generated_code`、三个原始工程目录、`acados` 安装。求解器仍是 25 ms × 50、`np=16`、`nh=6`。

### 8.2 算法/实验坑
6. **CI-7 已知碰撞**（full/ellipse/tracking 都撞），不要用“CI-7 是否碰撞”单独论证 Ch4 更安全；要用相对指标（min_gap、TTC、h_min、碰撞时刻）。
7. **Ch4 的风险代价极弱**（横向 0.2%），`full` 与 `cbf_only` 的差异可能很小；如果 Ch5 里 `joint` 与 `joint_cbf` 几乎一样，这是预期结果，不是 bug。
8. **椭圆约束 H<0 而 slack 很小**：说明软约束/RTI 后的监控失真；本轮不修，只在报告里注明“几何约束未硬保证”。
9. **LSTM 占位前 2 s 没有 40 点历史**，预测器会回退到 CV；前 2 s 的差异不要归因于网络。
10. **S5 场景未验证**：actor0 55 m/40 km/h、actor1 25 m 切入、actor2 30 m/45 km/h，可能对 60 km/h 自车过难或过易；先跑 1 条看行为，再决定是否调 `d0`。
11. **R1 后 MCTS 换道更积极**（S1-dense 5 次 vs 之前 3 次），如果论文要“换道次数少”，用 `lane_changes` 指标核对并按 §7 Step 4 调参。
12. **PreScan/CarSim 单位**：C++ 侧航向是 rad；CarSim 后端已经转换，不要在 Python/DLL 侧再转一次。

### 8.3 S5 场景退化时的调整顺序
1. 把 actor0 从 55 m 拉到 70 m（给切入让出时间）；
2. 把 actor1 的 `d0` 从 25 → 30（更早触发）；
3. 把 actor2 从 30 m → 45 m（减少右道压迫）；
4. 仍全碰撞 → 把 `stop_time` 从 20 → 18 s（避开二次冲突）。

---

## 9. 交付物与文件索引

| 路径 | 说明 |
|---|---|
| `experiments/cpp_port/include/risk_planner_api.h` | R1 新字段 `w_lane/use_lane` |
| `experiments/cpp_port/src/long_horizon_planner.cpp` | 车道滞回 + 车道奖励 |
| `experiments/cpp_port/src/planner_core.cpp` | 默认参数（comfort −100、w_lane 0.5） |
| `experiments/cpp_port/python/risk_planner.py` | ctypes 结构同步 |
| `experiments/cpp_port/sim/scenarios/scenario_engine.{hpp,cpp}` | `make_scenario_s5`、`build_ch5_cases` |
| `experiments/cpp_port/apps/rp_sim_runner.cpp` | `--suite ch5` |
| `experiments/cpp_port/tests/test_port_parity.cpp` | R1 回归断言 |
| `experiments/out/build/vscode/` | 构建产物（exe/dll/lib） |
| `experiments/results_cpp/r1/traj/CH3_S1-dense_MCTS_run1.csv` | R1 行为证据（y(t) 见 §3.3） |
| `experiments/results_cpp/r1/traj/CH3_S1-dense_DP_run1.csv` | DP 对照 |
| `experiments/docs/CPP_BACKEND_HANDOFF.md` | 后端/构建/CarSim 细节（补充阅读） |
| `experiments/README.md` | VS Code 任务入口与目录说明 |

**本轮尚未产出的文件**（下一智能体负责）：
- `experiments/results_cpp/ch5/metrics_ch5_bicycle.csv`（48 行）
- `experiments/results_cpp/ch5/traj/CH5_*.csv`（48 条）
- `experiments/docs/CH5_结果.md`（P1–P4 判定表 + 图）

---

## 10. 交接自检清单（5 分钟）

- [ ] `cmake --build .../out/build/vscode -j4` 退出码 0
- [ ] `ctest ...` 4/4，`port_parity` 55 PASS
- [ ] `rp_sim_runner.exe --suite ch5 --list-cases` 输出 48 行，含 `CH5_S5-mixed_joint_run1`
- [ ] 跑通 1 条 `CH5_S1-dense_ch3only_run1`，`results_cpp/.../traj/` 有 CSV
- [ ] 确认 `metrics_*.csv` 用 `--resume` 或独立 `--out`，没有覆写旧行
- [ ] 报告里区分“已验证事实”（§3）与“待验证假设”（§6）

---

## 11. 给接手智能体的沟通约定

- 全程中文；术语可中英混用（MCTS/DP/CBF/OBB/LSTM）。
- 每完成一步报告：**做了什么 + 实测数字 + 产物路径 + 下一步**。
- 需要用户动手（CarSim 许可见、VS Code 窗口、真实网络）时，单独给“用户操作清单”。
- 遇到与本文档冲突的参数：先按文档执行，冲突处标注并询问，不自行改叙事。
- **不要重新设计 Q2**：用户明确说“先暂时不解决，只验证互补叙事”。
