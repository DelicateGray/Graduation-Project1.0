# HANDOFF · 第四章 BR 两处修复（监督器横向门限 + 制动保持横向偏移）

> 版本 2026-12-14 · 交接对象：执行智能体或本人 · 语言：全程中文
> 上游决策：本章方法 = **`full_k2`**；两处改动**同批做**；BR 判据不设绝对阈值（见 [第四章_前车急刹场景补充方案.md](第四章_前车急刹场景补充方案.md) §3.5、§4）
> 本文件只讲**做什么、怎么验证**；为什么这样设计见上游方案 §1.4 与 §3.3

---

## 0. 一句话任务

改两处控制器实现（`brake_supervisor.hpp` 的同车道横向门限、`mpc_controller.cpp` 的制动参考横向保持），重建 25 ms 构建，跑**成对回归（改动前 / 改动后各 48 组）**，证明：BR-02 不再在 3.3–4.2 s 之间丢失已识别的急刹前车、且不引入任何新碰撞 / 新越界 / 新故障停车 / 新误制动。

**红线（任一不满足即回退，不得带病成文）**

| # | 红线 |
|---|---|
| R1 | 14 个 `ch4kernel` 场景 ×3 种子：碰撞数、越界数、故障停车数均**不增加** |
| R2 | 负对照 `FOLLOW-01` / `SIDE-01`：`lead_brake_frames == 0`、`fault_stop_frames == 0`、`max\|Δy\| ≤ 0.1 m` |
| R3 | BR-02 三种子：`lead_brake_frames` 不减少；`min_gap_m` 下降不超过 0.05 m |
| R4 | `ctest` 全绿；`test_brake_supervisor` 新增三条断言通过 |
| R5 | 改动后 `rp_sim_runner.exe` 的 SHA-256 与基线不同（防止"忘记重建"） |

---

## 1. 病灶（先读，避免改错方向）

### 1.1 横向门限把周车车长投到了横向判据上（改动 A）

现状 `cpp_port/src/brake_supervisor.hpp:37-52`：

```cpp
            const double ca = std::fabs(std::cos(a.yaw - obs.ego.yaw));
            const double sa = std::fabs(std::sin(a.yaw - obs.ego.yaw));
            ...
            const double length = a.length > 0. ? a.length : 5.;
            const double width = a.width > 0. ? a.width : 1.9;
            if (forward <= 0. || std::fabs(lateral) >= .5 * (cfg.veh.width + width * ca + length * sa)) continue;
```

门限 = `0.5·(自车宽 + 周车宽·|cos| + 周车长·|sin|)`。相对航向一出现，`length·|sin|` 就把门限推大：正对时门限只有 1.90 m，相对航向 5° 时变成 2.13 m、10° 时 2.36 m——**方向是反的**（偏航应更保守，而不是更宽松），而且门限随车长变化，等于让"同车道"判据依赖车辆型号。

实测证据：`results_cpp/k2_ci13_br28_focus_20261210/diagnostics.csv:82` —— 3.350 s 自车横移 0.2546 m，前车在自车纵轴上的投影横距 **2.165 m**，当帧门限 **2.135 m**，`Mode::Slow` 的限速被撤销；4.150 s 才重新触发。文档 `CI与BR基线结果.md:42,47` 已把这条列为 BR 的第一优先问题。

### 1.2 制动时把参考横坐标吸附到车道中心（改动 B）

现状 `cpp_port/src/mpc_controller.cpp:583-588`：

```cpp
    if (!braking_) {
        const double limit = std::max(0.0, cfg_.road_half_w - 0.5 * cfg_.veh.width);
        const double lane = cfg_.lane_width > 0 ? std::round(d / cfg_.lane_width) * cfg_.lane_width : d;
        stop_lane_d_ = std::min(limit, std::max(-limit, lane));
        braking_ = true;
    }
```

进入任一制动源（`LEAD_BRAKE` / `PLAN_BRAKE` / `FAULT_STOP`）的第一帧，把参考横坐标吸附到**最近车道中心**；随后 `apply_brake` 里的前视纯跟踪会持续打角把车拉回中心。后果：制动帧多出横向指令与 jerk；若制动发生在跨线或绕行中，还会把车拉向与障碍相同的车道线。`HANDOFF_CH4_T0_TASKS.md:44,114-127`（T1.3）早已列出，代码至今未改。

---

## 2. 改动 A · 监督器横向门限（`cpp_port/src/brake_supervisor.hpp`）

### A1 结构体加跟踪状态（`:91` 附近）

```cpp
    struct Lead { bool valid; double x, y, vx, vy, decel; bool in_gate; };
```

> `Lead{}` 聚合初始化会把 `in_gate` 置 `false`，`last = Lead{}` 的失效分支无需再改。

### A2 门限常量（`:88-90` 的常量区）

```cpp
    // 同车道占用走廊：自车半宽 + 周车半宽 + 固定裕量。
    // 邻道车中心距 3.5 m > 2.20 m，仍被排除；跨线车 2.0 m 左右纳入。
    static constexpr double gate_margin = .30;
    static constexpr double gate_hysteresis = .10;
```

### A3 循环体（替换 `:30-52` 中对应行）

原顺序是"先写 `last`，后判门限"，要先取旧状态再用：

```cpp
            if (!a.valid) { last = Lead{}; continue; }
            const bool tracked_before = last.valid && last.in_gate;
            const double dx = a.x - obs.ego.x, dy = a.y - obs.ego.y;
            const double forward = c * dx + s * dy;
            const double lateral = -s * dx + c * dy;
            const double ca = std::fabs(std::cos(a.yaw - obs.ego.yaw));
            const double sa = std::fabs(std::sin(a.yaw - obs.ego.yaw));
            const double lead_speed = std::max(0., c * a.vx + s * a.vy);
            double decel = 0.;
            if (last.valid && dt > 0. && dt < .25 &&
                std::hypot(a.x - last.x, a.y - last.y) <= 2. + 60. * dt) {
                const double measured = -((a.vx - last.vx) * c + (a.vy - last.vy) * s) / dt;
                decel = std::max(0., std::min(10., last.decel + dt / (dt + .05) * (measured - last.decel)));
            }
            last = {true, a.x, a.y, a.vx, a.vy, decel, false};
            const double length = a.length > 0. ? a.length : 5.;
            const double width = a.width > 0. ? a.width : 1.9;
            // 横向占用判据只看中心距，不再把周车车长按相对航向投到门限上；
            // 已在跟踪的目标给 0.10 m 迟滞，避免在门限附近反复开关。
            const double gate = .5 * (cfg.veh.width + width) + gate_margin;
            const bool in_gate = std::fabs(lateral) < gate + (tracked_before ? gate_hysteresis : 0.);
            last.in_gate = in_gate;
            if (forward <= 0. || !in_gate) continue;
            const double gap = forward - .5 * (cfg.veh.length + length * ca + width * sa);
```

> `gap` 仍用车形投影（保守，偏航时略小），只有**门限**改成中心距；`ca/sa` 因此保留。

### A4 数值核对（写进交接记录即可，不必进论文）

| 相对航向 | 旧门限 | 新门限 | 邻道 3.5 m | 跨线 2.1 m | BR-02 事发帧 2.165 m |
|---|---|---|---|---|---|
| 0° | 1.90 m | 2.20 m | 排除 | 纳入 | 纳入 |
| 5° | 2.13 m | 2.20 m | 排除 | 纳入 | **纳入（原为排除）** |
| 10° | 2.36 m | 2.20 m | 排除 | 纳入 | 纳入 |

> 注意最后一列的方向：相对航向 **>5°** 时新门限比旧门限**更紧**（2.20 < 2.36）。这是有意的——"斜着指过来"的车不应该因为航向差就获得更宽的占用走廊。若回归发现切入工况因此变差，只调 `gate_margin`（0.30 → 0.35），不要恢复车长项。

### A5 单元测试（`cpp_port/tests/test_brake_supervisor.cpp`，追加到 `return 7` 之后）

```cpp
    // 8: 相对航向下，同车道前车仍应被跟踪（旧门限在 2.10 m 处会丢车）
    rp_core::LeadBrakeSupervisor yawed;
    rp_observation obs2{};
    obs2.ego.vx = 16.5;
    obs2.ego.yaw = 0.05;
    const double cf = std::cos(obs2.ego.yaw), sf = std::sin(obs2.ego.yaw);
    // rp_agent_state 字段顺序：{valid, x, y, yaw, vx, vy, length, width}
    auto place = [&](double fwd, double lat) {
        obs2.agents[0] = {1, cf * fwd - sf * lat, sf * fwd + cf * lat, 0., 4.0, 0., 5., 1.9};
    };
    place(15., 2.10);
    if (yawed.step(obs2, cfg).mode != Mode::Emergency) return 8;
    // 9: 已跟踪目标在 2.25 m 处凭迟滞保持
    obs2.t += .025;
    place(15., 2.25);
    if (yawed.step(obs2, cfg).mode != Mode::Emergency) return 9;
    // 10: 越过 2.20 + 0.10 m 且迟滞窗口过后释放
    obs2.t += .30;
    place(15., 2.40);
    if (yawed.step(obs2, cfg).mode != Mode::None) return 10;
```

> 前车速度取 4 m/s 是为了让 `closure()` 立刻判定为紧急（`closure` 假定前车保持当前车速，速度差 0.5 m/s 时不会触发，别用 16.0 m/s 写测试）。

### A6 预期副作用（回归要盯的点）

- BR / BS：前车被跟踪得更久 → `lead_brake_frames` 增加，限速不再抖动。
- CI：切入车穿过 2.2 m 走廊时更早进入 `Mode::Slow` → `v_mean` 可能略降；不得出现新碰撞。
- 负对照：邻道 3.5 m 仍被排除，`lead_brake_frames` 必须为 0。

---

## 3. 改动 B · 制动保持横向偏移（`cpp_port/src/mpc_controller.cpp:583-588`）

### B1 替换代码

```cpp
    if (!braking_) {
        const double limit = std::max(0.0, cfg_.road_half_w - 0.5 * cfg_.veh.width);
        // 紧急制动纵向优先：保持进入制动时实测的横向偏移，只做路界收缩，
        // 不再把参考吸附到最近车道中心（T1.3）。吸附会在制动帧产生额外
        // 横向指令与 jerk，并可能把车拉向障碍所在车道。
        stop_lane_d_ = std::min(limit, std::max(-limit, d));
        braking_ = true;
    }
```

### B2 影响面

- 调用点三处：`mpc_controller.cpp:663-667`（输入非法）、`:690-711`（前车/规划制动）、`:955-962`（求解失败）。
- `stop_lane_d_` 只在 `apply_brake` 内使用（`mpc_controller.hpp:73`），`braking_` 在 `:426-429` 与 `:703-704` 复位，无需新增状态。
- `d` 来自 `ref_->xy2sd(ego.x, ego.y, s, d)`，与 `sd2xy(s+preview, stop_lane_d_)` 同一坐标系，符号一致。

### B3 测试面

| 测试 | 影响 | 处理 |
|---|---|---|
| `test_carsim_fault_stop.cpp:84-93` | 断言驻停后 `\|vx\| ≤ 0.10 m/s`、纵向漂移 ≤ 0.10 m、`holding` | 保持横向偏移后横向漂移更小，断言不变 |
| `test_port_parity.cpp:593` | 只断言 `source == PLAN_BRAKE` 与 `solver_status == NOT_RUN` | 不受影响 |
| `test_brake_supervisor.cpp` | 只测监督器与执行器 | 不受影响 |

### B4 不在本单范围

"制动 3 s 内平滑回正"（速率限幅变体）先不做。若后续审稿要求"不长期骑线停车"，再单独立项：在 `apply_brake` 里对 `stop_lane_d_` 加 ≤0.3 m/s 的收敛率。

---

## 4. 执行顺序（顺序错了基线就丢了）

```
T1  冻结基线：记录当前 exe 的 SHA-256 → 用**未改动**的二进制跑 48 组 → 存 baseline/
T2  改 A（supervisor）+ 加单测
T3  改 B（apply_brake）
T4  configure + build 25 ms（ch4-ci-tail）；跑 ctest
T5  记录改动后 exe 的 SHA-256（必须与 T1 不同）
T6  用新二进制跑同一组 48 组 → 存 after/
T7  跑 diff 脚本 → 差异表 + 红线判定
T8  出 BR-02 前后对照图；写一句话结论
```

> 两条臂（baseline / after）必须各自从空目录起算，**不要**用 `--resume` 去继承另一臂的结果；只有在同一臂内追加第二个 `--scenario` 时（见 T1 第 3 条）才需要 `--resume`，否则表头会重写、上一批行被截掉。

---

## 5. 命令（在 `G:\risk\final\experiments` 下 `pwsh`）

### T1 基线

```powershell
$exe = "$PWD\out\build\ch4_ci_tail_release\rp_sim_runner.exe"
$root = "$PWD\results_cpp\ch4_gate_20261215"
New-Item -ItemType Directory -Force $root | Out-Null
(Get-FileHash $exe -Algorithm SHA256).Hash | Set-Content "$root\sha_baseline.txt"
$env:RP_SAFETY_STAGE = '3'

& $exe --suite ch4kernel --plant bicycle --method full_k2 --save-traj --viewer --out "$root\baseline"
& $exe --suite ch5kernel --plant bicycle --method joint_k2 --scenario CI-7 --save-traj --out "$root\baseline_ch5"
# 同目录第二次必须带 --resume，否则会重写表头把上一批行截掉（rp_sim_runner.cpp:821-841）
& $exe --suite ch5kernel --plant bicycle --method joint_k2 --scenario BR-02 --save-traj --resume --out "$root\baseline_ch5"
```

> 第一条覆盖 14 个场景 ×3 种子 = 42 组（含 `FOLLOW-01`、`SIDE-01` 负对照）；后两条补第五章联合的 6 组。

### T4 重建 + 单测

```powershell
cmake --preset ch4-ci-tail -S .\cpp_port
if ($LASTEXITCODE -ne 0) { throw 'configure 失败' }
cmake --build .\out\build\ch4_ci_tail_release --parallel 4
if ($LASTEXITCODE -ne 0) { throw 'build 失败' }
ctest --test-dir .\out\build\ch4_ci_tail_release --output-on-failure
```

> 用 `cmake --build <dir>`（不带 `--preset`）才连带编译测试目标；`ch4-ci-tail` 构建预设只编 `rp_sim_runner`。
> `full_preview` 若仍要出现在对照表：另跑 `cmake --preset ch4-preview-25ms -S .\cpp_port` 与对应 build + ctest。不阻塞本单。

### T6 改动后

```powershell
$exe = "$PWD\out\build\ch4_ci_tail_release\rp_sim_runner.exe"
$root = "$PWD\results_cpp\ch4_gate_20261215"
(Get-FileHash $exe -Algorithm SHA256).Hash | Set-Content "$root\sha_after.txt"
$env:RP_SAFETY_STAGE = '3'
& $exe --suite ch4kernel --plant bicycle --method full_k2 --save-traj --viewer --out "$root\after"
& $exe --suite ch5kernel --plant bicycle --method joint_k2 --scenario CI-7 --save-traj --out "$root\after_ch5"
& $exe --suite ch5kernel --plant bicycle --method joint_k2 --scenario BR-02 --save-traj --resume --out "$root\after_ch5"
```

---

## 6. 回归判据（48 组 / 每臂）

| 组 | 数量 | 通过条件 |
|---|---|---|
| `ch4kernel` CI-1..10 ×3 | 30 | R1 红线；`min_gap_m` 不下降 > 0.05 m；`min_ttc_s` 不下降；`v_end_kmh` 不下降 > 5 km/h |
| `ch4kernel` BR-02 ×3 | 3 | 不再出现 §1.1 的门限释放（用 `traj` 复算：3.20–4.30 s 内 `lead_brake_frames` 连续，不出现 `BRK_RELEASE`）；`lead_brake_frames` 增加或持平；`min_gap_m` 不下降 > 0.05 m |
| `ch4kernel` BS-01 ×3 | 3 | R1 红线；`min_gap_m` 不下降 > 0.05 m |
| `ch4kernel` FOLLOW-01 / SIDE-01 ×3 | 6 | R2 红线 |
| `ch5kernel` joint_k2 CI-7/BR-02 ×3 | 6 | R1 红线；规划首动作 `plan_a0` 分布不剧变（同种子的首动作改变数 ≤ 2） |

**注意**：`ch4kernel` 的 `full_k2` 自带 `barrier_*` 诊断列（`rp_sim_runner.cpp:450-452`），BR 的 B1–B5 判据直接从 `traj/*.csv` 取，不需要额外开关。

### 需要的对比脚本（新增 `scripts/diff_ch4_regression.py`，约 120 行）

- 输入：`baseline/metrics_ch4kernel_bicycle.csv`、`after/metrics_ch4kernel_bicycle.csv`（以及 ch5 一对）
- 按 `name` 内连接，逐例输出 `collision`、`collision_obb`、`offroad`、`fault_stop_frames`、`lead_brake_frames`、`min_gap_m`、`min_ttc_s`、`min_thw_s`、`v_end_kmh`、`jerk_rms`、`mpc_ms_max` 的 before/after/delta
- 内置红线判定，输出 `diff.csv` + `配对差异.md`（含"违反 R1–R5 的条目清单"）
- 退出码：0 = 全过；1 = 有红线违反（便于 CI 用）

---

## 7. 失败处理

| 现象 | 原因 | 处理 |
|---|---|---|
| CI 出现新碰撞 / `min_gap` 退化 | 门限过宽导致更早进入 `Slow` 甚至 `Emergency`，改变了切入相遇时序 | 把 `gate_margin` 0.30 → 0.20（门限 2.20 → 2.10 m；理论下限是 `0.5·(W_e+W_o)=1.90 m`，即 margin=0），只重跑 CI 组 |
| 负对照出现 `lead_brake_frames > 0` | 门限或迟滞把邻道车纳入 | 检查 `width` 是否是周车实际宽度；确认 `gate_margin` 未超 0.30 |
| BR 仍出现 3.35 s 释放 | `last.in_gate` 没写回 / `a.valid==0` 把历史清空 | 断言 `last.in_gate = in_gate` 在 `continue` 之前；检查 `history_` 是否被 `reset()` 提前清 |
| 制动保持导致越界 | `limit` 用了错误的半宽 | `limit = road_half_w − 0.5·veh.width`；路面半宽 5.25 m 时上限 4.32 m |
| `ctest` 红 | 单测返回值定位：8/9/10 对应 A 的新断言 | 先跑 `test_brake_supervisor.exe` 看返回码 |

---

## 8. 交付物

1. 两处代码 diff（附 `文件:行号`）；
2. `ctest` 全绿输出；
3. `results_cpp/ch4_gate_20261215/{baseline,after}/metrics_ch4kernel_bicycle.csv` 与 ch5 两份；
4. `diff.csv` + `配对差异.md`（含红线判定与一句话结论）；
5. BR-02 三种子的前后对照图：`gap(t)`、`lead_brake/限速区间`、`v(t)`、`ax(t)`；
6. `sha_baseline.txt` / `sha_after.txt`（确认二进制确实换过）。

---

## 9. 依赖与工时

| 项 | 值 |
|---|---|
| 依赖 | CMake + MinGW（`RP_MINGW_BIN` 见 `CMakePresets.json:10`）、acados 求解器目录、Bicycle 车模；CarSim **不需要**（本单只跑 Bicycle 回归） |
| 基线跑数 | 48 组 ≈ 1–1.5 h |
| 改动后跑数 | 48 组 ≈ 1–1.5 h |
| 代码 + 单测 | 0.5 d |
| 构建 + ctest | 0.3 d |
| 差异分析 + 图 | 0.5 d |
| **合计** | **约 2 d** |

---

## 10. 与上游方案其他任务的关系

- 本单**不含** CarSim 复核（属上游 §3.4 P2，9 次，另开批次）；
- 本单**不含** BR-01/BR-03 的档位开放（上游改动 #1，单独一单，避免与本单互相干扰）；
- 本单完成后，BR 的主结果矩阵（上游 P0/P1-a/P1-b）用**新二进制**重跑，旧二进制结果只作"修复前"对照，不再进正文主表。
