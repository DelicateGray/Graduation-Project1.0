# HANDOFF · 第四章 T0 达标任务清单（任务制）

> 版本：2026-12-10。本文档按**任务**组织，不排时间线。
> 每个任务给出：依赖、改动位置、代码、验证命令、通过数值、失败处理。
> 与 `HANDOFF_CH4_CBF_KERNEL.md`（设计版）的区别：那份讲**为什么**，这份讲**做什么**。

---

# 0. T0 验收口径

| 编号 | 结果 | 通过判据 |
|---|---|---|
| **T0-1** | 第四章单独：回放能看出避让 | `ch4kernel / full_k2`：CI-6 `max\|Δy\| ≥ 1.5 m` 或 `Δv ≥ 10 km/h`；BR-02 `min_gap ≥ 1.5 m` 且 `v_min ≤ 25 km/h`；CI-4/CI-5/SIDE-01 `max\|Δy\| ≤ 0.1 m` |
| **T0-2** | 联合不退化第三章 | Ch3 六场景：`joint_k2` vs `ch3only` 轨迹 RMS ≤ 0.2 m、`lane_changes` 相同、`v_mean` 相对差 ≤ 1%、`jerk_rms` 不劣于 +5% |
| **T0-3** | 联合不退化第四章 | CI/BR：`joint_k2` vs `ch4only` 的 `min_gap` / `min_ttc` 不下降 |
| **T0-4** | 略大于 2 | 并集碰撞数最少，且至少一个场景 `min_ttc` 同时优于 `ch3only` 与 `ch4only` |

---

# 1. 现状快照（先看这里，避免重复劳动）

## 1.1 已具备（不要重做）

| 能力 | 入口 | 方法名 |
|---|---|---|
| 专利风险核（世界轴高斯） | 默认 | `full` |
| 周车航向旋转核 | `enable_front_rotated_kernel` | `full_rotated` |
| 冲突度幅值（TTC/侵占） | `enable_conflict_amplitude` | `full_conflict` |
| 组合核：旋转 + 紧凑横向 + 冲突度 | `set_lane_half` + 上两项 | **`full_k2` / `joint_k2`** |
| 预测屏障（witness + 相对速度） | `enable_predictive_barrier` | `full_preview` |
| 联合套件 | `--suite ch5kernel` | `ch3only / joint / joint_k2 / ch4only` |
| 负对照场景 | `build_ch4_kernel_cases` | `FOLLOW-01 / SIDE-01` |
| 场景参数 CLI | `--ci-d0/--ci-dv/--ci-tlc/--ci-delay` | — |
| 控制参数 CLI | `--ctl-sigma-min/--ctl-a-base/--cbf-lane-half/--cbf-amp-*` | — |
| k2 的语义 | `scenario_engine.hpp`：`uses_k2()` = FrontCompact；`uses_conflict_amplitude()` 含 k2 | — |

## 1.2 未具备（本清单的四个代码任务 + 三个跑数任务）

| 缺口 | 证据 | 对应任务 |
|---|---|---|
| 单帧求解失败即**永久**故障停车 | `mpc_controller.cpp:723` 仍是 `if (acados_status != 0)` + `latched_fault_` | **T1.1** |
| `MAXITER(2)` 被当失败 | 同上；MATLAB 自检接受 `[0 2]` | **T1.1** |
| 风险 CBF 的 stage-0 约束在已入壳时恒不可行 | 只有 `full_preview` 把 `lh_[2]` 置 -1e9（`:215`）；风险 CBF 路径没有 | **T1.2** |
| 急刹/故障制动**回正到车道中心** | `mpc_controller.cpp:406-407` 的 `round(d/lane_width)` | **T1.3** |
| 冲突预测窗只有 3.0 s | `conflict_amplitude.cpp:78` 的 `min(knot, cfg.plan.T)` | **T2** |
| 终值速度参考在 LANE 模式下恒为 `v_des` | `mpc_controller.cpp` 的 `yref_e[3] = ref_v[N]` | **T3**（条件） |

---

# 2. 任务 T1 · 求解失败策略（代码，三处小改）

**依赖**：无。**服务于**：T0-1、T0-3（BR-02 的直接病灶）。
**背景**：acados 状态码 `0=SUCCESS, 1=NAN, 2=MAXITER, 3=MINSTEP, 4=QP_FAILURE, 5=READY`。BR-02 在 13.800 s 出 `4`，随后锁存 → 故障停车 249 帧 → `min_gap` 从 1.68 掉到 0.41。

## T1.1 状态白名单 + 单帧失败不锁存

**文件**：`src/mpc_controller.cpp:723`（连同前后几行整块替换）

```cpp
// 现状
if (acados_status != 0 || !finite_ok || !finite_input) {
    latched_fault_ = (acados_status != 0) ? RP_ERR_SOLVER : RP_ERR_DIVERGED;
    apply_brake(obs, RP_CONTROL_FAULT_STOP, ctrl);
    return latched_fault_;
}
```

```cpp
// 改为
const bool status_ok = (acados_status == 0 || acados_status == 2);  // SUCCESS / MAXITER
if (!status_ok || !finite_ok || !finite_input) {
    if (++solver_fail_streak_ < 5) {          // 125 ms 容忍窗
        ctrl = {};
        ctrl.n = 5;
        ctrl.u[0] = fb_[0] * 0.1;
        for (int i = 0; i < 4; ++i) ctrl.u[1 + i] = fb_[1 + i] * 100.0;
        control_state_ = {RP_CONTROL_MPC, 0, RP_OK};
        diag.solver_status = acados_status;
        return RP_ERR_SOLVER;                 // 上报，不拉闸
    }
    latched_fault_ = (acados_status != 0) ? RP_ERR_SOLVER : RP_ERR_DIVERGED;
    apply_brake(obs, RP_CONTROL_FAULT_STOP, ctrl);
    return latched_fault_;
}
solver_fail_streak_ = 0;
```

**头文件** `src/mpc_controller.hpp`：加成员 `int solver_fail_streak_ = 0;`；`reset()` 里清零。
**注意**：`rp_step` 会把 `RP_ERR_SOLVER` 原样返回，runner 已容忍该状态（不终止用例）。

## T1.2 风险 CBF 的 stage-0 放开

**文件**：`src/mpc_controller.cpp`，两处设置 `lh_` 的循环（`:265-268` 的 reset 与 `:669-672` 的求解前）。

```cpp
// init(): 在 lh_ 构造完成之后
lh0_ = lh_;                 // std::array<double, CBF_MPC_MODEL_NH>
lh0_[2] = -1e9;             // stage 0 放开 CBF（当前状态不可控）
```

```cpp
// reset() 与求解前：k>=1 用 lh_，k=0 用 lh0_
for (int k = 1; k < CBF_MPC_MODEL_N; ++k) {
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "lh", lh_);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, k, "uh", uh_);
}
ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, 0, "lh", lh0_);
ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, 0, "uh", uh_);
```

**头文件**：加 `std::array<double, CBF_MPC_MODEL_NH> lh0_{};`。
**与 `full_preview` 的关系**：那条路径已经在 `enable_predictive_barrier()` 里把 `lh_[2]` 置 -1e9；本任务只影响风险 CBF 路径，两者不冲突。

## T1.3 制动保持横向偏移

**文件**：`src/mpc_controller.cpp:406-407`

```cpp
// 现状
const double lane = cfg_.lane_width > 0 ? std::round(d / cfg_.lane_width) * cfg_.lane_width : d;
stop_lane_d_ = std::min(limit, std::max(-limit, lane));
```

```cpp
// 改为
stop_lane_d_ = std::min(limit, std::max(-limit, d));   // 保持当前偏移，不回正
```

## T1 验证

```powershell
cd G:\risk\final\experiments\cpp_port ; cmake --build --preset typical20
cd G:\risk\final\experiments
$R = ".\out\build\typical20_release\rp_sim_runner.exe"
& $R --suite v2ch5 --plant bicycle --method joint_k2 --scenario BR-02 --out .\results_cpp\t1\br02
```

| 字段 | 现状 | 通过 |
|---|---|---|
| `min_gap_m` | 0.413 | **≥1.5** |
| `fault_stop_frames` | 249 | **0** |
| `solver_nonzero` | ≥1 | 0~2（允许偶发） |
| `ax_min` | — | ≥ −6 m/s² |

**失败处理**：读 `traj/*.csv` 在 13.0–14.0 s 的 `ego_y`。
- 若 13 s 已偏移 >1 m、14 s 回到 0 → 还有别处回正（检查 `LeadBrakeDemand::Slow` 的 `ref_v` 重定时），继续找。
- 若 `min_gap` 在 13.8 s **之前**就已 <1.5 m → CBF 真的没刹住，转 T3。

---

# 3. 任务 T2 · 冲突预测窗 3.0 → 4.0 s（代码）

**依赖**：无。**服务于**：T0-1（切入）、T0-4。
**背景**：CI-7 的真实冲突在 3.6 s，`min(knot, plan.T=3.0)` 把它截掉 → `ttc=∞` → `conflict=0` → `a=0` → CBF 全程不介入（`joint_k2` 与 `ch3only` 逐位相同）。

**文件**：`src/conflict_amplitude.cpp:69-97` 的预测循环。

1. 循环上界由 `cfg.plan.N` 改为 `n2 = round(horizon/dt)`，其中 `horizon = max(cfg.plan.T, options.t_ref)`；
2. `j >= cfg.plan.N` 时用 P2 尾部平均速度做 CV 外推：

```cpp
const double horizon = std::max(cfg_.plan.T, options.t_ref);
const int n2 = static_cast<int>(std::lround(horizon / cfg.plan.dt));
// 尾部速度（取最后 4 个 P2 结点）
Vec2 tail_v{(p2[k_last] - p2[k_prev]) / (m * cfg.plan.dt),
            (p2[k_last + 1] - p2[k_prev + 1]) / (m * cfg.plan.dt)};
...
const bool outside = (j >= cfg.plan.N);
const Vec2 next = outside ? Vec2{last.x + tail_v.x * (knot - last_t),
                                 last.y + tail_v.y * (knot - last_t)}
                          : Vec2{p2[k], p2[k + 1]};
...
if (outside) result.conflict *= 0.8;    // 外推段打折，防远处误报
```

**保持**：`result.ttc` 的语义不变；`d_enter`、`gain` 的默认值不变。

## T2 验证

```powershell
& $R --suite v2ch5 --plant bicycle --method joint_k2 --scenario CI-7 --out .\results_cpp\t2\ci7
```

| 字段 | 现状 | 通过 |
|---|---|---|
| `joint_k2` 与 `ch3only` 是否逐位相同 | 是 | **否**（必须出现差别） |
| `min_ttc_s` | ≈ ch3only | **比 ch3only 高 ≥0.2 s** |
| `ax_max` | 0.11 | **≥2.0 m/s²** |
| `collision` | 0 | 保持 0 |

**失败处理**：若仍逐位相同，说明 `conflict` 仍为 0。打印 `conflict_diagnostics_[i].ttc` 确认；若 `ttc` 仍为 `inf`，把 `--cbf-ttc-ref 5.0` 再试一次（让 `ttc=3.6` 也能得到 `conflict=0.28`）。

---

# 4. 任务 T3 · 终值速度限幅（条件任务）

**触发条件**：T1、T2 都完成，且 **BR-02 的 `min_gap` 仍 <1.5 m**。
**背景**：LANE 模式下 `ref_v[k] = cfg_.v_des` 对所有 k 成立，终值参考在 1.25 s 处把速度拉回 16.7 m/s，与 CBF 的制动对抗 → 偏好“晚刹、急刹”。

**文件**：`src/mpc_controller.cpp`，在 `p_all` 构造完成、`ref_v[]` 构造完成之后加：

```cpp
// 允许接近速度：由 stage-0 的 barrier 条件反解
//   -∇r·v + γh = 0  =>  v = γ·h / (d_norm·|∇r|)
double h0 = 0.0, res0 = 0.0, rnorm0 = 0.0;
evaluate_stage0_cbf(obs, p_all, h0, res0, rnorm0);
const double gamma = cfg_.ctl.gamma_cbf;
const double dnorm = 1.0 / ((1.0 + rnorm0 / std::max(1e-9, 1.0 - rnorm0)) *
                            (1.0 + rnorm0 / std::max(1e-9, 1.0 - rnorm0)));
// 由 cbf_res = -dnorm*|∇r·v| + γh 反解：|∇r·v| = γh - res
const double grad_dot_v = gamma * h0 - res0;
const double v_safe = (grad_dot_v > 1e-6) ? gamma * h0 / grad_dot_v * obs.ego.vx
                                          : obs.ego.vx;
for (int k = 0; k <= N; ++k)
    ref_v[k] = std::min(ref_v[k], std::max(0.0, std::min(v_safe, obs.ego.vx)));
```

> 上式是一个**保守的一阶近似**（用当前帧的 `∇r` 与 `h` 代理整条时域）。它只用于“给参考限幅”，不进入约束，因此不会破坏可行性。
> 若实现时觉得推导繁琐，可用更简版本：`v_safe = obs.ego.vx * h0 / max(h0, 0.05)`，等价于“裕度越小、允许速度越低”。

## T3 验证

同 T1 的 BR-02 命令，另加 CI-7。判据：`min_gap` 提升且 `ax_min` 不劣于 −6 m/s²；CI-7 的 `ax_max` 仍 ≥2。

---

# 5. 任务 T4 · 第四章单独验收（跑数，T0-1）

**依赖**：T1、T2（T3 视情况）。

```powershell
$R = ".\out\build\ch4_rotated_release\rp_sim_runner.exe"   # 核 v2 在旋转构建里
$O = ".\results_cpp\t4_ch4"
& $R --suite ch4kernel --plant bicycle --method full_k2   --viewer --out $O\k2
& $R --suite ch4kernel --plant bicycle --method full      --out $O\patent
& $R --suite ch4kernel --plant bicycle --method full_rotated --out $O\rotated
& $R --suite ch4kernel --plant bicycle --method full_preview --out $O\preview
```

**逐项对照 T0-1**：

| 场景 | 指标 | 通过 |
|---|---|---|
| CI-6 | `max\|Δy\|`（由 `traj/*.csv` 计算）或 `Δv` | ≥1.5 m 或 ≥10 km/h，且早于 `min_gap` 时刻 ≥0.5 s |
| CI-7 | `v_min` | ≤45 km/h |
| BR-02 | `min_gap` / `v_min` | ≥1.5 m / ≤25 km/h |
| CI-4、CI-5、SIDE-01 | `max\|Δy\|` / `v_min` | ≤0.1 m / ≥59 km/h |
| 全部 | `delta_max` | ≤5° |
| 全部 | `mpc_ms_max` | ≤22 ms |

**回放验收**：在 viewer 的“第四章 · CBF 核验证”里播 CI-6 与 BR-02，确认肉眼可见（这是 T0-1 的原文要求，脚本判据不能替代）。

---

# 6. 任务 T5 · 联合不退化验收（跑数，T0-2 / T0-3）

**依赖**：T1、T2。

```powershell
$R = ".\out\build\typical20_release\rp_sim_runner.exe"
& $R --suite v2ch3     --plant bicycle --out .\results_cpp\t5\ch3
& $R --suite ch5kernel --plant bicycle --out .\results_cpp\t5\joint
```

**T0-2（Ch3 六场景）**：逐 case 比较 `joint_k2` vs `ch3only`

| 指标 | 通过 |
|---|---|
| 横向轨迹 RMS | ≤0.2 m |
| `lane_changes` | 相同 |
| `v_mean` | 相对差 ≤1% |
| `jerk_rms` | 不劣于 +5% |
| `plan_switches` | 差 ≤1 |

**T0-3（CI/BR）**：`joint_k2` vs `ch4only` 的 `min_gap`、`min_ttc` 不下降。

**失败处理**：若 T0-2 超差，说明 CBF 仍在干扰规划器 → 先降 `gain`（`--cbf-amp-gain 1.0`），再考虑降 `sigma_min`。**不要**去改第三章参数。

---

# 7. 任务 T6 · “>2”证据（条件任务）

**触发条件**：T4、T5 都通过，但并集上 `joint_k2` 没有任何一项严格优于两个单域（即 T0-4 不过）。

说明“规划器在当前场景集里从不失手”，需要换测试集制造失手：

| 压力轴 | 命令要点 | 预期 |
|---|---|---|
| 规划器风险意识缺失 | `--w-risk 0`（保留 MCTS，只去风险回报） | CBF 能否补回安全 |
| 低附着 | `--mu 0.3` | 规程运动学不看 μ，CBF 在实测状态上 |
| 短 TTC | `--ci-d0 15`、`--ci-tlc 7` | 3 s 视野不足，冲突窗 4 s 补位 |
| 预测失真 | 噪声档 `iid0.5/drift0.5/delay0.2` | 承诺期 0.5 s vs 25 ms 重评 |

**选择规则（写进论文）**：只在 `ch3only` 臂上挑失效场景，再在所有臂上评估。主端点 `min_ttc`（连续），`collision` 用 Wilson 区间，不做显著性主张。

---

# 8. 任务依赖

```
T1（故障策略）──┬──> T4（第四章单独）──┐
                │                       ├──> T5（联合）──> 判 T0-1..T0-3
T2（冲突窗）────┘                       │
                                        └──> 若 T0-4 不过 ──> T6
T3（终值限幅）── 条件：T1 后 BR-02 仍 <1.5 m
```

- **T1 与 T2 可并行**（不同文件）；
- **T4 与 T5 可并行**（不同构建）；
- T3 只在 T1 失败时插入；
- T6 只在 T0-4 不过时启动。

---

# 9. 本清单明确**不做**的事

| 不做 | 原因 |
|---|---|
| 加长控制时域（N=80 或 Ts=40 ms） | 会让 QP 更难解、逼近 25 ms 周期；短视的真实机制是终值参考（T3），不是视野 |
| 改 `lane_half`（已定 2.2） | 已定档；扫参放 T6 之后 |
| 改第三章任何参数（`--time-tau/--mcts-gamma/--w-*`） | 第三章是冻结基线，改了就失去“不退化”的比较基准 |
| 重开风险代价通道（footprint 模型里已换成路面中心带） | 与 T0 无关，会引入新变量 |
| 新增旋转核/预测屏障变体 | `full_preview` 已有，先跑通 T4 再说 |

---

# 10. 交付物与数据格式

每个跑数任务交付三样：

1. `metrics_*.csv`（原始）；
2. 一张汇总表：`case | method | collision | min_gap | min_ttc | rnorm_max | ax_max | delta_max | jerk_rms | fault_stop_frames`；
3. 一句话结论：对应 T0 的第几条、过/不过、差多少。

回放证据（T0-1 专用）：CI-6 与 BR-02 各一段 `traj/*.csv` 或 viewer 截图，标注“避让动作发生时刻”与 `min_gap` 时刻。
