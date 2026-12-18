# LOCAL AGENT 指令：第三、四章补充实验（专利时域版）

> 读者：在用户本机（Windows，PreScan 2206 + MATLAB R2021b + CarSim 2020 + acados 0.3.1）执行实验的智能体。
> 编写：2026-11-26（云端智能体）。本文件与 `patch_ch34\` 代码包配套，是唯一执行依据。
> 语言：中文汇报；术语可中英混用。
> **代码均未在 MATLAB 中运行过**（编写端无 MATLAB）。每个阶段都有验收门槛：不通过就停在该阶段，修好后再往下走，并把原因与改动记入 §10 的回报。

---

## 0. 任务与红线

**任务**：在工程副本 `G:\risk\final\MCTS_risk-based-CBF_exp` 中完成以下工作：
1. 把长时域规划器按专利实施例改为 3 s@50 ms / 61 节点的 MCTS，短时域 CBF-MPC 改为 25 ms×50（1.25 s）；
2. 接入参数表驱动的周车场景（混合方案：保留 PreScan GUI 原场景用于关键帧图，批量网格走参数表）；
3. 批量运行第三章、第四章实验，输出日志、指标表（xlsx）和论文用图。

**红线**
- 原工程 `G:\risk\final\MCTS_risk-based-CBF`、`DP_risk-based-CBF`、`dp_risk_map_planning` **一个文件都不改**。所有修改只在 `_exp` 副本里进行。
- 不升级 acados / CasADi / MATLAB / PreScan / CarSim。
- 不启用 PreScan Viewer（`disable_prescan_viewer` 已在初始化中调用）。
- **任何论文数字都必须来自实际日志**。失败、碰撞、不可行一律如实记录，不得删掉不利的运行或补造数据。
- 需要用户在 GUI 里点的步骤（CarSim 附着系数等）若无法自行完成，先列清单请用户操作，不要绕过。

---

## 1. 目录与文件

```
G:\risk\final\
├─ MCTS_risk-based-CBF\            原工程（只读）
├─ MCTS_risk-based-CBF_exp\        工程副本（用户已手动复制；若不存在，见 A1）
│   └─ exp\                       ← 把 patch_ch34\exp 整个复制到这里
└─ experiments\
    ├─ docs\LOCAL_AGENT_指令_第三四章实验.md   本文件
    ├─ docs\第三四五章实验布置与方法推敲.md      实验设计依据与论文写法（执行时参考 §2~§4）
    ├─ patch_ch34\exp\                   代码包（下表）
    ├─ logs\                             每次运行一个 .mat（exp_run_one 自动写入）
    └─ results\                          汇总 xlsx、figs\
```

| 子目录 | 文件 | 作用 |
|---|---|---|
| config | `exp_default_config.m` | 全部参数默认值（时域、权重、风险参数、场景、指标口径） |
| core | `exp_setup.m` `ref_sd2xy.m` `ref_xy2sd.m` `planning_risk_eval.m` `planning_risk_map_patent.m` | 运行时全局量、参考线查表、规划域风险带（专利式 8–12） |
| planner | `long_horizon_planner.m` `mcts_patent_plan.m` `dp_patent_plan.m` | 长时域规划入口（替换 behavior_planner）、专利式 MCTS、DP 基线 |
| predict | `prediction_provider.m` `pred_net_client.m` | 预测入口（替换 vehicletrajectorypredictor）：lstm/cv/oracle，误差注入，25 ms 时间对齐 |
| control | `compute_ctl_risk_params.m` `mpc_reference_patent.m` `exp_apply_controller_mode.m` | 控制域节点风险包络（专利式 23）、MPC 参考打包、控制器配置切换 |
| solver | `cbf_mpc_model_unified.m` `exp_build_solver.m` | 统一 acados 模型（一套求解器覆盖全部对比/消融）与一键重建 |
| scenario | `exp_actor.m` `exp_scenario_lib.m` `scenario_actor_*.m` `scenario_oracle_prediction.m` | 参数化场景、周车状态覆盖、真值预测 |
| model_patch | `exp_patch_model.m` `exp_probe_actor_state.m` `exp_patch_actors.m` | Simulink 程序化修改 |
| run | `exp_init_workspace.m` `exp_prepare_run.m` `exp_run_one.m` `exp_run_batch.m` `exp_make_case.m` `exp_cases_ch3.m` `exp_cases_ch4.m` `exp_manual_init.m` `exp_project_root.m` | 初始化、单次/批量运行、工况表 |
| analysis | `compute_metrics.m` `exp_summarize.m` `exp_plot_run.m` | 指标、汇总表、论文图 |
| tests | `exp_selftest.m` | 离线自检（不需要 Simulink） |

---

## 2. 改动清单（与原代码/中期报告的差异，写论文时要同步）

| # | 项 | 原代码 / 中期报告 | 本次 | 依据 |
|---|---|---|---|---|
| 1 | 长时域窗口/节点 | 3 s，6 层×0.5 s，每边 1 步积分；贝塞尔 60 点 | 3 s@50 ms，61 节点；每边 10 子步积分，每个子步都查风险和碰撞 | 专利实施例 |
| 2 | MCTS 扩展/模拟/回传 | 一次扩展全部子节点；模拟首层随机 | 每次扩展 1 个未访问合法动作；模拟延续当前动作，失效时随机替代；G_d=R_d+γG_{d+1}，增量均值 | 专利式(15)–(17) |
| 3 | 规划域风险带 | 最近离散点；幅值 q(s−S)²；逐帧最大值归一化 | 连续线段投影；a_base+q(s−S)²（a_base=0.10）；σ=max(bs+c, 0.5)；**直接叠加不归一** | 专利式(8)–(12) |
| 4 | MCTS 奖励 | 风险 −2000×(归一风险，每边 1 点)；速度 −40(v−18)²；碰撞圆半径 2 m | 风险 −200×Σ(原始风险，每子步 1 点)；速度 −30(v−v_des)²；碰撞判据为道路坐标椭圆(5 m, 2 m) | 专利式(13)(14)；碰撞圆 2 m 对 5 m 车长过小 |
| 5 | 期望车速 | MCTS 18 m/s，MPC 16 m/s | 统一 v_des = 60 km/h | 论文表 4.1 |
| 6 | 规划器车辆参数 | Lf=1.61、Lr=1.05 与 MPC 互换，轴距 L=1.6 | 与 MPC 模型一致：Lf=1.05，Lr=1.61，L=2.66 | 代码一致性 |
| 7 | MPC 时域 | 50 ms×50 = 2.5 s | **25 ms×50 = 1.25 s** | 专利实施例 |
| 8 | 离散方法 | acados IRK（4 级 3 步），论文写前向 Euler | ERK 1 级 1 步 = 前向 Euler（失败时回退 IRK，并改论文表述） | 论文/专利一致性 |
| 9 | 终端权重 | 代码 diag(1,30,1,1)，论文表 4.1 写 diag(40,1200,40,40) | 按论文 diag(40,1200,40,40)（可用 `terminal_scaled=false` 还原） | 论文一致性 |
| 10 | 控制域风险幅值 | q(s−S)²，S 取 2.5 s 预测；q=5e-4 | a_base+q_ctl(s−S)²，S 取 1.25 s 控制网格；q_ctl=2e-3，a_base=0.05 | 专利式(23)。S 减半时 q×4 保持幅值量级，否则 1.25 s 时域下归一风险基本到不了 0.2 的阈值 |
| 11 | 预测时间对齐 | MPC 直接用 50 ms 预测前 51 点 | 按每个控制节点的绝对时刻线性插值（25 ms 网格，奇数步用缓存预测平移） | 专利式(7) |
| 12 | 椭圆 CBF 基线 | 离散系数 0.4（每 50 ms） | 每步 1−0.6^(Ts/0.05)=0.225，连续时间衰减与原来等效 | 公平比较 |
| 13 | 求解器 | 风险 CBF 与椭圆 CBF 是两套 S-Function | 一套统一模型，nh=6，np=16，按约束下界和 p(13) 在运行时切换 | 对比实验同一求解器设置 |
| 14 | 切入网格 | 设计文档 vlat 0.3/0.8 m/s，Δv 符号含义不清 | vlat 0.5/1.0 m/s；Δv=v_ego−v_cut（>0 为逼近，CI-7 最危险） | 设计文档勘误 |

---

## 3. 阶段 A：副本、代码与离线自检

**A1 副本**：确认 `G:\risk\final\MCTS_risk-based-CBF_exp\automatic_driving_cs.slx` 存在。若不存在，执行
`robocopy "G:\risk\final\MCTS_risk-based-CBF" "G:\risk\final\MCTS_risk-based-CBF_exp" /E /XD Results slprj .tmp_slx .tmp_slx2`
复制后不要在 PreScan GUI 里 Build/Regenerate。

**A2 代码**：把 `G:\risk\final\experiments\patch_ch34\exp` 整个复制为 `G:\risk\final\MCTS_risk-based-CBF_exp\exp`。

**A3 MATLAB**：从 PreScan Process Manager 启动 MATLAB R2021b，然后
```matlab
cd G:\risk\final\MCTS_risk-based-CBF_exp
restoredefaultpath; rehash toolboxcache
acados_env_variables_windows        % 会 genpath 本工程（含 exp\）
which -all mcts_mpc_reference        % 只能出现 _exp 下的路径；出现原工程路径则 rmpath 之
which exp_default_config
```

**A4 离线自检**
```matlab
exp_selftest
```
**验收**：输出 `0 FAIL`；T3 打印的 MCTS 动作序列应为左/右换道或减速，单次用时 < 1.5 s（Python 复现约 0.1 s）。
有 FAIL 时先修代码，把原因和改动写进回报（§10）。常见原因：MATLAB 版本差异（隐式扩展、string 拼接）、索引方向。

---

## 4. 阶段 B：重建 acados 求解器（25 ms × 50）

```matlab
cd G:\risk\final\MCTS_risk-based-CBF_exp
acados_env_variables_windows
exp_build_solver                 % 默认 ERK(前向 Euler) + 终端权重按论文
```
脚本动作：备份 `c_generated_code` → `c_generated_code_bak_50ms`，生成并编译新 S-Function，再做一次单步求解自检。

**验收**
- 打印 `SAMPLINGTIME = 0.025`；`status = 0`（或 2 = 达到最大迭代，SQP-RTI 下也可接受）；`time_tot` < 10 ms。
- `c_generated_code\acados_solver_sfunction_cbf_mpc_model.mexw64` 为新时间戳。
- `acados_solver_sfunction_cbf_mpc_model.c` 中 `parameters` 端口为 `(N+1) * 16`，`lh` 为 300，`lh_0` 为 6。

**不通过时**
- ERK 下发散或 status=4：运行 `exp_build_solver('sim_method','irk')`，并在回报中注明“离散方法为 IRK”（论文第四章 4.1.3 要相应改写）。
- `get_acados_simulink_opts` 不存在或字段名不同：按 `acados_ocp_nlp.json` 中原 `simulink_opts` 的端口集合手工对齐（14 输入、7 输出）。
- 编译器报错：确认 MinGW 与 `ACADOS_INSTALL_DIR` 已设置（原工程能编译，环境变量照抄 `acados_env_variables_windows.m`）。

---

## 5. 阶段 C：Simulink 模型修改与冒烟测试

### 5.1 模型修改
```matlab
exp_patch_model
```
脚本会把 4 个解释型函数替换为新函数（维度 672/244/861/816），把控制链路采样时间改为 0.025，并添加 `lg_*` 日志块。
**核对打印**
- “仍为 0.05 s 的块”里只能剩已注释的块。若有未注释且属于 MPC 链路的块，手动改为 0.025 并记录。
- `ReferenceTrackGenerator1`、`risk based MPC` 的 Commented 应为 `on`。若 `ReferenceTrackGenerator1` 为 `off`：它读取 `decision_result(1:60)`，与新 244 维输出语义不符，应设为注释。

**编译检查**：`set_param('automatic_driving_cs','SimulationCommand','update')`。常见错误：
1. 维度不匹配：逐个核对 `lbh`(1×6→300)、parameters(816)、`MCTS_MPC_Reference` 输入(244+17+833+11+1=1106)。
2. 速率转换错误：在报错的连线上插 Rate Transition（输出 0.025），或 `set_param(mdl,'AutoInsertRateTranBlk','on')`，并记录。
3. 原 `pathtracking_simulink.m` / `init_edrf_mpc.m` **不能再用**（会把 lbh 设为 1×3、Ts=0.05）。手动运行请用 `exp_manual_init`。
4. Viewer 阻塞：`exp_prepare_run` 已调用 `disable_prescan_viewer`。
5. 连续多次 `sim` 后卡死（原 README 提到过“第二次仿真卡死”）：`exp_prepare_run` 每次都会 `clear` 求解器 MEX。仍卡死就重启 MATLAB（从 PreScan 启动）后续跑，`exp_run_batch` 会跳过已有日志。
6. `pind`：`straightway_reference(backup)` 依赖全局 `pind`。先用 `find_system(mdl,'BlockType','DataStoreMemory')` 和 `whos global` 查它的定义方式。若是基础工作区全局 double，就在 `exp_init_workspace.m` 末尾加 `pind = 1;` 复位；若是 Simulink.Signal / DSM，不要动。

### 5.2 冒烟测试 1：GUI 原场景（验证新规划器 + 新 MPC 链路）
```matlab
E = exp_default_config();
E.name = 'SMOKE_GUI_full'; E.stop_time = 33; E.controller = 'full'; E.planner = 'mcts'; E.prediction = 'lstm';
R = exp_run_one(E);  m = compute_metrics(R)
exp_plot_run('SMOKE_GUI_full')
```
**验收**：`R.error` 为空；`R.sig` 含 `lg_xtraj lg_cpu lg_status lg_traj_params lg_decision_result lg_surround_vehicle_info lg_collision`；`m.infeasible_ratio < 0.05`；`m.mpc_ms_max < 25`；`m.plan_ms_max < 500`。轨迹图上自车应有合理的避让与恢复。
同时记录：
- 当前 PreScan 原场景是“拥挤通行”还是“前车切入”，第三章 DEMO-GUI 关键帧要用。
- `lg_vehicle_status` 第 4 维的单位（与 `lg_xtraj(:,4)` 比较，应为 m/s）。
- 自车初始车速。

若跑得明显比中期结果差（频繁蛇行、碰撞），先跑对照 `E.controller='tracking'`，判断问题出在规划器还是控制器，再在回报里说明。**不要私自调权重。**

### 5.3 周车状态探测与覆盖
```matlab
layout = exp_probe_actor_state(3)      % 3 s 原场景；打印 Path 输出各分量与 SELF 传感器的匹配表
```
- **人工确认**打印出的 `x / y / yaw(单位) / vx / vy` 索引。若匹配表不清楚（例如周车在探测窗口内静止），延长到 6 s 重跑，或在 PreScan 文档中查 STATE 定义。确认后如需修改：`S=load('exp\config\actor_state_layout.mat'); S.layout.vy=...; save(...,'-struct','S')`。
- 若打印 “Path 输出为总线”：Mux 方案不可用。改为在 `Path` 后加 Bus Selector 取出全部元素 → Mux → `EXP_ScenarioState` → Bus Creator(按原总线对象) → `STATE_*_rc`。在 `exp_patch_actors` 中实现并记录。

```matlab
exp_patch_actors                        % 3 辆周车插入 EXP_ScenarioState 覆盖块
```
**此后不要在 PreScan GUI 里 Build/Regenerate**，否则覆盖块可能丢失（丢失就重新运行 `exp_patch_actors`）。

### 5.4 冒烟测试 2：参数表场景
```matlab
C4 = exp_cases_ch4();
R = exp_run_one(C4(1));                 % CH4_CI-1_full_run1
m = compute_metrics(R)
exp_plot_run(C4(1).name)
```
**验收**
1. `R.log.actor_trigger(1)` ≈ 4 s；在触发时刻用 `lg_surround_vehicle_info` 计算的纵向中心距 ≈ 35 m。
2. PreScan 实测周车位置（`lg_surround_vehicle_info` 的 x、y）与场景解析值一致：误差 < 0.1 m。检查方法：用 `scenario_actor_dyn` 离线重放，或比较切入前段（匀速）的 x(t)。
3. `perception` 块的航向换算：`lg_surround_vehicle_info(:,4)` 在直线匀速段应为常数。若出现 ±90° 偏差，在 `scenario_actor_state` 中修正 `yaw_scale` 或符号。
4. 自车有可见的避让或减速，无碰撞；`m.h_min` 有限。
5. 停放车（周车 2、3）位于路外，不出现在 PreScan 碰撞检测中。

再跑 `CH4_CI-7_full_run1` 与 `CH4_CI-7_ellipse_run1` 两个最危险工况，确认椭圆基线和本文方法都能正常求解。

---

## 6. 阶段 D：需要 GUI 操作的项（附着系数 μ）

μ 组工况（名称含 `_mu0.5` / `_mu0.3`）只登记标签，实际附着系数必须在 CarSim 中修改：
1. 打开 CarSim 2020 → 工程数据库（`AD_system\Carsim_cpar\automaticdriving.cpar` 已导入）→ 本工程使用的 Run → 道路（Road / 3D Road）→ 路面摩擦（Friction / Mu）设为常数 0.5，`Send to Simulink`（更新 `simfile.sim` 所指的 parsfile）。
2. 运行 `exp_run_batch(exp_cases_ch4(),'tier',2,'filter','mu0.5')`。
3. 改为 0.3，运行 `'filter','mu0.3'`。
4. **改回 0.85**（或原值），再用一次 `CH4_CI-1_full` 冒烟测试确认已恢复。
若无法操作 CarSim GUI，把以上 4 步作为“用户操作清单”交给用户，μ 组暂缓，其余照常推进。
附：自车初始车速若需改变（第三章可选），同样只能在 CarSim 中改，当前工况表**不改**初始车速。

---

## 7. 阶段 E：批量运行

```matlab
C3 = exp_cases_ch3();  C4 = exp_cases_ch4();
exp_run_batch(C4, 'tier', 1, 'dry', true)      % 先列清单
exp_run_batch(C4, 'tier', 1)                   % 第四章主对比：10 工况 × 3 方法 × 3 次 = 90
exp_run_batch(C3, 'tier', 1)                   % 第三章主对比：10 场景 × 3 方法 × 3 次 = 90
exp_run_batch(C4, 'tier', 2, 'filter', '_iid') % 误差注入（差异化关键实验）
exp_run_batch(C4, 'tier', 2, 'filter', '_drift')
exp_run_batch(C4, 'tier', 2, 'filter', '_delay')
exp_run_batch(C4, 'tier', 2, 'filter', '_hold')
exp_run_batch(C3, 'tier', 2)                   % 第三章消融 36
exp_run_batch(C4, 'tier', 2, 'filter', '_risk_cost_only')
exp_run_batch(C4, 'tier', 2, 'filter', '_cbf_only')
% μ 组见 §6
exp_run_batch(C4, 'tier', 3)                   % γ×阈值敏感性 36（时间不够可只跑 run1）
exp_run_batch(C3, 'tier', 3)                   % GUI 演示 2（plot=true，用于关键帧）
```
- 规模：tier1 约 180 次，tier2 约 280 次，tier3 约 38 次。完成第一批 10 次后，按 `batch_log.csv` 的平均墙钟时间估算总时长并报告。若总时长超过 24 h，按优先级裁剪：误差注入重复 3→2 次，敏感性只跑 run1。
- 可中断：重启 MATLAB 后执行同一命令即可续跑（已有日志自动跳过）。
- 每批结束检查 `batch_log.csv` 最后一列（1 = 出错）。出错的运行先看 `R.error`。若属于偶发卡死，删除该 .mat 重跑；若属于系统性问题，停批并回报。
- **碰撞、不可行不算出错**，是有效结果，照常保留。

---

## 8. 阶段 F：指标、表格与图

### 8.1 指标口径（`compute_metrics.m`）
| 类 | 字段 | 定义 |
|---|---|---|
| 安全 | `collision` | PreScan 碰撞检测 ∨ 离线有向矩形重叠 ∨ 仿真提前停止 |
| | `min_gap_m` | 自车与周车有向矩形最小距离（不含停放车） |
| | `min_ttc_s` / `tet_s` | 同车道（横向重叠+0.3 m）前车 TTC 最小值（上限 10 s）/ TTC<2 s 的累计时长 |
| | `h_min` `h_neg_s` `cbf_res_min` | 控制域屏障裕度 h=R_thr−R_norm 的最小值、h<0 的时长、节点 0 处 CBF 条件残差最小值 |
| | `risk_exposure` / `plan_risk_exposure` | 控制域归一风险对时间积分 / 自车位置的规划域风险对时间积分 |
| | `offroad` | 车身越出 ±5.25 m |
| 效率 | `dx_m` `v_end_kmh` `v_mean_kmh` `t_goal_s` | 同一终止时刻的纵向前进距离、末端/平均车速、前进 250 m 用时 |
| 行为 | `lane_changes` `plan_switches` | 换道次数、首动作切换次数 |
| 舒适 | `delta_max_deg` `ax_max` `ay_max` `jerk_rms` | 前轮转角峰值、a_x=v̇x−vy·r 峰值、a_y 峰值、纵向加加速度 RMS |
| 计算 | `mpc_ms_mean/max/p95` `sqp_mean` `infeasible_ratio` `plan_ms_mean/max` | acados 求解耗时、迭代、非零状态比例、长时域规划耗时 |
| 汇总 | `success` | 无碰撞 ∧ 未越界 ∧ 不可行比例 < 5% |

### 8.2 汇总
```matlab
exp_summarize('CH4_CI-*', 'G:\risk\final\experiments\results\CH4_summary.xlsx');
exp_summarize('CH3_S*',   'G:\risk\final\experiments\results\CH3_summary.xlsx');
```
`stats` 表每组含 `*_mean`、`*_std`、`*_pm`（“均值±标准差”字符串）和 `success_rate`。

### 8.3 论文表（从 `stats` 中筛选生成，另存 `results\CH3_tables.xlsx`、`CH4_tables.xlsx`，每张表一个 sheet）
| 表 | 行 | 列 |
|---|---|---|
| 表3-a 场景参数 | S1–S4 各参数组 | 周车初始位置/车速/机动（从 `exp_scenario_lib` 抄） |
| 表3-b 规划参数 | — | 专利时域、MCTS 迭代/γ/c、奖励权重、风险带参数 |
| 表3-c 主对比 | 10 场景 × {MCTS, DP, MCTSnoRisk} | success_rate、min_gap、min_ttc、plan_risk_exposure、v_mean 或 t_goal、lane_changes、plan_ms_mean/max |
| 表3-d 消融 | S1-dense、S4-ttc3 × {MCTS, noComf, linear, normMax, it50/100/300} | 同上 + delta_max、jerk_rms |
| 表4-a 切入工况 | CI-1..10 | d0、Δv、vlat、名义 TTC = d0/Δv |
| 表4-b 控制器参数 | — | 25 ms×50、权重、风险参数（q_ctl、a_base）、阈值、衰减率 |
| 表4-c 主对比 | CI-1..10 × {full, ellipse, tracking} | success_rate、min_gap、min_ttc、h_min、dx、v_end、delta_max、ax_max、jerk_rms |
| 表4-d 消融 | CI-1..10 × {full, risk_cost_only, cbf_only} | 同上（可只列均值） |
| 表4-e 误差注入 | CI-1/7/9 × 9 档 × {full, ellipse} | success_rate、min_gap、h_min，以及相对无噪声 full 的变化量 |
| 表4-f 附着系数 | CI-1/7 × μ{0.85,0.5,0.3} × {full, ellipse} | success、min_gap、ay_max、delta_max |
| 表4-g 计算耗时 | 方法 | mpc_ms_mean/p95/max、sqp_mean、infeasible_ratio（说明 25 ms 周期的实时余量） |

### 8.4 论文图（`exp_plot_run`，输出到 `results\figs\`）
- 第三章：`CH3_DEMO-GUI_MCTS_run1` 与 `_DP_run1` 的 (a)(b)，并取 3 个时刻画 (d) 风险地图快照；`CH3_S1-dense_MCTS_run1`、`CH3_S3-rear20_MCTS_run1`、`CH3_S4-ttc3_MCTS_run1` 各一组 (a)(b)(d)。另写一个小脚本画“迭代次数–规划耗时–累计风险”折线（数据来自表3-d）。
- 第四章：`CH4_CI-7_{full,ellipse,tracking}_run1` 叠加对比的 (a)(b)(c)（可在 `exp_plot_run` 基础上写三方法叠加版）；误差注入画 “噪声档位 – min_gap / success_rate” 折线（full 与 ellipse 两条）；γ×阈值画热力图（success_rate 或 min_gap）。

---

## 9. 第五章接口（本轮不实施，只做确认）
`prediction_provider` 已预留 `EXP.prediction='net'` → `pred_net_client(vin,t)`：需要返回 61×3 的 PX、PY，节点 j 对应 t+0.05j。第二章网络为 5 Hz、15 点历史、25 点输出，需要自行缓存历史并插值到 50 ms。UDP-HIL/ORT 的实现按 `补充实验与联合实验设计与步骤.md` §1.2 另行进行。本轮只需确认接口位置不与其它改动冲突。

---

## 10. 回报格式（每个阶段结束都发一次）
1. 阶段与验收项：逐条 ✔/✘。
2. 对代码包的修改：文件、行、原因。改过的文件同步复制回 `G:\risk\final\experiments\patch_ch34\exp\`，保持两处一致。
3. 运行统计：完成数、出错数、平均墙钟时间、预计剩余时间。
4. 异常现象：附图路径（例如某方法在某工况系统性碰撞、求解器不可行比例高）。
5. 需要用户决定的事项：只列问题，不擅自改实验设计和权重。

---

## 11. 故障排查速查
| 现象 | 处理 |
|---|---|
| `Undefined function prediction_provider` | 路径未包含 `_exp\exp`：重新运行 `acados_env_variables_windows` |
| S-Function 端口宽度不符 | 求解器没重建或用了旧 mex：`clear mex`，确认 `which acados_solver_sfunction_cbf_mpc_model` 指向 `_exp\c_generated_code` |
| 规划耗时 > 0.5 s | 先看 `R.log.plan_cpu`；可把 `EXP.mcts.iterations` 降到 100 作为全局设定，但须报告并统一所有工况 |
| status 非零比例高 | 先对比 `tracking` 模式是否也高（模型/参考问题），再对比 `full`（风险约束问题）；回报而不是调参 |
| 周车在 PreScan 中“瞬移”或不动 | `param_driven` 未生效、`actor_layout` 索引错，或 `exp_patch_actors` 被 PreScan 覆盖 |
| 每次第二次 sim 卡住 | 重启 MATLAB 续跑；若可复现，改为每次运行前 `bdclose all` 再 `load_system` |
| `lg_collision` 不存在 | 根层 Bus Selector 名称不同：手动给 CollisionDetection 输出加 To Workspace（变量名 `lg_collision`） |
