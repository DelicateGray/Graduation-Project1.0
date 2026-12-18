# 场景库 v2 实施方案（高速 + 匝道为主）

> 日期：2026-12-02
> 适用：第三章（风险场 + DP/MCTS）、第四章（CBF-MPC）、第五章（联合实验）
> 状态：**方案定稿，尚未修改任何代码**；本文档是给实施智能体/用户的操作依据。
> 已锁定决策（用户 2026-12-02 确认）：
> 1. 范围 **A：高速 + 匝道为主**；交叉口/环岛只做附录小样本或未来工作。
> 2. CBF-MPC 障碍车数 **3 → 5**（重建 acados 求解器）。
> 3. 外部基线只做 **IDM+MOBIL、Frenet 采样规划**；两篇学位论文的方法只做文献对照，不复现。
> 4. 可申请 **highD / exiD / rounD / inD** 自然驾驶数据。

---

## 0. 一句话目标

把“直道 + 3 车 + 手调切入参数”的现有场景，升级为**有出处、有行为多样性、可支撑对比**的场景库：高速 6 类模板 + 匝道 2 类模板，参数尽量来自 highD/exiD 分位数，车辆数扩到 5，并用 IDM+MOBIL 与 Frenet 规划做外部基线。

---

## 1. 场景出处体系（回答“必须有出处”）

每个场景在论文表格里占三列，不允许只写“参考某论文”：

| 列 | 内容 | 示例 |
|---|---|---|
| 模板出处 | 场景结构从哪来 | 前车切入模板取自 highD；匝道汇入取自 exiD |
| 参数出处 | 数值范围从哪来 | Δv、TTC、vlat 取 highD 分位数；TTC 阈值参考 UN R157 的 2 s |
| 本文改动 | 相对出处改了什么 | 离散为 10 组工况；补充双侧切入变体；自车初速统一 60 km/h |

参数优先级：**自然驾驶数据分位数 > 标准/法规阈值 > 同类论文参数 > 工程假设**。拿不到数据时引用文献值并标注“文献值，未复算”。

### 1.1 主要出处清单

- highD（高速自然驾驶，切入/换道/跟驰）：[官网](https://www.highd-dataset.com/)、[ITSC 2018](https://dl.acm.org/doi/abs/10.1109/ITSC.2018.8569552)
- NGSIM（高速换道/跟驰）：[FHWA](https://ops.fhwa.dot.gov/trafficanalysistools/ngsim.htm)、[数据说明](https://data.transportation.gov/stories/s/Next-Generation-Simulation-NGSIM-Open-Data/i5zb-xe34)
- exiD（匝道汇入/驶出）：[官网](https://www.exid-dataset.com/)、[IV 2022](https://dl.acm.org/doi/abs/10.1109/IV51971.2022.9827305)
- INTERACTION（合流/环岛/交叉口，备用）：[arXiv:1910.03088](https://arxiv.org/abs/1910.03088)
- rounD（环岛，附录用）：[ITSC 2020](https://ieeexplore.ieee.org/abstract/document/9294728)
- inD（交叉口，附录用）：[arXiv:1911.07602](https://arxiv.org/abs/1911.07602)
- ISO 34502 场景安全评估框架：[预览](https://www.nen.nl/norm/pdf/preview/document/303466/)
- UN R157 ALKS（切入 TTC 阈值）：[UNECE 文本](https://unece.org/sites/default/files/2023-12/R157a1e_0.docx)
- 功能/逻辑/具体场景分层：[IEEE](https://ieeexplore.ieee.org/document/10915653)
- 多车切入对抗生成（highD 提取 1647 个切入的先例）：[IET ITS](https://ietresearch.onlinelibrary.wiley.com/doi/pdfdirect/10.1049/itr2.70239)
- 匝道汇入场景识别（ExiD + 高精地图，同济 2025）：[维普](https://m.qikan.cqvip.com/Article/ArticleDetail?id=7202004451)
- 两篇评审论文（场景模板 + 对比参考）：
  - [交互场景下的自动驾驶轨迹预测与轨迹规划研究](学位论文评审/交互场景下的自动驾驶轨迹预测与轨迹规划研究.pdf)（2025）：超车换道、匝道汇入；他车三种行为（匀速/减速/换道）；分支 MPC；鲁棒 MPC 基线。
  - [交互场景下自动驾驶轨迹预测和安全强化学习轨迹规划研究](学位论文评审/交互场景下自动驾驶轨迹预测和安全强化学习轨迹规划研究.pdf)（2026）：CARLA；无信号交叉口、匝道汇入、环岛；PPO/TRPO-Lag/TD3-Lag/EPO/APPO 基线。

---

## 2. 数据提取（highD / exiD）

### 2.1 highD：高速模板参数

从 60 个 recording 中提取：

| 事件 | 提取准则（建议） | 输出参数 |
|---|---|---|
| 前车切入 | 目标车跨越车道线；切入后 3 s 内与自车纵向重叠 | Δv、TTC_at_cutin、vlat、gap_at_cutin、THW、切入持续时间 |
| 前车切出 | 前车跨越车道线离开自车道；切出后暴露的 gap | gap_after、相对速度、后车减速度 |
| 前车急刹 | 前车减速度 < −3 m/s² 且持续 > 0.5 s | 峰值减速度、jerk、初始 THW、最小 TTC |
| 相邻车道快车 | 目标车道后车速度高于自车 10–20 km/h 且 gap < 40 m | Δv、gap、TTC |
| 拥挤跟驰 | 3 车以上同车道、THW < 1.5 s | 密度、速度波动、最小 gap |

输出：`scenario_params.json`（每个参数的 p10/p50/p90 + 样本数 + 出处文件/行号），并生成论文表 3.x“参数范围与来源”。

### 2.2 exiD：匝道汇入参数

从 entries/exits 的 recording 中提取：

- 匝道车跨越汇入线时刻；
- 汇入时与主路前车/后车的 gap、TTC；
- 主路车速度、匝道车速度、相对速度；
- 主路车行为分类：**匀速（|a|<0.5） / 加速阻挡（a>0.5） / 减速让行（a<−0.5）**（阈值可按数据分布调整）；
- 汇入持续时间、汇入后 3 s 内是否换道。

输出：`merge_params.json` + 行为比例（例如匀速 60% / 让行 25% / 阻挡 15%，以数据为准）。

### 2.3 rounD / inD（附录用）

只提取“入口 gap、环内速度、交叉口冲突 TTC”三类分位数，用于附录场景或未来工作，不进入主实验矩阵。

### 2.4 数据拿不到时的回退

- 用文献值（highD/exiD 论文中的统计表、IET ITS 切入论文、同济 2025 汇入论文）；
- 在表格中标注“文献值”，不写“本文统计”。

---

## 3. 场景矩阵（主实验）

命名：`CH<章>-<家族>-<模板>-<序号>`；现有 CI-1~10 保留，新增场景另起编号。

### 3.1 第三章（长时域规划，oracle 预测，无 CBF）

| ID | 模板 | 车数 | 关键参数（待数据分位数替换） | 行为 | 次数 |
|---|---|---|---|---|---|
| CH3-F1-CI-01~04 | 前车切入 | 3 | Δv 10/20/30 km/h；TTC 1.5/2/3 s | 匀速切入 | 4 |
| CH3-F1-CO-01~02 | 前车切出 | 3 | gap 5/10 m | 切出后急刹 | 2 |
| CH3-F1-LC-01~03 | 相邻车道快车+换道 | 3 | 后车 Δv +10/+20；gap 15/30 m | 让行/不让 | 3 |
| CH3-F1-DN-01~03 | 拥挤跟驰 | 4–5 | 密度中/高；THW 0.8/1.2/1.8 s | 车队 | 3 |
| CH3-F1-BS-01~02 | 双侧切入 | 4 | 两侧 TTC 1.5/2.5 s | 同时/错时 | 2 |
| CH3-F1-CH-01~02 | 切入链 | 4 | 2–3 车连锁 | 连锁切入 | 2 |
| CH3-F2-MG-01~04 | 匝道汇入 | 3–5 | 主路 60/80 km/h；gap 10/20/30 m | 匀速/加速阻挡/减速让行 | 4 |
| 合计 | | | | | **20** |

每场景 DP / MCTS 两种规划器 × 3 seeds → 120 次运行（bicycle 约 10 s/次，约 20 min）。

### 3.2 第四章（CBF-MPC，cut-in 网格 + 新增）

| ID | 模板 | 车数 | 参数 | 方法 | 次数 |
|---|---|---|---|---|---|
| CH4-CI-01~10 | 前车切入（现有） | 3 | d0/dv/vlat 网格 | full/ellipse/tracking/risk_cost_only/cbf_only | 150 |
| CH4-BR-01~03 | 前车急刹 | 3 | 减速度 3/5/8 m/s²；THW 1.0/1.5 | full/cbf_only/tracking | 27 |
| CH4-BS-01~02 | 双侧切入 | 4–5 | TTC 1.5/2.5 s | full/cbf_only | 12 |
| CH4-MG-01~03 | 匝道汇入 | 4–5 | 主路 60/80；行为 3 类 | full/cbf_only/tracking | 27 |
| 合计 | | | | | **约 216** |

### 3.3 第五章（联合，LSTM 占位 → 第二章网络）

| ID | 模板 | 车数 | 方法 | 次数 |
|---|---|---|---|---|
| CH5-F1-CI/CO/LC/DN/BS/CH | 6 类高速模板 | 3–5 | joint / ch3only / ch4only / joint_cbf | 6×4×3=72 |
| CH5-F2-MG | 匝道汇入 | 4–5 | 同上 | 4×3=12 |
| 合计 | | | | **84** |

> 若时间紧，优先保留 CI、BR、MG、BS 四类；CO/LC/CH 可减为各 1 组。

---

## 4. 代码改造清单（实施时按此顺序）

### 4.1 N_obs 3 → 5（关键路径）

| 文件 | 改动 |
|---|---|
| `patch_ch34/exp/solver/cbf_mpc_model_unified.m` | `N_obs=5`；`parameter_dimension=4*N_obs+4=24`；`constraint.expr` 长度 `3+N_obs=8`；`idx_soft=3:7` |
| `patch_ch34/exp/solver/exp_build_solver.m` | `N_obs=5`；`p0` 长度 24；`Jsh` 8×5（cbf_risk + 5 个椭圆）；`zl/zu/Zl/Zu` 维度同步 |
| `MCTS_risk-based-CBF_exp/c_generated_code` | 重建求解器（不要动原始工程） |
| `cpp_port/src/mpc_controller.cpp` | `np=24`；`np_obs=5`；`lh_/uh_` 长度 8；`p_all` 索引改为 24×51；`CBF_MPC_MODEL_NP/NH` 用生成头文件常量 |
| `cpp_port/src/long_horizon_planner.cpp/.hpp` | `nv_use_=5`；风险/碰撞循环 |
| `cpp_port/src/predictor.cpp/.hpp` | `nv_use_=5`；历史缓冲数组 5 |
| `cpp_port/sim/scenarios/scenario_engine.cpp/.hpp` | actors 上限 5；缺省车放 `far` |
| `cpp_port/sim/analysis/metrics.cpp` | 周车循环 5；CSV 列扩展 |
| `cpp_port/tests/test_port_parity.cpp` | 维度/数量断言更新；新增 5 车回归 |

验收：`ctest` 全过；单次 MPC 求解 < 25 ms；CI-7 结果与 3 车版本在相同 3 车场景下一致（第 4/5 车放远处时）。

### 4.2 高速新模板

- `scenario_engine` 增加 `make_scenario_cutout`、`make_scenario_braking`、`make_scenario_fast_rear`、`make_scenario_dense`、`make_scenario_both_side`、`make_scenario_chain`；
- 行为模型：匀速 / 减速 / 加速 / 换道（沿用现有 `LcSpec`，扩展 `SpeedEvent`）；
- 参数从 `scenario_params.json` 读取，支持按场景 ID 覆写。

### 4.3 匝道汇入

- `make_scenario_merge`：主路直道（y=0/±3.5）+ 匝道斜线/曲线；自车从匝道起点出发；
- 参考线：自车路线 = 匝道中心线 → 汇入段 → 主路中心线，用 `ReferenceLine` 折线；周车各自直道；
- 道路边界：汇入前 ±1.75 m、汇入后 ±5.25 m；MPC 的 `y` 约束需要**分段或放宽**（先按 ±5.25 放宽，靠参考线保持车道；若越界，再加分段约束）；
- 指标：汇入成功率、汇入时刻 TTC、汇入时间、最小 gap、是否迫使主路车减速。

### 4.4 基线

| 基线 | 实现 | 接入方式 |
|---|---|---|
| IDM + MOBIL | 新文件 `sim/baselines/idm_mobil.cpp` | 作为“周车行为模型”或“自车控制”两种用法；用于交通流真实性 |
| Frenet 采样规划（Werling） | 新文件 `src/frenet_planner.cpp` | 输出轨迹参考，接现有 MPC；与 MCTS/DP 同场景对比 |
| 内部基线 | DP、MCTS(-risk)、tracking、CBF-only、ellipse、risk-cost-only | 已有 |

公平性：同场景、同车模、同预测输入、同时域/限值/求解器设置；5 seeds；Wilcoxon 配对检验；报告 mean±std。

---

## 5. 实验与统计

### 5.1 指标

- 安全：碰撞（OBB）、最小 gap、最小 TTC、h_min、越界；
- 效率：完成距离/时间、平均速度、汇入成功率、汇入时间；
- 舒适：max|ax|、max|ay|、RMS jerk；
- 计算：plan_ms、mpc_ms、求解失败率；
- 覆盖率：场景数、参数范围、行为类别数。

### 5.2 论文表格

1. 表：场景库与出处（模板/参数/改动）；
2. 表：参数范围与数据分位数；
3. 表：覆盖率矩阵（家族 × 行为 × 密度）；
4. 表：Ch3 DP vs MCTS（分场景）；
5. 表：Ch4 主对比/μ/消融；
6. 表：Ch5 联合 vs 单模块 vs 基线；
7. 表：外部基线（IDM/Frenet）对比；
8. 表：文献方法 reported 对照（注明平台差异）。

---

## 6. 时间表（按 12/20、1/15、2/15 倒排）

| 周 | 日期 | 任务 | 里程碑 |
|---|---|---|---|
| W1 | 12/02–12/08 | 数据下载/提取；出处表；N_obs 重建启动 | `scenario_params.json` + 出处文档 |
| W2 | 12/09–12/15 | N_obs=5 完成 + 回归；cut-out/急刹/快车 | 5 车求解器通过 |
| W3 | 12/16–12/22 | 密集/双侧/切入链；Ch4 网格重跑 | Ch4 新场景跑通 |
| W4 | 12/23–12/29 | 匝道几何 + 参考线 + 三种行为 | 汇入单场景跑通 |
| W5 | 12/30–01/05 | IDM+MOBIL、Frenet 基线 | 基线可跑 |
| W6 | 01/06–01/12 | Ch3/Ch4 批量 + 统计 | 表 3/4 初稿 |
| W7 | 01/13–01/19 | Ch5 批量 + 延迟表 | 表 5 初稿 |
| W8 | 01/20–01/31 | 汇总/图/附录（交叉口/环岛可选） | 实验章节材料 |
| W9–W10 | 02/01–02/15 | 论文写作/返修 | 定稿 |

**关键路径**：N_obs 重建（W1–W2）→ 匝道几何（W4）→ 基线（W5）。任一 slip，优先砍 CO/LC/CH 场景，不砍 CI/BR/MG。

---

## 7. 风险与回退

| 风险 | 影响 | 回退 |
|---|---|---|
| N_obs=5 求解器不稳定/变慢 | 关键路径 | 退到 4；或 CBF 仍 3 车、多车只进风险场（论文注明限制） |
| 匝道参考线/MPC 边界处理复杂 | 汇入场景延期 | 先做“主路直道 + 匝道斜线”简化几何；或用自行车后端，CarSim 只跑代表场景 |
| 数据申请/解析延期 | 参数出处不足 | 用文献分位数并标注；不伪造“本文统计” |
| 外部基线不公平 | 评审质疑 | 只保留 IDM/Frenet 同平台对比；文献方法放 reported 表 |
| 交叉口/环岛工作量 | 挤压主实验 | 按决策 A，只做附录小样本或未来工作 |

---

## 8. 交付物

1. `experiments/scenarios/scenario_library_v2.xlsx`：场景清单 + 出处 + 参数 + 状态；
2. `experiments/scenarios/scenario_params.json`：数据分位数与来源；
3. `experiments/docs/SCENARIO_PROVENANCE.md`：每个场景的模板/参数/改动说明；
4. 代码：N_obs=5、新场景、IDM/Frenet、指标扩展；
5. 实验：Ch3/Ch4/Ch5 结果 CSV + 统计表；
6. 论文：场景出处表、覆盖率矩阵、主对比表、基线表。

---

## 9. 明确不做

- 不复现分支 MPC（论文 1）与 PPO-Lagrangian（论文 2）；
- 不加入行人/自行车（VRU）；
- 不在主实验中做交叉口/环岛闭环（附录/未来工作）；
- 不改 PreScan/CarSim 原始工程与 `c_generated_code`（除非重建到 `_exp` 副本）；
- 不为“场景更多”而无限扩参数网格。
