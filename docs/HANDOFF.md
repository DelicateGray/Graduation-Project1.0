# HANDOFF — 补充实验与联合实验执行交接文档

> **[当前项目交接与毕业论文进度（2026-12-16）](HANDOFF_PROJECT_THESIS_P2_20261216.md)**。下文保留 11 月的原始计划。当前工程、控制器版本和实验结论请先看新版交接。

> 用途：交给下一个智能体（无本对话上下文）直接接手执行。
> 交接人：用户（吴一帆，控制工程硕士生）｜交接日期：2026-11-26
> 语言约定：全程中文汇报；代码注释用中文；技术术语可保留英文。
> 本文件记录该阶段的计划，细节按需引用工作区内的三份设计文档。

---

## 0. 你的任务（一句话）

协助完成自动驾驶硕士课题的**补充实验（第三章规划、第四章 CBF-MPC）与第五章联合实验**的可执行落地：编写场景批量生成脚本、预测网络进闭环代码（UDP-HIL）、实验运行辅助脚本与指标统计脚本、实验记录表与论文表格模板，并按里程碑交付。**不重新做环境调研、不推翻已定决策。**

## 1. 项目背景（必读）

- 课题：**动态交互场景下自动驾驶车辆安全运动规划**。三模块：Ch2 自监督轻量化轨迹预测 → Ch3 预测轨迹风险场 + DP/MCTS 长时域规划 → Ch4 风险感知 CBF-MPC 短时域控制；Ch5 为三模块联合闭环实验。
- 现状：Ch3/Ch4 各只有 1 个 PreScan 单次演示场景；Ch5 未开展；仿真闭环里周车预测目前是 **LSTM 占位**，需换成 Ch2 训练好的网络（PyTorch→ONNX→TensorRT，已部署 Jetson AGX Orin，推理 0.56ms）。
- 目标：按知网同类学位论文惯例补足实验体量（多场景×参数网格×基线×消融+3–5 次重复统计），支撑盲审答辩。

## 2. 已定决策与红线（不要重新讨论，除非用户明确要求）

1. **环境不迁移**：继续 PreScan 2206 + MATLAB/Simulink R2021b + CarSim 2020 + CasADi 3.5.5(MATLAB) + acados 0.3.1。禁止推动全量迁移 CARLA/Python（成本 20+ 人周，已否决）。
2. **场景自动化路线**：MATLAB `drivingScenario` 程序化批量生成 → 导出 OpenSCENARIO/OpenDRIVE → 导入 PreScan；兜底为 PreScan API / 手写 OSC 模板。先做 1 个最小切入场景端到端验证，通过前不批量。
3. **预测网络进闭环**：首选 S2（Simulink UDP ↔ Jetson 硬件在环，复用 TRT 引擎）；备选 S1（onnxruntime-gpu + C MEX S-Function）。**禁止**走 importONNXNetwork（R2021b 无 selfAttentionLayer，Transformer 转换必失败）；TensorRT 引擎跨架构不可移植，工作站侧须用 ORT 或重建引擎。
4. **论文表述红线**：禁用"首次提出驾驶风险场/预测轨迹风险场"类说法；必须引用并差异化于唐小林组（杨凯博士论文、T-IV 2022 Prediction-Uncertainty-Aware Decision-Making、汽车工程 2023《考虑预测风险的自动驾驶车辆运动规划方法》、机械工程学报 2026《融合交互预测信息的自动驾驶安全规划方法研究》）；差异化关键实验 = 预测误差注入。
5. **文件安全**：不修改、不删除 `MCTS_risk-based-CBF` 等三个项目目录内既有文件，必须改的先备份（复制为 `*.bak_YYYYMMDD`）；`c_generated_code`（acados 生成代码）除非用户要求重建，一律不碰。
6. 新产出统一放 **`G:\risk\final\experiments\`** 下（按子目录组织，见 §7）。

## 3. 环境与资源

| 项 | 内容 |
|---|---|
| 算法代码（活跃） | `G:\risk\final\MCTS_risk-based-CBF\`（README 有启动步骤） |
| 入口脚本 | 该目录下 `acados_env_variables_windows.m` → `pathtracking_simulink.m` → 打开 `automatic_driving_cs.slx` 运行；再次仿真前运行 `clearglobalenv.m`；`disable_prescan_viewer.m` 解决 Viewer 阻塞 |
| 求解器 | acados S-Function 在 `c_generated_code\`；CasADi 在 `AD_system\CasADi\`；CarSim 配置 `AD_system\Carsim_cpar\automaticdriving.cpar` |
| 训练/部署 | 预测网络 PyTorch 训练（RTX 4090）→ ONNX → TensorRT（Jetson AGX Orin，TZTEK GEACX1） |
| 上游设计文档 | `G:\risk\final\补充实验与联合实验设计与步骤.md`（总方案，本交接的执行依据）；`仿真环境调研与迁移建议报告.md`；`同方向学位论文汇总清单.md`（范文） |
| 中期报告全文提取 | `G:\risk\final\_context_extract\midterm_report_docx.txt`（参数与现有指标口径都在里面） |
| 用户论文/PPT | 根目录 docx/pptx/pdf（《11.9可定稿…docx》为专利版方法描述） |

**分工约定**：智能体负责写代码/脚本/文档/表格模板、参数核对、代码审查；**用户负责**PreScan/Simulink GUI 操作、CarSim 配置、Jetson 部署、实际点击运行。任何需要用户动手的步骤，输出一份明确的"用户操作清单"。

## 4. 关键参数速查（以 MCTS 项目当前代码为准；文档不一致处先与用户确认）

- Ch3（长时域）：DP 40 层×3 横向候选(−3.5/0/+3.5 m)、4s@100ms；五次多项式平滑 2.1s；纵向参考 16 m/s。⚠️ 中期报告正文写"第 15 层为近场目标(1.5s)"而表格写"第 25 层"，两处不一致，执行前向用户确认代码实际值。MCTS 版（专利）：3s@50ms、61 节点、语义动作 6 类、驾驶员模型比例增益 0.4 s⁻¹、Bézier 7 控制点。
- Ch4（短时域）：50 步×50ms=2.5s；11 维增广状态（位置/航向/纵横向速度/横摆角速度/前轮转角/四轮转矩）；控制=5 维变化率；风险阈值 0.20、屏障衰减率 0.25 s⁻¹；Q=diag(40,1200,40,40,0,…,0)、R=diag(2500,50,50,50,50)；风险权重 100、松弛权重 10⁶/10³；纵向尺度倍率 5.0、横向 1.2；q=5e-4、b=0.05、c=0.5m、下限 1.5m；道路边界 ±6m、侧偏角 ±0.12rad；期望车速 60 km/h。⚠️ 专利版写控制周期 25ms，中期报告写 50ms，以代码为准。
- Ch2：highD 3s 历史→5s 未来@5Hz（15→25 点）、NGSIM@10Hz（30→50 点）；6 维特征（位置/速度/加速度）；RTR 掩码 7 点、STR 掩码 9 点；编码维 256；Jetson 推理 0.56ms。
- 已有指标（Ch4 沿用）：末端纵向位置、末端速度、最大绝对前轮转角、最大绝对纵向加速度、RMS 加加速度。

## 5. 任务清单（按里程碑；每项含验收标准）

> 详细场景数值与表格结构见 `补充实验与联合实验设计与步骤.md`，此处只列执行要点。

### P0（11.24–11.30）场景批量生成链路
- [ ] 写 `experiments\scripts\gen_scenarios.m`：参数化函数 `gen_cutin(d0,dv,vlat,ego_v,mu,seed)`、`gen_follow`、`gen_lanechange`、`gen_crowded`，用 `drivingScenario` 定义高速直道（车道 3.5m、≥3 车道）与周车 `trajectory()`；输出 OpenSCENARIO/OpenDRIVE + 场景参数记录。
- [ ] 检测 R2021b 是否有 `exportOpenSCENARIO`（写一段探测脚本并报告结果）；若无，给出两个方案：用户升级 R2022a+ 或手写 OSC XML 模板（先给出 cut-in 模板样例）。
- [ ] 产出"用户操作清单"：1 个最小切入场景导入 PreScan 的逐步操作与核对项（切入时机/相对速度/横向速度是否与参数一致）。
- 验收：批量脚本可生成全部场景文件；用户反馈最小场景导入验证通过。

### P1（12.01–12.20）Ch3 补强 + 预测 UDP-HIL
- [ ] Ch3 场景 4 类×2–3 参数组（拥挤/跟驰/换道/切入预警，见设计文档 §2.1）批量生成；DP 与 MCTS 两版规划器分别运行的用户操作清单。
- [ ] 写 Jetson 侧 UDP 服务脚本（Python，建议 `experiments\jetson\pred_udp_server.py`）：接收打包历史轨迹→前处理→TRT 推理→后处理→回传（带序号+时间戳）；给出部署说明。
- [ ] 写 Simulink 侧 UDP 收发模块搭建说明（或脚本）：序号对齐、超时(>20ms)兜底走运动学外推。
- [ ] 写离线回放一致性验证脚本：录 LSTM 占位版仿真的周车历史 → 回放给 UDP 服务 → 对比两种预测输出，输出对比图与差异统计。
- 验收：Ch3 全部场景可跑、日志齐全；Jetson 回放验证通过（用户确认）。

### P2（12.21–2027.01.15）Ch4 补强
- [ ] cut-in 10 工况（CI-1~10，数值见设计文档 §3.1）+ μ=0.85/0.5/0.3 组场景生成。
- [ ] 基线运行清单：基础 CBF-MPC（已有）、普通 MPC（无 CBF）、固定椭圆 CBF-MPC；给出三种配置的 Simulink 切换操作说明（或参数切换脚本，若可行）。
- [ ] 消融：去风险项、去 CBF 软约束、预测误差注入（位置噪声 0.1/0.3/0.5m、速度噪声 0.2/0.5m/s、降采样）——误差注入的实现方式（注入点：进 CBF-MPC 前的预测轨迹）与脚本。
- [ ] 写 `experiments\scripts\compute_metrics.m`：从日志批量计算指标（安全：碰撞/最小间距/最小 TTC/CBF 最小裕度 h_min/越界；效率：末端位置与速度；舒适：转角峰值/加速度峰值/RMS jerk；计算：acados 平均/最大求解时间、迭代次数、可行占比）→ 输出 xlsx 汇总 + 图。
- [ ] 重复统计：每工况 3–5 次（扰动切入时刻 ±0.1–0.2s，固定 seed），报告 mean±std+成功率。
- 验收：Ch4 主对比表（10 工况×3 方法）、μ 表、消融表、误差注入表、耗时表齐备。

### P3（01.16–02.15）Ch5 联合实验
- [ ] 闭环链路：LSTM 占位先跑通全链路 → 换 UDP-HIL 预测网络；16 工况（A 拥挤 2 + B 跟驰 2 + C 切入 8 + D 双车换道 4，见设计文档 §4.2）。
- [ ] 基线 4–6 个，其中必须含"基础 CBF-MPC + LSTM 占位"（量化第二章网络增益）。
- [ ] 端到端延迟分解表脚本（预测/UDP 往返/风险场/MCTS 或 DP/贝塞尔整形/CBF-MPC 求解/总延迟，验收：总延迟 <50ms）。
- [ ] 消融：去风险场、误差注入（CI-7 注入 0.3m 噪声）、MCTS 迭代数敏感性（50/100/200）。
- 验收：16 工况×3 重复×4–6 基线全部日志与统计表；延迟表；消融表。

### P4（02.16–03.15）论文实验章节材料
- [ ] 场景参数表、指标对比表、统计表模板（可直接粘贴论文，按设计文档 §5 命名与口径）。
- [ ] 绪论"代表性工作对比表"（列：预测方式/风险建模/规划方法/控制方法/验证平台；必须包含唐小林组系列与 EDRF ITSC 2024、王建强驾驶安全场）与四条限定创新点表述（见设计文档 §8）。
- 验收：用户确认材料可直接用于论文初稿。

## 6. 数据与命名规范（所有新产出必须遵守）

- 文件：`CH3_<场景ID>_<参数组>_<算法>_run<序号>.mat`、`CH4_CI-<ID>_<方法>_run<序号>.mat`、`CH5_<场景类>_<工况>_<基线>_run<序号>.mat`
- 统一日志字段：`t, ego_x, ego_y, ego_v, ego_yaw, steering, ax, 每车相对状态, 规划输出, 累计风险, CBF裕度, 松弛量, 各环节耗时, 碰撞标志, 越界标志, 求解状态`
- 场景清单：`experiments\场景清单.xlsx`（场景 ID、参数、文件、备注），批量生成时同步维护。
- 随机扰动固定 seed（=场景 ID 数字），论文注明扰动方式。

## 7. 目录结构（新建，保持整洁）

```
G:\risk\final\experiments\
├── docs\HANDOFF.md（本文件副本，随进度更新勾选状态）
├── scripts\        # gen_scenarios.m / compute_metrics.m / 日志解析 / 误差注入
├── jetson\         # pred_udp_server.py + 部署说明
├── simulink_notes\ # UDP 模块搭建说明、基线切换操作清单
├── scenarios\      # 生成的 OpenSCENARIO/OpenDRIVE 文件
├── logs\           # 仿真日志（.mat）
├── results\        # 汇总 xlsx、图、统计表
└── docs\     # 每次需要用户动手的操作清单（编号、注明日期）
```

## 8. 已知坑（务必规避）

1. PreScan Viewer 启动阻塞：用 `disable_prescan_viewer.m`；不要在新脚本里重新启用 Viewer。
2. `c_generated_code` 与 S-Function 是 acados 产物：跑不通时先查环境变量（`acados_env`），不要随手重建。
3. MATLAB 版本是 R2021b：写代码时**所有 API 必须核对是否存在于 R2021b**（重点：`exportOpenSCENARIO`、深度学习层、ONNX 相关）。不确定时写探测脚本或在交付说明中标注"需 R2022a+"。
4. Simulink 模型编辑建议用 `building-simulink-models` 技能流程（先加载该 skill 再动手），改前备份 .slx。
5. 旧清单勘误：长安大学 2021《基于 MPC 的…》作者是刘洋（李耀华是导师）；《前车切入与切出工况下匀质队列…》是期刊论文非学位论文。
6. Windows 下 acados/CasADi 均已在项目中配好，**不要升级版本**（0.3.1/3.5.5 与生成代码绑定）。

## 9. 相关技能提示（本会话 skill 目录中可用）

- 编辑/运行 Simulink 模型：先加载 `building-simulink-models`；程序化仿真与参数扫描：`simulating-simulink-models`；写模型测试：`testing-simulink-models`。
- 数据处理与指标统计：`matlab-analyze-data`；代码质量审查：`matlab-review-code`、`matlab-testing`。
- 写论文实验材料（docx/表格）：`office-docx`。
- 所有交付代码必须能"用户点一下就跑"，或附用户操作清单；不确定 MATLAB 行为时优先给探测脚本而不是猜测。

## 10. 沟通约定

- 每完成一个任务：报告「完成内容 + 验收项核对 + 产物路径 + 下一步」。
- 需要用户动手时：单独给"用户操作清单"（编号步骤，含预期结果截图点）。
- 遇到与本文档冲突或参数不一致：停下来问用户，不自行裁决。
- 保持中文；术语（cut-in、CBF、MCTS、acados、drivingScenario 等）可中英混用。
