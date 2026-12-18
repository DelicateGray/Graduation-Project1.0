[返回完整手册](../论文最终代码工程交接手册.md) · [工程首页](../README.md)

# 论文最终代码工程交接手册

**迁移和长期保存请先读[独立复现与迁移验收](独立复现与迁移验收.md)。** 本机完整版含授权 highD 数据和运行资料，仅供有权限的人员使用。旧版的精简包与分发清单不适用于本版。

**版本 THESIS-1.0.1　｜　2026 年 12 月 18 日　｜　CarSim 2020.0 闭环　｜　六维 MGS　｜　统一第三章求解**

工程根目录以 `VERSION`、`MANIFEST.json` 和 `tools/` 所在目录为准，可整体移动。本版将通过复验的第三章、P2 的第四五章、第二章重训权重和在线适配代码保存在同一目录中。论文主对照仍以 180 条记录为准，冻结 P2 只作历史对照。

### 快速导航

- [定版组成与证据](../论文最终代码工程交接手册.md#release)　[第二章模型与验证](../论文最终代码工程交接手册.md#chapter2)　[第三章规划](../论文最终代码工程交接手册.md#chapter3)　[第四章控制](../论文最终代码工程交接手册.md#chapter4)　[第五章联合](../论文最终代码工程交接手册.md#chapter5)
- [十场景主表与结果解释](../论文最终代码工程交接手册.md#matrix)　[复现命令和排错](../论文最终代码工程交接手册.md#replay)　[论文引用与核对清单](../论文最终代码工程交接手册.md#writing)　[Git 评估和迁移说明](../Git提交核验与版本管理.md)
- [三章主表](../final/experiments/results_cpp/chapters_qp_1218/三章对照主表.csv)　[180 次明细](../final/experiments/results_cpp/chapters_qp_1218/三章逐次明细.csv)　[分层统计](../final/experiments/results_cpp/chapters_qp_1218/分层指标及离散度.csv)　[逐种子配对](../final/experiments/results_cpp/chapters_qp_1218/同种子逐对差值.csv)
- [Excel 工作簿](../final/experiments/results_cpp/chapters_qp_1218/outputs/qp1218/三章六种子最终对照.xlsx)　[交互轨迹回放](../final/experiments/results_cpp/chapters_qp_1218/三章逐帧轨迹对照.html)　[三组回归记录](../docs/regression.json)　[版本指纹](../MANIFEST.json)

<a id="release"></a>

## 一　工程边界与版本身份

### 1.1 可以直接使用的结论

| 研究问题 | 当前可以引用的结论 | 证据边界 |
|---|---|---|
| 预测 | 六维因果模型第 147 轮在 9,165 个验证窗口的 3 s、5 s 前缀逐坐标 RMSE 为 0.13430、0.40903 m | 只有验证集终值，尚无 9,440 个留出测试窗的正式终评证据 |
| 规划 | 统一数值策略后第三章 43/60 通过，原有成功与失败分组均未改变 | 纯跟踪仍保留基础保护，第三章没有获得增强跟车逻辑 |
| 控制 | 固定车道参考加 CBF-MPC 通过 53/60，CI-7 全部通过 | 固定车道限制绕行机会，第四章也有独立的低速和混合场景失败 |
| 联合 | 同预测接入下 60/60 通过，无碰撞、故障停车或越界 | 指定仿真工况的样本结果。存在监督接管、松弛、轮胎外推及超周期帧 |

### 1.2 推荐阅读顺序

1. 先用根目录的 `tools/verify.py` 验证内容，再读第 5.6 节主表。无需启动 CarSim 即可复算汇总。
2. 第二章写模型定义、训练数据、时序因果和验证误差。第三、四章沿源码实现写规划与控制，并区分本章历史单项对照和最终统一配置。
3. 第五章先交代在线接口和预测异常修正，再给出同源预测下的三臂对比以及独立消融。将 CI-7、BR-02、S5-mixed 分成三个机制案例，最后讨论常规工况和计算开销。
4. 若只需绘图，先用主表、明细和交互回放。需要额外的逐帧曲线时读原始证据包中的 `traj`、`mgs_steps.csv` 等。不要把新生成的回放计入论文 180 次样本。

### 1.3 从冻结基线到论文版本

| 组件 | 当前工程中的实际位置 | 定版方式 |
|---|---|---|
| 旧 P2 身份 | [冻结清单](../final/experiments/results_cpp/p2_matrix_1216/manifest.json)、[90 组登记](../final/experiments/results_cpp/p2_matrix_1216/run_evidence.json) | 原始完整 P2 在旧工程原路径留存。此处只带登记和必要的历史参考，P2 程序 SHA-256 以 `ffcc0497` 开始 |
| 第二章 | [MGS-Traj-HighD](../MGS-Traj-HighD)、[入选预测模型](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/best.json) | 采用 `hd_causal_v1_s42`，保留重构与预测两阶段权重、归一化及训练证据。未重训 |
| 第三章 | [集成控制器](../final/experiments/cpp_port/src/mpc_controller.cpp)、[差异文件](../final/experiments/results_cpp/chapters_qp_1218/branch/tracking_qp.diff) | 只对目标纯跟踪条件统一无效侧掩码、内外层验收、初值及重试。集成文件与候选源码逐字节相同 |
| 第四、五章 | [规划控制核心](../final/experiments/cpp_port/src)、[NP40 生成求解器](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius) | 保留冻结版控制及场景参数，CMake 默认生成目录改指本批实际使用的旋转核局部半径版本 |
| 在线入口 | [主程序](../final/experiments/cpp_port/apps/rp_sim_runner.cpp)、[场景引擎](../final/experiments/cpp_port/sim/scenarios/scenario_engine.cpp)、[参数化场景](../final/experiments/cpp_port/sim/scenarios/v2_scenarios.cpp) | 采用六维 MGS 在线入口及支持新编号的引擎，直接编入工程。无须旧 `out/build` 和历史静态库 |
| 构建与运行 | [build.py](../tools/build.py)、[run.py](../tools/run.py)、[reproduce.py](../tools/reproduce.py) | 新入口按工程相对路径定位，运行与汇总一律写 `work/`。旧的 `run_candidate.py`、`branch.py` 和各历史目录脚本保留作出处，其绝对路径只适用于原工作区 |
| 历史实现 | [patch_ch34](../final/experiments/patch_ch34)、[MATLAB 实验代码](../final/experiments/MCTS_risk-based-CBF_exp/exp)、[旧脚本](../final/experiments/scripts) | 用于核对模型推导、早期结果及共享的许可启动函数。旧 Simulink 模型、所有曾尝试的分支与第三方软件未整库复制 |
| 正式记录 | [场景说明](../final/experiments/results_cpp/chapters_qp_1218/cases.json)、[来源索引](../final/experiments/results_cpp/chapters_qp_1218/对照来源索引.csv)、[原始包](../evidence/CarSim180.zip) | 索引中的 `G:\risk\final\...` 路径是原始出处。独立版按用例名读取 zip，不要求这些路径存在 |

**版本识别。** 原候选程序 `bf5944af…` 和 [旧版 CI-7 回归记录](regression.json)用于追溯。当前 `tools/run.py` 默认使用 `runtime/rp_sim_runner.exe`，由迁移副本从源码构建，SHA-256 为 `86bb2b31acd0f10e4a2cc1024dc111ef503189d4d6f6fc487a2c80e8c24c5514`。`--rebuilt` 使用本机 `work/build/` 中的重编译程序。两个版本均核对 180 个场景配置。[迁移闭环记录](portability_replay.json)覆盖 10 场景、每场景一个编号的三方法配对，30 次共 31,230 帧。耗时以外的轨迹与指标均与各自归档一致。

**180 条记录的来源。** 36 条第三章补跑加 4 条候选回归使用正式候选程序，另 20 条第三章来自相同数值策略、带额外诊断的 F 版。第四章、第五章各复用 60 条。联合中 33 条直接使用最终策略，27 条来自低速 3 s 策略且逐包验证等效，43,467 条网络轨迹中 2,079 条横向触发，低速为零。比较基于算法配置与逐案记录，不能表述为全部试验由同一可执行文件、同一时刻重新生成。

**长期保存。** 保留工程根目录中除 `work/` 以外的全部文件，尤其是 `runtime/`、`vendor/`、`MGS-Traj-HighD/` 和 `evidence/`。另行备份自己的新增输出。旧分发说明只适用于历史版本。本版含许可数据，禁止将整个目录公开发布。
