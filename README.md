# 自动驾驶规划与控制实验

**[当前项目交接与毕业论文进度（2026-12-16）](docs/HANDOFF_PROJECT_THESIS_P2_20261216.md)**　可查 P2 控制器和 S5 的界面入口、CarSim 复验、分章目标与待补实验。

用 VS Code 打开 [实验工程.code-workspace](实验工程.code-workspace)，按 **Ctrl+Shift+B**。构建完成后，在「轨迹与控制」窗口依次选择**章节、典型工况、方法、重复编号和车模**，点击「开始仿真（20 s）」。也可在实验目录运行 `python cpp_port/viewer/app.py`，直接使用已构建的 20 s 仿真器。

MCTS 和 DP 每次重规划都沿参考线比较周车和自车的车心位置。本车道车心落后的车辆全部退出风险图及其峰值归一化。相邻车道沿用 2 m 的并排判定范围，车心落后超过 2 m 时退出风险图。MCTS 的几何碰撞检查和两种方法的控制器继续使用全部周车。

MCTS 每 50 ms 根据候选轨迹的实际车心判定车道。若仍在根节点车道，后车距离扣分为零。进入其他车道后，只评价该时刻在这条车道且车心落后的车辆。设纵向车身净距为 `g`（重叠时取零），道路切向速度差为 `Δv = v后 − v自`（m/s），后车到该车道中心的横向偏移为 `Δd`。单车风险为 `R = [1 + max(Δv, 0)/(1 m/s)] × exp[−g/(1.75 s × max(Δv, 0.5 m/s)) − 0.5 × (Δd/(0.5 × 车道宽))²]`。每步按原风险权重（默认 200）累计各车软惩罚。任一追近后车在单步达到 `R ≥ 1` 时，该边立即冻结，且不回传 Value。风险开关控制可行边的软扣分，碰撞和快后车冻结仍执行。`RP_MCTS_TRACE=1` 输出的 `rear_speed_frozen` 为本轮因快后车首次冻结的边数，已包含在 `frozen` 总数中。

DP 沿用上一版后车距离项。它按预测时刻的纵向净距、接近速度和候选车道的横向距离计费，时间尺度为 1.75 s，横向标准差为半个车道宽。

MCTS 默认每 0.5 s 重建搜索树，做 150 次 UCT 迭代，规划未来 3 s。每段动作持续 0.5 s，首段计入当前位置，相邻动作的公共端点只计一次。每段回报扣除风险暴露 `200 × ΣR`、段末速度偏差 `40 × (v − v_des)²` 和动作切换代价。纵横同时切换、仅纵向切换、仅横向切换分别扣 300、30、250，阶段折扣为 0.7。占线与车道居中代价已移除。

每轮规划按当前车道确定合法语义动作，沿用原版的外侧车道限制和跨线后四个规划周期的换道冷却。未访问动作均匀抽取，随后按 UCT 选择。某个动作前缀一旦发生车身碰撞或越出路边，就在本轮冻结这条边，树搜索、模拟和最终输出都会跳过它。同一父节点的其他动作仍可探索。失败尝试仅增加访问次数，只有走完全部六段的可行模拟才更新祖先的平均回报。输出时在有可行续段的子节点间按均值选择，同值优先访问次数较多者。若预算内没有完整可行轨迹，规划器输出应急制动参考。设置 `RP_MCTS_TRACE=1` 可查看每轮选出的首动作、成功模拟数、冻结边数及各根动作的尝试次数、有效样本数和平均回报。

窗口复现原 MATLAB 随车俯视图：红色为自车，紫色为 MPC 的短时预测，绿色虚线为长时域规划，蓝色为周车及其预测。实时快照每 0.1 秒采集一次，暂停、播放和拖动进度条可回看同一次运行，点击「跟随实时」可返回最新帧。求解未成功的帧会省略 MPC 曲线。

第四章的 `full_k2` 和第五章的 `joint_k2` 共用同一 CBF 核。纵向采用高斯函数，横向在默认半宽 2.2 m 处归零，幅值由预测冲突决定。第五章由 MCTS 提供参考轨迹。当前 MPC 在各预测节点及终端按道路中心线法向计算自车质心偏移 d。在 `[-4, 4] m` 内，横向范围的附加代价为零，超出时按超限距离的平方计费。典型三车道的外侧车道中心在 ±3.5 m，物理路缘在 ±5.25 m，求解器另行约束车身四角。每次新仿真的 `*.scenario.json` 记录实际控制配置。

![第三章密集跟驰 DN-01：CarSim 与 MCTS 第一次运行在 3.75 秒的轨迹回放](docs/simulation-viewer.png)

第三章可选前车切入、前车切出、相邻车道后方快车、密集跟驰、双侧切入、连锁切入，并提供「外部对照」。第四章可选前车切入、前车急刹、双侧切入。「第五章」覆盖第三章六工况、第四章十个 CI 工况和 BR-02，以及 S1-dense、S5-mixed。「第五章 · 六工况对照」和「第五章 · 历史双模型补充」可查看原有套件。每次界面运行按时长、套件和车模保存预测快照 JSONL、控制帧轨迹和汇总指标。「第四章 · CBF 核验证」默认使用 25 ms 控制周期和 50 个区间，MPC 时域为 1.25 s，构建预设为 `ch4-preview-25ms`。50 ms 对照实验可使用 `ch4-preview-50ms` 复现。轨迹采样周期和时域写入每个算例的 `*.scenario.json`。

「回放 20 s 手动记录」打开所选工况、方法、重复编号和车模最近完成的手动仿真。首次运行前，若有旧批次轨迹，按钮显示「回放历史记录」。回放时窗口标出记录的末帧时间。「打开其他记录」可查看任意 JSONL 或 `traj/*.csv`。CSV 回放显示记录中的实测位置。

仿真运行期间关闭窗口后，当前算例会在后台完成并保存结果，随后释放本次启动的 CarSim 许可证进程。

## 在 VS Code 中运行

| 想做什么 | VS Code 操作 |
| --- | --- |
| 观看仿真 | 按 **Ctrl+Shift+B**，或按 **F5** 选择「运行 · 按章节选择工况」 |
| 仅生成单算例数据 | 选「运行 · Bicycle 单算例」，结果在 `results_cpp/vscode/bicycle/typical20/quick/` |
| 单步调试 C++ | 在 [程序入口](cpp_port/apps/rp_sim_runner.cpp) 的 `main` 中设置断点，按 **F5**，选择「调试 · Bicycle 单算例」 |
| 比较两种车模 | 打开 **终端 → 运行任务…**，选「运行 · CarSim 单算例」。它使用与默认 Bicycle 任务相同的工况，并自动管理 CarSim 许可证进程 |
| 跑整章实验 | 在同一菜单选择 Bicycle 或 CarSim 的「批量」任务，再选择第三、四、五章或第三章外部对照。再次运行相同选项会续跑 |
| 跑第五章联合实验 | 在界面选「第五章」，选择 `joint_k2` 或同种子的单章对照 |
| 验证算法和 DLL | 选择「测试 · C++ 与 Python 全部用例」，运行风险场、规划器、Bicycle 仿真和第五章 Python DLL 接口测试 |
| 检查 MATLAB 实验 | 选择「测试 · MATLAB 第三、四章离线自检」，调用本机 R2021b；完整 PreScan 联合仿真按[原工程运行说明](docs/第三四章实验运行说明.md)操作 |

VS Code 典型工况的命令行任务输出在 `results_cpp/vscode/<车模>/typical20/`。其中 `quick/` 保存单算例指标与轨迹，`debug/` 用于 F5，`batch/` 保存各工况集的汇总 CSV，续跑会跳过同目录已有的有效记录。

## 运行第五章核 v2

`ch5kernel` 使用 NP35 旋转求解器。每个工况提供四种方法。`joint_k2` 使用 MCTS 与核 v2，`joint` 使用 MCTS 与原高斯核，`ch3only` 使用 MCTS 与纯跟踪，`ch4only` 使用 LANE 与核 v2。每组四种方法共用车辆、预测模式、种子和观察时长。原 `ch5` 和 `v2ch5` 的 `ch4only` 仍对应其历史高斯核。

在实验目录运行以下命令可保存 CI-7 种子 1 的联合轨迹与回放。

```powershell
.\out\build\ch4_rotated_release\rp_sim_runner.exe --suite ch5kernel --case CH5_CI-7_joint_k2_run1 --plant bicycle --save-traj --viewer --out .\results_cpp\ch5kernel\ci7_joint_k2
```

## 复现第五章双模型补充验证

本轮的 48 个 Bicycle 工况和 12 个 CarSim 代表工况均已运行。四个命题的判定、表 A–D、配对差值和轨迹图见[第五章联合实验结果](docs/CH5_结果.md)。

在 VS Code 的 PowerShell 终端构建当前工程并运行 Bicycle 全量工况。

```powershell
Set-Location 'G:\risk\final\experiments'
cmake --preset vscode-mingw -S .\cpp_port
if ($LASTEXITCODE -ne 0) { throw 'CMake 配置失败' }
cmake --build .\out\build\vscode --parallel 4
if ($LASTEXITCODE -ne 0) { throw 'CMake 构建失败' }
$exe = Join-Path $PWD 'out\build\vscode\rp_sim_runner.exe'
& $exe --suite ch5 --list-cases
& $exe --suite ch5 --plant bicycle --save-traj --resume --out .\results_cpp\ch5
```

`results_cpp/ch5/` 内的 `metrics_ch5_bicycle.csv` 汇总 4 个场景、4 种方法、每种方法 3 次运行的结果。`traj/` 保存每个工况的轨迹。`--resume` 跳过已有有效结果，调整场景或参数后用新的 `--out` 保留上一轮结果。

CarSim 代表子集使用每个场景的 `ch3only`、`ch4only` 和 `joint` 各一次，需要可用的 CarSim 2020.0 求解器许可。沿用上方的 `$exe`，串行运行并将结果写入 `results_cpp/ch5_carsim/`。

```powershell
$out = Join-Path $PWD 'results_cpp\ch5_carsim'
foreach ($scene in 'S1-dense', 'S5-mixed', 'CI-6', 'CI-7') {
    foreach ($method in 'ch3only', 'ch4only', 'joint') {
        $case = "CH5_${scene}_${method}_run1"
        powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\cpp_port\scripts\run_carsim.ps1 `
            -Suite ch5 -Case $case -ExePath $exe -OutDir $out -SaveTraj -Resume
        if ($LASTEXITCODE -ne 0) { throw "CarSim 工况运行异常：$case" }
    }
}
```

## 按职责查找代码

| 目录 | 内容 |
| --- | --- |
| [cpp_port/apps](cpp_port/apps) | C++ 命令行入口、算例筛选和运行循环 |
| [cpp_port/src](cpp_port/src) · [cpp_port/include](cpp_port/include) | 风险场、预测、规划与 MPC 实现，以及对外 C 接口 |
| [cpp_port/sim/plants](cpp_port/sim/plants) | 统一车模接口、Bicycle 和 CarSim 后端 |
| [cpp_port/sim/scenarios](cpp_port/sim/scenarios) · [cpp_port/sim/analysis](cpp_port/sim/analysis) | 工况生成、指标计算与 CSV 导出 |
| [cpp_port/python](cpp_port/python) · [cpp_port/tests](cpp_port/tests) | Python 接口和 C++、Python 回归测试 |
| [cpp_port/scripts](cpp_port/scripts) | CarSim 许可证管理与启动脚本 |
| [cpp_port/viewer](cpp_port/viewer) | 本地 Python/Tk 桌面界面、实时俯视图与历史记录回放 |
| [patch_ch34/exp](patch_ch34/exp) · [MCTS_risk-based-CBF_exp](MCTS_risk-based-CBF_exp) | MATLAB 补丁源码和实际运行的 PreScan/Simulink 工程副本 |
| [scripts](scripts) · [docs](docs) | 通用实验数据与场景处理脚本，以及运行说明、交接手册、实验设计 |
| `out/build/vscode/` | 当前工作区编译生成的 EXE、DLL 和调试符号 |
| `logs/` · `results/` · `results_cpp/` | 仿真日志、MATLAB 统计表和图、C++ 实验结果 |

## 本机工具链

工作区使用 CMake、MATLAB 配套的 MinGW、acados 和 CarSim 2020 的 C API 源文件。Bicycle 运行时可独立仿真；编译包含两种车模的程序时仍需本机 CarSim 开发文件。F5 使用 Microsoft C/C++ 扩展。Python 测试使用 CMake 找到的解释器。

调整编译器位置可编辑 [CMake 预设](cpp_port/CMakePresets.json) 中的 `RP_MINGW_BIN`，并同步更新 [F5 调试配置](.vscode/launch.json) 中的 GDB 路径。MATLAB 版本和菜单任务定义在 [tasks.json](.vscode/tasks.json)。Python 脚本直接接入本次构建时，可将 `out/build/vscode/risk_planner.dll` 的完整路径传给 `RiskPlanner(dll_path=...)`。

原有命令行工作流和参数说明见 [C++ 后端交接手册](docs/CPP_BACKEND_HANDOFF.md)。旧构建目录和模型缓存已从 VS Code 文件树中隐藏，可在 [工作区显示设置](.vscode/settings.json) 中调整。
