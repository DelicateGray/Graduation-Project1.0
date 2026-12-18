# 场景库 v2 的 CarSim 车辆模型与五车回归

## 第四章车型

本次批量闭环使用 CarSim 2020.0 通过 VS API 积分自车动力学。车辆总成数据集为 `dongfeng`，载荷与传感器数据集为 `E-class_sensor`。场景引擎给出各周车的运动轨迹，周车数量表示规划、避障和评价处理的目标数。

原工程 `MCTS_risk-based-CBF/simfile.sim` 指向 CarSim 数据库的 `Results/Run_3e6dd5ec-2fad-4562-8ecb-b7153076b270/Run_all.par`。将该文件与[实验车型模板](../MCTS_risk-based-CBF_exp/carsim_input/Run_all.par)逐行比较，两个文件各有 5,724 行，唯一差异在第 25 行的 `SIMULINK_MODEL_FILE` 工程路径。原始文件 SHA-256 为 `1B89A4D316B204AC671D3FE127E15412818429EB4B8D4FC27D8DF703363E76A1`，实验模板为 `0C30DF04DE33E41F61BD5CFA5422760AC9B69AD8F18AB5BF674830E9A1F9ECAC`。每次运行复制模板，并按工况填写目标初速、路面附着系数和停止时间。原工程和实验的 SIMFILE 均使用 `VEHICLE_CODE i_i`、1 ms 外部步长、6 个输入和 9 个输出。

| 项目 | CarSim 模板值 | 原始字段 |
|---|---:|---|
| 轴距 | 2.660 m | LX_AXLE |
| 前轴至簧上质心纵距 | 1.050 m | LX_CG_SU |
| 簧上质量 | 1,430 kg | M_SU |
| 簧上偏航转动惯量 | 2,059.2 kg·m² | IZZ_SU |
| 簧上质心高度 | 0.540 m | H_CG_SU |
| CarSim 积分步长 | 1 ms | tstep |

MPC 内部采用第四章的车辆预测模型，前后轴距质心分别为 1.05 m、1.61 m，轮胎有效半径为 0.325 m。控制器每 25 ms 输出一次前轮转角及四轮转矩。CarSim 在两次控制更新间积分 25 步，再将自车状态反馈给控制器。预测时域为 50 步，共 1.25 s。动力学、终端权重、显式 Euler 离散方式与第四章实验生成器一致。[模型定义](../MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m) · [VS API 接口](../cpp_port/sim/plants/carsim_plant.cpp)

第四章工况保留 CarSim 的目标速度控制器（`OPT_SC=3`）。两路前轮转角和四路传动轴输出转矩均按 `ADD` 模式接入。因此，纵向响应反映 MPC 转矩与原车速控制器共同作用的结果；本批试验无法单独辨识 MPC 的制动能力。定位使用 `Xo/Yo` 导出的车辆原点，经起点平移后作为规划和评估坐标。碰撞统计采用围绕该坐标布置的 4.69 m × 1.85 m 有向矩形，与各周车矩形做几何相交判定。车身几何相交后场景仍推进至设定时域，碰撞后的全程速度和舒适度指标据此解读。[实际加载的 CarSim 通道和控制选项](../results_cpp/scenario_v2/model_probe/carsim_tmp/CH4_CI-7_full_run1/out/LastRun_echo.par)

## 五周车版本

MATLAB R2021b 和 acados 重新生成了五车 C 求解器。每个预测节点包含 5 组障碍参数及 4 个控制设置，共 24 个参数。8 个非线性约束分别作用于 2 个侧偏角、1 个合成风险屏障与 5 个逐车椭圆屏障，后 6 项可使用松弛量。各对照方法通过风险代价权重和屏障下界启用对应项。C++ 预测、规划、控制、OBB 检测及风险暴露积分处理 5 个槽位。兼容旧调用的诊断数组仍提供前 3 个障碍块和 4 个控制设置，新增 `rp_get_last_prediction_slots` 可读取五车预测。[五车生成头文件](../MCTS_risk-based-CBF_exp/c_generated_code_5obs/acados_solver_cbf_mpc_model.h)

独立生成时的 6 次名义求解均返回 0。冷启动用时 15.08 ms，后五次为 14.09–14.30 ms，超过方案的 10 ms 名义目标。专门的回归测试将同一障碍分别置入槽位 1、4、5，验证了三次瞬时控制风险一致、五车预测末端正确，以及只有第 5 车发生接触时 OBB 能检出碰撞。四组自动化测试通过，包括有界树搜索、风险场、C++ 端口回归与 Python DLL。以上单步耗时为该机测量值。[生成日志](../out/v2_5obs_build.log) · [回归测试](../cpp_port/tests/test_port_parity.cpp)

## 同工况 CarSim 回归

第四章原有 `CH4_CI-7_full_run1` 有一辆有效周车，另外两个历史槽位为空。其自车初速度为 60 km/h，路面附着系数为 0.85，采用完整风险控制器。分别加载三槽和五槽求解器后，两条 15 s 轨迹各有 601 个采样点。逐点对齐后，在 CSV 输出精度下，自车位置、偏航角、纵向速度、转角和四轮转矩一致。两次运行都与周车发生 OBB 碰撞，本例用来检查增加空槽后算法的回归一致性。

| 求解器 | OBB 碰撞 | 道路越界 | 纵向行程 / m | MPC 非零状态比例 | MPC 求解耗时 P95 / ms | MPC 最大求解耗时 / ms |
|---|---|---|---:|---:|---:|---:|
| 第四章三槽 | 有 | 无 | 247.813 | 0% | 12.96 | 16.48 |
| v2 五槽 | 有 | 无 | 247.813 | 0% | 19.10 | 26.19 |

五槽版本在该次回归中的最大求解耗时超过 25 ms 控制周期。因此，仿真时间按固定步长推进，硬实时性能仍需单独验证。单一工况的轨迹一致性不能推广为所有原工况数值一致。[原版逐次记录](../results_cpp/scenario_v2/model_probe/metrics_ch4_carsim.csv) · [五车版逐次记录](../results_cpp/scenario_v2/five_car_probe/runs/v2ch4/CH4_CI-7_full_run1/metrics_v2ch4_carsim.csv)

## 复现构建

560 次正式运行的 CarSim 归档文件 `LastRun_all.par` 已逐一与第四章车辆模板核验。不同工况和方法的加载文件具有相同 SHA-256。实际运行文件相对模板只把目标车速从 45 km/h 设为 60 km/h；车辆总成、轮胎、悬架和通道等其余字段均一致。各次闭环运行均完成 15 s，速度控制周期为 25 ms。运行结束后可用 `python scripts/run_scenario_v2.py --historical --audit-only` 复核。[560 份归档参数的审计结果](../results_cpp/scenario_v2/batch/vehicle_audit.json)

五车生成源码已保存在 `MCTS_risk-based-CBF_exp/c_generated_code_5obs`。如需重新生成，从实验副本根目录在已授权 MATLAB R2021b 中运行以下命令。三车 Simulink 工程继续使用其原有 `c_generated_code` 目录。

```matlab
acados_env_variables_windows
exp_build_solver('obstacles', 5)
```

从 `G:\risk\final\experiments` 在 PowerShell 执行以下命令可在独立目录构建并验证原生五车版本。正式批次使用 `out/build/v2_carsim`，此处使用单独的回归构建目录。

```powershell
$toolchainDir = 'C:/ProgramData/MATLAB/SupportPackages/R2020b/3P.instrset/mingw_w64.instrset/bin'
$env:PATH = "$toolchainDir;C:/Users/Lenovo/acados/bin;$env:PATH"
cmake -S cpp_port -B out/build/v2_verify -G 'MinGW Makefiles' `
  "-DCMAKE_C_COMPILER=$toolchainDir/gcc.exe" "-DCMAKE_CXX_COMPILER=$toolchainDir/g++.exe" `
  "-DCMAKE_MAKE_PROGRAM=$toolchainDir/mingw32-make.exe" `
  -DACADOS_GEN_DIR=G:/risk/final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs
cmake --build out/build/v2_verify --parallel 4
ctest --test-dir out/build/v2_verify --output-on-failure -E sim_smoke_bicycle
```
