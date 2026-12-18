# 纯 C++ 算法核与双后端执行步骤手册（HANDOFF）

> 更新日期：2026-11-27  
> 适用范围：第 3 / 4 章批量实验（**架构 2**：纯 C++ 参数化场景引擎 + 外接 CarSim 2020 C API，附纯 C++ Bicycle 回退模型）与第 5 章神经网络闭环预留接口（**架构 4**：`risk_planner.dll` + Python `ctypes` 封装）。

---

## 1. 已交付目录与模块清单

所有新增交付物均位于 `G:\risk\final\experiments\cpp_port\` 与 `G:\risk\final\experiments\results_cpp\`，**未修改**任何原始工程目录（`MCTS_risk-based-CBF`、`DP_risk-based-CBF`、`dp_risk_map_planning`、`MCTS_risk-based-CBF_exp\c_generated_code`、`carsim_input`）。

| 路径 | 职责说明 |
|---|---|
| `cpp_port/include/risk_planner_api.h` | 冻结的 C ABI 接口（`RP_ABI_VERSION = 100`，支持静态库与 DLL 导出 `RP_API`） |
| `cpp_port/src/risk_map.cpp` | 规划域风险场核（150×60 网格约 5.4 ms/次） |
| `cpp_port/src/reference_line.hpp/.cpp` | 参考线查询表（直道快速路径 + 一般折线 `xy2sd`/`sd2xy`/曲率） |
| `cpp_port/src/lstm_weights.hpp` | 由 `model_size64.mat` 导出的纯 C++ 静态 LSTM 权重数组 |
| `cpp_port/src/predictor.hpp/.cpp` | `EXTERNAL` / `CV` / 内置 `LSTM` 预测 + `iid/drift/delay/hold` 噪声 + 25 ms 对齐 |
| `cpp_port/src/long_horizon_planner.hpp/.cpp` | 500 ms 重规划、换道冷却状态机、MCTS（9 动作 + 贝塞尔/线性整形）、DP（61×3）、Lane |
| `cpp_port/src/mpc_controller.hpp/.cpp` | 25 ms 短时域 MPC：调用外部生成的 `acados` (`cbf_mpc_model`, $N=50$)，支持 6 种消融位掩码 |
| `cpp_port/src/planner_core.cpp` | `rp_default_config` / `rp_create` / `rp_reset` / `rp_step` / `rp_get_last_prediction` 实现 |
| `cpp_port/sim/scenarios/scenario_engine.hpp/.cpp` | 纯 C++ 参数化场景库（`S1–S4`, `CI-1..10`）+ CH3 126 工况 + CH4 372 工况生成器 |
| `cpp_port/sim/plants/plant_interface.hpp` | 动力学车模统一接口（`IPlant`） |
| `cpp_port/sim/plants/carsim_plant.hpp/.cpp` | 外接 CarSim 2020 C API（只读复制并覆写运行期临时 `Run_all.par` 的车速、$\mu$、`TSTOP`） |
| `cpp_port/sim/plants/vs_api_shim.c` | 无头静态垫片，屏蔽 `vs_get_api.c` 的 `MessageBoxA`，消除对 `USER32.dll` 的静态依赖 |
| `cpp_port/sim/plants/bicycle_plant.hpp/.cpp` | 与 `cbf_mpc_model` 对齐的纯 C++ 1 ms 动力学 + 附着圆限幅回退车模 |
| `cpp_port/sim/analysis/metrics.hpp/.cpp` | 对齐 `compute_metrics.m` 的离线指标计算（OBB 碰撞、TTC/TET/THW、CBF 裕度、舒适度、CSV 导出） |
| `cpp_port/apps/rp_sim_runner.cpp` | 批量仿真命令行入口 `rp_sim_runner.exe`（支持 `--suite` / `--case` / `--tier` / `--resume`） |
| `cpp_port/scripts/run_carsim.ps1` | CarSim 一键启动脚本（自动管理 `cslm.exe -min` 并规避目录完整性降权问题） |
| `cpp_port/python/risk_planner.py` | 第 5 章预留的 `ctypes` Python 封装（直连 `risk_planner.dll`） |
| `cpp_port/tests/test_risk_map.cpp` | 风险场核单元测试（17 项断言） |
| `cpp_port/tests/test_port_parity.cpp` | 参考线 / 预测器 / MCTS / DP / 外部 `acados` / 重置与消融对齐测试（52 项断言） |
| `cpp_port/tests/test_ch5_python_dll.py` | Python 通过 `risk_planner.dll` 进行 `EXTERNAL`（外接预测）与 `LSTM` 闭环验证 |

**构建产物**（`cpp_port/build_cmake/`）：
- `librisk_planner.a`（静态库）
- `risk_planner.dll`（第 5 章动态库，仅依赖 `KERNEL32.dll` / `msvcrt.dll`）
- `rp_sim_runner.exe`（独立批处理仿真器，静态链接 MinGW 运行库、`acados.lib`、`hpipm.lib`、`blasfeo.lib`）
- `test_risk_map.exe`、`test_port_parity.exe`

---

## 2. 编译与单元测试（自检步骤）

环境依赖已验证：
- MinGW-w64 GCC/G++ 6.3.0：`C:\ProgramData\MATLAB\SupportPackages\R2020b\3P.instrset\mingw_w64.instrset\bin\`
- CMake 3.29：`C:\Program Files\CMake\bin\cmake.exe`
- `acados` 静态库：`C:\Users\Lenovo\acados\lib\{acados.lib, hpipm.lib, blasfeo.lib}`
- `CarSim 2020.0`：`G:\Carsim2020\`、`G:\CarsimDocuments\CarSim2020.0_Data\`
- Anaconda Python：`D:\anaconda\python.exe`

在 PowerShell 中执行配置、编译与全量 CTest 校验：

```powershell
$env:Path = "C:\ProgramData\MATLAB\SupportPackages\R2020b\3P.instrset\mingw_w64.instrset\bin;C:\Program Files\CMake\bin;" + $env:Path

cmake -S G:\risk\final\experiments\cpp_port `
      -B G:\risk\final\experiments\cpp_port\build_cmake `
      -G "MinGW Makefiles" `
      -DCMAKE_BUILD_TYPE=Release

cmake --build G:\risk\final\experiments\cpp_port\build_cmake -j4

ctest --test-dir G:\risk\final\experiments\cpp_port\build_cmake --output-on-failure
```

当前实测通过标准：4/4 用例全部通过（`risk_map` 17/17、`port_parity` 52/52、`sim_smoke_bicycle`、`ch5_python_dll`）。

---

## 3. 外接 CarSim 2020 运行前必读注意事项

1. **必须运行 CarSim License Manager (`cslm.exe -min`)**：  
   若未启动 `G:\Carsim2020\Programs\cslm.exe -min`，`carsim_64.dll` 调用 `vs_read_configuration` 时会报缺失 license manager。
2. **推荐通过 `scripts\run_carsim.ps1` 启动 CarSim 仿真**：  
   由于当前工作盘 `G:\risk` 目录带有 NTFS `Mandatory Label\Low Mandatory Level` 继承标签，直接驻留在 `G:\risk\...` 路径下的 `.exe` 会被 Windows MIC 降权为 Low Integrity，进而导致动态加载依赖 `USER32.dll` 的 `carsim_64.dll` 失败（`Win32 error 1114`）。  
   `G:\risk\final\experiments\cpp_port\scripts\run_carsim.ps1` 会自动把自包含的 `rp_sim_runner.exe` 暂存到 `%TEMP%\rp_carsim_bin\`（正常 Medium Integrity）运行，并在需要时自动拉起并在结束后关闭 `cslm.exe -min`；也可直接把 CMake 的 `-B` 构建目录设在工作区外正常盘目录（例如 `C:\Users\Lenovo\rp_build`）后直接运行 `rp_sim_runner.exe --plant carsim`。
3. **非破坏性覆写与磁盘清理**：  
   `CarSimPlant` 每次运行会在 `--out\carsim_tmp\<case_name>\` 内生成一份局部改写 `SPEED_TARGET_CONSTANT`（默认统一 `60 km/h`，可用 `--v0` 改回 `45`）、`MU_ROAD_CONSTANT` 与 `TSTOP` 的临时 `Run_all.par` 及 `simfile.sim`，运行结束默认删除 `.erd` 等临时文件（若需在 CarSim Animator 查看动画，可附加 `-KeepErd` / `--keep-erd`）。

---

## 4. 第 3 / 4 章执行步骤（架构 2：纯 C++ 场景 + CarSim）

### 4.1 冒烟验证（7 个代表算例，约 80 秒）

```powershell
cd G:\risk\final\experiments\cpp_port
powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite smoke -SaveTraj
```

包含工况：
- `CH3_S1-dense_MCTS_run1` vs `CH3_S1-dense_DP_run1`（第 3 章拥挤场景，25 s）
- `CH4_CI-1_full_run1`（第 4 章基准切入，15 s）
- `CH4_CI-7_full_run1` vs `CH4_CI-7_ellipse_run1` vs `CH4_CI-7_tracking_run1`（最危险切入 `d0=20m, dv=20km/h`）
- `CH4_CI-7_full_mu0.3_run1`（低附着 $\mu=0.3$）

### 4.2 第 3 章全量批量运行（共 126 个参数化算例）

- **Tier 1（主对比表 90 个算例：`S1–S4` 10 工况 × `{MCTS, DP, MCTSnoRisk}` × 3 次，单轮 20–25 s，预计约 22 分钟）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch3 -Tier 1 -Resume
  ```
- **Tier 2（消融实验 36 个算例：`S1-dense`, `S4-ttc3` × 6 组消融 × 3 次，预计约 9 分钟）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch3 -Tier 2 -Resume
  ```
- **全量 CH3（126 算例一次跑完，支持断点续跑）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch3 -Resume
  ```

### 4.3 第 4 章全量批量运行（共 372 个参数化算例）

按 15 s 仿真实测单次约 9.5 s 估算：
- **Tier 1（主对比 90 个算例：`CI-1..10` × `{full, ellipse, tracking}` × 3 次，约 14 分钟）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch4 -Tier 1 -Resume
  ```
- **Tier 2（消融 + 低附着 $\mu \in \{0.5, 0.3\}$ + 预测误差注入 246 个算例，约 39 分钟）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch4 -Tier 2 -Resume
  ```
- **Tier 3（`CI-7` 参数敏感性 $\gamma_{\mathrm{cbf}} \times r_{\mathrm{thr}}$ 36 个算例，约 6 分钟）**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch4 -Tier 3 -Resume
  ```

### 4.4 常用定向排查与回退命令

```powershell
# 单跑指定算例并保存逐帧轨迹 CSV (25 ms)
powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch4 -Case CH4_CI-7_full_run1 -SaveTraj -KeepErd

# 按关键词筛选（如只重跑 low-mu 算例）
powershell -ExecutionPolicy Bypass -File .\scripts\run_carsim.ps1 -Suite ch4 -Method "_mu0.3" -SaveTraj

# 无 CarSim 环境下用纯 C++ 动力学回退快速预演（在原目录直接跑）
.\build_cmake\rp_sim_runner.exe --suite ch4 --tier 1 --plant bicycle --out G:\risk\final\experiments\results_cpp
```

### 4.5 输出文件格式说明

- 汇总指标表：`G:\risk\final\experiments\results_cpp\metrics_<suite>_<plant>.csv`（每完成 1 条算例即追加落盘，`--resume` 会跳过已有 `metrics_valid=1` 的条目）。核心字段：
  `name, chapter, scenario, method, plant, run_id, tier, mu, v0_kmh, success, t_end, wall_s, collision, collision_obb, stopped_early, min_gap_m, min_ttc_s, tet_s, min_thw_s, offroad, max_abs_y, h_min, h_neg_s, cbf_res_min, rnorm_max, risk_exposure, plan_risk_exposure, dx_m, v_end_kmh, v_mean_kmh, t_goal_s, lane_changes, delta_max_deg, ax_max, ay_max, jerk_rms, mpc_ms_mean, mpc_ms_max, mpc_ms_p95, sqp_mean, infeasible_ratio, slack_max, plan_ms_mean, plan_ms_max, plan_risk_mean, plan_switches, pred_ms_mean, cutin_t`
- 逐帧轨迹（加 `-SaveTraj` / `--save-traj` 生成）：`G:\risk\final\experiments\results_cpp\traj\<name>.csv`（包含 `t, ego_x..r, delta_rad, T_fl..T_rr, solver_status, sqp_iter, solve_ms, h_min, cbf_res, rnorm, slack, replanned, plan_a0, a1..a3`）。

---

## 5. 第 5 章接入指南（架构 4：`risk_planner.dll` + Python `ctypes`）

第 5 章仅需在 Python 端保留神经网络推理与交通场景循环，通过 `cpp_port/python/risk_planner.py` 直接调用已编译的 `risk_planner.dll`：

```python
import sys
sys.path.insert(0, r"G:\risk\final\experiments\cpp_port\python")
import risk_planner as rp

with rp.RiskPlanner() as planner:
    cfg = planner.default_config()
    cfg.planner_mode = rp.RP_PLANNER_MCTS
    cfg.prediction_mode = rp.RP_PRED_EXTERNAL   # 外部神经网络给出未来 61 点
    cfg.controller_mask = rp.RP_CTRL_TRACKING | rp.RP_CTRL_RISK_COST | rp.RP_CTRL_CBF

with rp.RiskPlanner(cfg) as planner:
    st, plan, ctrl, diag = planner.step(
        t=0.0,
        ego=(x, y, yaw, vx, vy, r),
        agents=[(ax, ay, ayaw, avx, avy, length, width), ...],
        preds=[[(px0, py0), ...], ...],  # 每个周车最多 64 个未来节点 (dt=0.05s)
        pred_dt=0.05,
    )
    delta_rad = ctrl.u[0]
    torques_nm = list(ctrl.u[1:5])
```

验证命令：
```powershell
D:\anaconda\python.exe G:\risk\final\experiments\cpp_port\tests\test_ch5_python_dll.py
```

---

## 6. 本次实测验证结果记录

### 6.1 自动化测试套件（`ctest --output-on-failure`）

1. `risk_map`：**17 PASS / 0 FAIL**（1.10 s），150×60 × 3 车风险网格实测 **5.400 ms/次**
2. `port_parity`：**52 PASS / 0 FAIL**（0.66 s），覆盖参考线、CV/LSTM/External 预测器与噪声注入、MCTS/DP/Lane、外部 `acados` 20 步闭环收敛、`rp_reset` 比特级复现及 5 种消融掩码
3. `sim_smoke_bicycle`：**Passed**（8.10 s），`CH4_CI-7_full_run1` 15 s 闭环完成
4. `ch5_python_dll`：**Passed**（0.78 s），Anaconda Python 通过 `risk_planner.dll` (ABI 100) 完成 40 步外接预测闭环 + 10 步内置 LSTM 闭环

### 6.2 真实 CarSim 2020 闭环冒烟实测（`results_cpp/metrics_smoke_carsim.csv`）

7 条第 3/4 章代表算例全部完整运行至 `t_end`（0 错误、`infeasible_ratio = 0.000`、`sqp_mean = 1`）：

| 算例名 | 时长 / 耗时 | 碰撞 | 越界 | 最小间距 (m) | 最大 $\|\text{y}\|$ (m) | $h_{\min}$ | 控制域风险暴露 | 规划域风险暴露 | 急动度 RMS | MPC 均值 (ms) |
|---|---:|:---:|:---:|---:|---:|---:|---:|---:|---:|---:|
| `CH3_S1-dense_MCTS_run1` | 25s / 15.05s | 0 | 0 | 0.870 | 3.500 | 0.146 | 0.200 | 0.0142 | 0.116 | 13.16 |
| `CH3_S1-dense_DP_run1` | 25s / 15.78s | 0 | 0 | 0.980 | 3.095 | 0.124 | 0.448 | 0.1966 | 0.024 | 13.83 |
| `CH4_CI-1_full_run1` | 15s / 9.54s | 0 | 0 | 30.063 | ~0 | 0.200 | 7.1e-5 | 0 | 0.019 | 14.05 |
| `CH4_CI-7_full_run1` | 15s / 9.48s | 1 | 0 | 0 | 1.183 | -0.018 | 0.606 | 1.2564 | 0.069 | 13.96 |
| `CH4_CI-7_ellipse_run1` | 15s / 9.54s | 1 | 0 | 0 | 1.338 | ~0 | 0.598 | 1.1417 | 0.217 | 14.05 |
| `CH4_CI-7_tracking_run1` | 15s / 9.57s | 1 | 0 | 0 | ~0 | -0.047 | 0.774 | 1.3884 | 0.019 | 14.07 |
| `CH4_CI-7_full_mu0.3_run1` | 15s / 9.53s | 1 | 0 | 0 | 1.183 | -0.018 | 0.606 | 1.2568 | 0.069 | 14.06 |

同批验证另含 `scripts\run_carsim.ps1 -Suite smoke -Case CH4_CI-1_full_run1` 端到端测试通过（`succ=1 col=0 off=0 infeas=0.000 mpc=13.22ms wall=8.98s`）。
