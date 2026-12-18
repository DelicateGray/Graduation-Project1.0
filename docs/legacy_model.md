# 历史 MATLAB、Simulink 与 PreScan 模型归档

[本地归档](../evidence/legacy_model_source.zip) 保留原工程 `G:\risk\final\experiments\MCTS_risk-based-CBF_exp` 的模型、配置和源码，供获授权的本机人员追溯早期实现。归档内容与源文件逐字节核对过，**未打开模型、编译 MEX 或执行历史联合仿真**。正式的 180 组对照走 [C++ 构建入口](../tools/build.py) 和 [闭环入口](../tools/run.py)，不读取此压缩包。

## 先区分三条运行路径

| 路径 | 可查证的实现 | 使用边界 |
|---|---|---|
| 旧工程通用入口 | `pathtracking_simulink.m` 第 9–10、32–33 行指定 `c_generated_code` 下的 S-Function 并调用 `init_edrf_mpc`。后者位于 `AD_system/CBF_MPCplanning`，第 6–9 行设 50 步、50 ms、3 个障碍物 | 根目录 README 的启动步骤对应早期环境。该初始化周期和归档中的 S-Function 已不一致 |
| 历史实验入口 | `exp/run/exp_run_one.m` 第 18 行调用 `exp_prepare_run`。后者第 21、40–46 行初始化实验工作区并核对时钟和周车覆盖块。`exp_init_workspace.m` 第 4–7、14 行设 50 步、25 ms、3 个障碍物 | `c_generated_code/acados_solver_cbf_mpc_model.h` 第 42、66 行为 **NP=16、N=50**，同目录 `acados_solver_sfunction_cbf_mpc_model.c` 第 49、146 行为 25 ms。归档保留生成源码，未附带已编译 S-Function |
| 正式 C++ 闭环 | [NP40 头文件](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.h#L39) 第 39、44、68 行为 **25 ms、NP=40、N=50**。[CMake](../final/experiments/cpp_port/CMakeLists.txt#L17) 指向五槽、旋转轮廓和逐车局部半径版本 | 原生 C++ 通过 [CarSim C API](../final/experiments/cpp_port/sim/plants/carsim_plant.cpp#L164) 运行。即使车辆参数文件中保留 SLX 路径，也不能据此推断当次运行启动了 Simulink |

这里的 NP 是每个优化节点的参数维数，N 是预测区间数。两个 25 ms 版本均覆盖 1.25 s，障碍物参数布局和控制接口不同。旧 S-Function 不能替换正式的 NP40。早期预测模块 `AD_system/trajectorypredictor/LSTM_trajectory_predictor.m` 第 2 行加载 `model_size64.mat`，`exp/predict/pred_net_client.m` 第 6 行保留了未实现报错。正式 MGS 联机预测应按当前工程文档复核。

## 归档范围

压缩包顶层含 `ARCHIVE_MANIFEST.json` 和 `MCTS_risk-based-CBF_exp/`。下列 197 个源文件保持相对目录和原始字节，合计 6,087,858 字节。清单单独计数。压缩条目的时间戳统一设置，不能用来判断模型的形成时间。

| 材料 | 文件数 | 查找位置和用途 |
|---|---:|---|
| 模型与工作区 | 2 | `automatic_driving_cs.slx`、`automatic_driving_cs_hws.mat`，保留模型实际引用的同名外部工作区 |
| PreScan | 15 | `automatic_driving.pex/.pb/.pepb/.references/.tunable`、`PrescanPluginSensorsInUse.mat`、`Prescan_map.mat`、`y_mat_ref.mat` 和 7 份插件 XML 配置。`exp_export_native_inputs.m` 第 9 行读取 PEX 中的场景对象 |
| 车辆配置 | 3 | 旧 `simfile.sim`、`carsim_input/Run_all.par` 和旧 README 第 25 行指定的 `AD_system/Carsim_cpar/automaticdriving.cpar`。CPAR 内为 1 个 INI、1 个 PAR 和 20 张 PNG |
| 工程脚本与说明 | 11 | 根目录 9 份 MATLAB 脚本及两份原 README，包括启动、路径设置、参考轨迹初始化及求解器诊断 |
| 实验与算法 | 123 | `exp` 的 44 份 M 文件、`AD_system` 的 76 份 M 文件、`straight_road_reference.mat`、`model_size64.mat`、`test1.csv` |
| 求解器证据 | 43 | `c_generated_code` 下 41 份 NP16 生成源码和构建脚本，另有 NP16、NP40 各自的 `exp_solver_build_info.mat`。清单的 `np40_hashes_only_in_current_tree` 登记 28 份与现工程逐字节相同的 NP40 C 文件和头文件，正文保留在现工程中 |

归档不含第三方软件安装目录、授权文件、MEX、DLL、可执行程序、构建缓存、仿真结果、视频、场景渲染资源和旧模型副本。保留源代码自身的版权声明。此包仅作历史证据，勿将车辆配置、模型和权重随公开源码分发。

## 恢复历史环境前需核查

1. **外部工具。** 旧 README 第 6–16 行记录 MATLAB R2021b、PreScan 2206、CarSim 2020、CasADi 3.5.5、acados 0.3.1 和 MinGW。这是原作者列出的环境，未在本次归档中复验。`exp_startup.m` 第 7、23 行写有本机 PreScan 和 CarSim `Matlab84+` 目录。`acados_env_variables_windows.m` 第 31–46 行还需完整的 MATLAB 接口和 CasADi。当前 C++ 工程内的头文件与静态库无法提供这些 MATLAB 组件。
2. **模型加载。** 将 SLX 作为 ZIP 只读检查时，内部 `simulink/blockdiagram.xml` 第 5–11、48–49 行可见 `mbxruntime` 回调及外部 MAT 工作区。`simulink/systems/system_root.xml` 第 20、86、255、347 行和 `system_1997.xml` 第 96 行依赖 PreScan 的传感器、执行器及运动数据。这些环境生成或提供的 MAT 不在原工程所选源码中。需由匹配的 PreScan 工程环境提供，相关库链接和场景资源也需另行核实。
3. **旧路径。** `system_203.xml` 第 39 行读取 `simfile.sim`，`system_4101.xml` 第 196 行引用旧 S-Function。旧模板保留原盘符、输入和输出位置。`rebuild_sfunction.m` 第 7 行与 `c_generated_code/make_sfun.m` 第 54、70 行也保留原 acados 路径。历史模型直接启动时不会经过 [正式模板适配器](../tools/portable.py)，应在独立副本核对路径和写入位置，避免覆盖旧工程。
4. **场景和求解器。** 参数驱动场景依赖 `exp/config/actor_state_layout.mat`，归档源目录中没有这份文件。`exp/model_patch/exp_probe_actor_state.m` 第 5、68 行说明了生成位置和人工确认要求。`exp/solver/exp_build_solver.m` 第 17–26 行默认使用三槽配置，第 266–287 行可能覆盖生成目录。正式五槽配置使用 `obstacles=5`、`footprint=true`、`yaw_kernel=true`、`local_radius=true`、`predictive_barrier=false`。需要重新导出时应隔离目录并重新核对维数、采样周期和控制回归。

## 只读校验

压缩包大小为 4,213,887 字节，SHA-256 为 `ed013d3dc35b1cd6db5ab0c2d2dcf1ba487d4935cb8a00b265a90312cb2097a5`。在现工程根目录用 Python 执行下段可复核整包、内部清单及现工程 NP40 文件，全程不解压到磁盘。

```python
from pathlib import Path
import hashlib, json, zipfile

def digest(data):
    return hashlib.sha256(data).hexdigest()

archive = Path("evidence/legacy_model_source.zip")
assert digest(archive.read_bytes()) == "ed013d3dc35b1cd6db5ab0c2d2dcf1ba487d4935cb8a00b265a90312cb2097a5"
with zipfile.ZipFile(archive) as z:
    meta = json.loads(z.read("ARCHIVE_MANIFEST.json"))
    prefix = meta["source_root"] + "/"
    assert z.testzip() is None and len(z.infolist()) == 198
    assert len(meta["files"]) == 197
    for name, row in meta["files"].items():
        data = z.read(prefix + name)
        assert len(data) == row["bytes"] and digest(data) == row["sha256"], name

current = Path("final/experiments") / meta["source_root"]
headers_and_sources = meta["np40_hashes_only_in_current_tree"]
assert len(headers_and_sources) == 28
for name, expected in headers_and_sources.items():
    assert digest((current / name).read_bytes()) == expected, name
print("197 个归档文件、28 个现工程 NP40 文件核验通过")
```
