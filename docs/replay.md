[返回完整手册](../论文最终代码工程交接手册.md) · [工程首页](../README.md)

<a id="replay"></a>

## 六　从交付目录复现论文图表和闭环

### 6.1 环境与入口

**代码与运行时分开。** 在 Windows PowerShell 中进入 `G:\risk\thesis_final_v1` 或等价解压根目录。所有命令中的 `python` 均指当前选定解释器。使用 `-B` 避免写入字节码，`-X utf8` 固定中文处理。检验依赖断言，请勿使用 `-O`。本机原运行命令使用 `D:\anaconda\python.exe`。

| 操作 | 已验证的依赖 | 输出 |
|---|---|---|
| 校验文件 | Python 3.8.8，标准库 | 读取 MANIFEST.json，按交付层检查 SHA-256 |
| 重算正式主表 | 同上加 NumPy 1.20.1 | 新建 `work/tables/<批次>/`，不覆盖定版文件 |
| 网络与在线闭环 | Windows x64，Python 3.8.8，PyTorch 1.10.0，NumPy 1.20.1，SciPy 1.6.2，PyYAML 5.4.1。其余导入见 [本机包记录](../docs/environment.json) | CPU 推理线程 3，互操作线程 1，数值库线程限定 1。无需 GPU |
| 第二章训练 | 独立 Linux 训练环境，见第二章与 [训练依赖](../MGS-Traj-HighD/requirements-highd.txt) | 私有数据包内已留存原始 CSV，需具备使用许可和足够训练资源，恢复训练与正式终评还需相应证据 |
| 重新构建 | CMake 3.29、MinGW GCC/G++ 6.3.0、C99/C++17、与原版 ABI 兼容的 acados/HPIPM/BLASFEO、CarSim C API 头文件 | `work/build/rp_sim_runner.exe` 和 `work/build/rebuild.json` |
| 车辆闭环 | CarSim 2020.0、有效授权、匹配的安装和数据目录、原车模输入和求解 DLL | `work/replays/<批次>/<用例名>/` |

完整版本直接使用。无需叠加旧版附件。先执行 `python -B -X utf8 tools/verify.py` 和 `python -B -X utf8 tools/doctor.py`。仅复算数据时使用 `doctor.py --local`。具体步骤见[迁移说明](独立复现与迁移验收.md)。

### 6.2 第一级复现，检查和生成对照表

~~~powershell
# 在包含 VERSION 文件的工程根目录打开 PowerShell
python -B -X utf8 tools/verify.py --source
python -B -X utf8 tools/reproduce.py
~~~

第一条用来核对精简包所需文件。第二条从附带的 180 份轻量审计记录重新构造 60 组三臂试验、三类配对、总体和分层统计。核对 10 份 CSV 的完整文件指纹。具体配对算法见 [report_tables.py](../tools/report_tables.py)。此路径不需要网络、模型、车辆软件或旧工程。

~~~powershell
python -B -X utf8 tools/verify.py --runtime
python -B -X utf8 tools/verify.py
python -B -X utf8 tools/reproduce.py --raw
~~~

`--runtime` 检查源码及运行附件，省略参数时增加原始证据包。`--raw` 逐案读取 180 份 `verified.json` 及其登记的文件，按原始证据指纹核验 5,040 个文件与 4 个历史程序。每次只临时解出一个试验，按 [原始测量逻辑](../tools/measure.py) 重新读取轨迹、环境、日志、原生求解码、网络回读、时延和车体几何。仅将归档内的可执行文件用于散列核验，不执行。先逐条匹配原审计数据，再计算 10 张表。本机轻量和完整两条复算路径的十张表都与发布文件逐字节一致。

**十张复算表的用途。** `三章对照主表.csv` 用于正文，`分层指标及离散度.csv` 用于均值、标准差、中位和最差情况，`仅成功子集.csv` 用于排查故障停车偏倚，`三章逐次明细.csv` 和 `同种子逐对差值.csv` 用于作逐案图，`配对变化汇总.csv` 用于分批比较，`求解器逐次审计.csv` 与 `重试及外层异常.csv` 用于公平性，`车体几何与最近目标.csv` 用于净距和碰撞时序，`对照来源索引.csv` 用于原批次追溯。原表和复算表的绝对原路径字段为了证据一致而保留。工作簿、HTML、历史章节消融以及专题解释不属于这 10 个自动再生成的文件。

### 6.3 第二级复现，网络和 180 个场景描述

~~~powershell
python -B -X utf8 tools/run.py CI-7 1 joint_k2 --model
python -B -X utf8 tools/run.py --all
~~~

以上命令不启动车辆仿真。第一条加载冻结权重，检查源码、配置、权重、切分、归一化指纹，执行一次 CPU 前向并核对输出形状为 1×25×2。第二条逐条调用 `--describe-case`，对照完整场景字典，检查方法、交通、实际种子、时长、预测来源等。原始命令产生逻辑来自 [matrix.py](../final/experiments/results_cpp/p2_matrix_1216/matrix.py#L53) 的 `cmd`，只借用参数构造，未启动旧 P2 的矩阵入口。

### 6.4 第三级复现，从全源重建

~~~powershell
python -B -X utf8 tools/build.py
python -B -X utf8 tools/run.py --all --rebuilt --model
~~~

[构建入口](../tools/build.py) 默认使用包内 `vendor/acados` 的头文件和静态库、包内 NP40 生成源码、外部 MinGW 及 CarSim 数据区的 Common 接口。`--mingw`、`--acados`、`--common` 可单独覆盖构建路径。`--test` 构建全套目标并运行 CTest，`--rebuilt` 选用本机新编译的运行器。换机器时不带 `work/`。

若目标只是在本机重复论文实验，已有发布程序即可，无需重新导出 acados，也无须先运行 MATLAB。若改变符号模型，应另开版本、重新导出并检查维数、单位、风险行序和求解器接口。不要把生成目录改回名称相近的旧版本。

### 6.5 第四级复现，实际闭环

`tools/portable.py` 核对 CarSim DLL 和原始模板指纹，确认模板文件仅改动四处位置引用。通过 `THESIS_CARSIM_ROOT`、`THESIS_CARSIM_DATA`、`THESIS_MINGW` 指定本机安装位置。启动时自动在批次目录生成模板，替换当前程序目录、数据区和本地模型位置，每案输入输出均指向新目录。无需编辑发布模板。

~~~powershell
python -B -X utf8 tools/run.py CI-7 1 ch3only --rebuilt --simulate
python -B -X utf8 tools/run.py CI-7 1 ch4only --rebuilt --simulate
python -B -X utf8 tools/run.py CI-7 1 joint_k2 --rebuilt --simulate
python -B -X utf8 tools/run.py BR-02 70689 joint_k2 --simulate
~~~

| 本机 CI-7 回归，编号 1 | 预期通过标志 | 碰撞 | 最小净距 m | 最低 TTC s | 触发轨迹 |
|---|---:|---:|---:|---:|---:|
| ch3only | 0 | 1 | 0 | 0 | 69 |
| ch4only | 1 | 0 | 0.67323 | 10 | 69 |
| joint_k2 | 1 | 0 | 0.58128 | 10 | 69 |

进程返回 0 代表运行和资料核验完成。`success=0` 是场景结果，不能作为进程错误删掉。CI-7 编号 1 的第三章正是此类有效失败样本。默认单次进程超时为 270 s。入口先检查许可管理器，已有进程会沿用，只停止本次自行启动的管理器。

若需要一套**全部由同一新程序实跑**的独立复现，请按下列方式操作。它单进程顺序运行以降低许可争用，生成新批次，不与历史复用数据混合。原实验部分批次是双并发，因此跨批耗时并非严格可比。实跑 180 次需要数 GiB 额外空间，建议预留 8 GiB 以上。每次启动生成全新批次名，当前入口不提供原地断点续跑。

~~~powershell
python -B -X utf8 tools/run.py --all --rebuilt --simulate
# 将 <批次> 替换为上一步打印的 Output 目录末级名称
python -B -X utf8 tools/reproduce.py --batch 'work/replays/<批次>'
~~~

批量汇总要求该批次具备全部 180 份 `verified.json` 且所有运行器指纹一致。只需单案时可直接读该案目录的 `metrics_ch5kernel_carsim.csv`、`scenario.json`、`traj/*.csv`、`run.log` 与 `verified.json`，无须先凑齐整批。新表会标注本机重新运行，端到端耗时和来源不应与原表逐字节比较。

### 6.6 常见故障与检查顺序

| 现象 | 先查什么 | 处理 |
|---|---|---|
| 缺少模型或 `validate()` 断言 | 两阶段 `best_state.pt`、`source_train.sha256`、`cache_manifest.json`、`norm_stats.json` | 从完整备份恢复原字节和相对路径，避免修改换行符 |
| 直接运行 exe 后结果不同 | 是否启用 `RP_MGS_PIPE`、是否有 Python 应答进程 | 使用 `tools/run.py`，不可把外部预测入口当普通离线可执行程序直接套用 |
| 无法运行 `tasklist` 或 cslm | Windows 会话能否查询本机进程，CarSim 授权是否有效 | 在具备进程查询权限的正常用户会话中运行，检查授权管理器。不要修改车模或跳过校验 |
| CMake 找不到头文件、导入库或 ABI 不匹配 | 检查 C/C++ 工具链、acados 的 include/lib 和 CarSim Common 路径 | 对照 [本机环境登记](../docs/environment.json)，优先重建同版工具链，核对 NP=40 和 N=50 |
| 描述不匹配或无新编号 | 是否误用旧 `cpp_port/apps`、旧 `v2_scenarios.cpp` 或其他程序 | 核对 `MANIFEST.json` 与 `--all`，运行编号不能当作派生种子传给入口 |
| 回读或槽校验报错 | `raw5s.npz`、`mgs_steps.csv`、`service.csv`、`run.log` | 先核对 50 ms 序号、25 ms 中间帧、坐标符号、历史长度与目标槽，再检查算法 |
| 控制状态 −100 或 6 | 先看是 `solver_status` 还是 `plan_status` | 求解器 −100 为本帧未求解，规划 6 要结合可行序列与接管核对。不可把所有非零统一算作求解失败 |
| 原始记录中的 `G:\risk` 不存在 | 是否直接启动旧目录的历史审计或图表生成器 | 本版复算按用例名读取 `evidence/CarSim180.zip`。`results_cpp` 内的旧脚本用于追溯，不作为迁移入口 |
| 只拿到 Git 源码 | `tools/verify.py --source` 是否通过 | 可先写论文、做轻量复算。完整闭环还需私有运行附件及车辆软件环境 |

<a id="writing"></a>

## 七　论文撰写和交接检查清单

| 章节 | 建议图表 | 需要避免的表述 |
|---|---|---|
| 第二章 | 坐标与历史差分示意、网络时序与邻车聚合、训练和验证曲线、分时域与高动态分组误差 | 验证误差冒充测试误差，使用覆盖不足的 highD 分组推断所有极端驾驶行为 |
| 第三章 | 双域风险图、六段动作与可行性、纯跟踪与求解审计、CI-7 的首碰时序 | 用老版本的 30 s 单章结果代替最终同源对照，或把未接管前的失效都归于 QP |
| 第四章 | 动力学与约束、合成风险和 CBF、固定参考下的消融、松弛和求解统计 | 由无碰撞推出严格屏障不变性，将固定参考成功等同于具备自主绕行能力 |
| 第五章 | 联合时序、纵向异常与触发、四类预测接入、三臂主表、四格归因、常规逐对变化、端到端时延 | 写成全部增益仅来自 CBF，或声称每组净距都提升 15%、所有时刻硬约束满足 |

- [ ] 文中区分 `THESIS-1.0.1`、历史 P2 和原始本地 Git 提交。引用代码位置时优先给出相对路径、函数和版本号。
- [ ] 每张表写明样本来源、试验数、种子配对方式、计量单位、是否包括失败样本。保留 0 和缺失值的区别。均值变化与逐组百分比不能混用。
- [ ] 主表和消融分别计数。三臂共 180 次，历史复验和本次迁移回归不能重复作为独立样本。固定背景下重复轨迹不等价于独立交通样本。
- [ ] 第五章至少展示 CI-7 的首碰或最近点、BR-02 的控制来源和最近车辆、LC-01 的转角代价、S5 的接管过程。图上标注时间、车宽、参考车道、车体净距及触发时刻。
- [ ] 控制收益按有效样本作对照，并列出故障停车与介入情况。车速提高需结合故障后的静止时间，舒适性同时观察仅成功子集。
- [ ] 若继续研究，另建版本添加独立场景、额外盲测、实车实时性或模型终评。保留原始试验不可覆盖，新增结果独立标明权重、参数、生成器及证据。
