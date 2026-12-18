# 论文最终代码工程 · THESIS-1.0.1

**迁移和长期保存请先读[独立复现与迁移验收](docs/独立复现与迁移验收.md)。** 本机完整版含授权 highD 数据和运行资料，仅供有权限的人员使用。旧版的精简包与分发清单不适用于本版。

[完整交接手册](论文最终代码工程交接手册.md)　·　[Git 提交核验和分发说明](Git提交核验与版本管理.md)　·　[文件指纹](MANIFEST.json)

六维 MGS 在线预测、风险图 MCTS、CBF-MPC 与制动监督的 CarSim 闭环。冻结日期为 2026-12-18。冻结 P2 在 `evidence/P2_frozen.zip` 中另存。主实验由十场景、六编号、三方法共 180 次闭环组成，三方法分别通过 43、53、60 次。

| 章节 | 文档 | 从哪里查起 |
|---|---|---|
| 第二章 | [模型、因果特征与验证](docs/ch2.md) | [训练工程](MGS-Traj-HighD) |
| 第三章 | [风险规划、跟踪与数值公平性](docs/ch3.md) | [规划控制源码](final/experiments/cpp_port/src) |
| 第四章 | [车辆模型、风险屏障与安全控制](docs/ch4.md) | [符号模型](final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m) |
| 第五章 | [联合接入、消融与十场景结论](docs/ch5.md) | [三章主表](final/experiments/results_cpp/chapters_qp_1218/三章对照主表.csv) · [逐次明细](final/experiments/results_cpp/chapters_qp_1218/三章逐次明细.csv) |
| 复现 | [环境、命令、排错](docs/replay.md) | [本机闭环回归](docs/regression.json) |

## 先复算主表

在工程根目录使用 Python 3.8 和 NumPy 1.20.1。源码包即可执行。

~~~powershell
python -B -X utf8 tools/verify.py --source
python -B -X utf8 tools/reproduce.py
~~~

## 再验证车辆闭环

本机完整目录已含发布程序。只有显式附加 `--simulate` 才会运行 CarSim。需有有效授权、匹配的 DLL、数据区及 Python 环境。

~~~powershell
python -B -X utf8 tools/verify.py --runtime
python -B -X utf8 tools/run.py --all --model
python -B -X utf8 tools/run.py CI-7 1 joint_k2 --simulate
~~~

本地完整交付还包含 `evidence/CarSim180.zip`，可用 `python -B -X utf8 tools/reproduce.py --raw` 逐次复核。新增输出只写入 `work/`。从源码重新编译时使用 `tools/build.py` 与 `tools/run.py --all --rebuilt`。原 `results_cpp` 目录里保留的历史入口引用旧档案路径，请按本版 [复现说明](docs/replay.md) 执行。

本版包含 [highD 训练与验证资料](docs/mgs_replay.md)、[历史消融证据](docs/studies.md)、[旧车模源文件说明](docs/legacy_model.md)以及 acados、HPIPM、BLASFEO 的编译依赖。仍需另装 Python、编译工具链及获授权的 CarSim 2020.0。请勿将完整目录上传至公开站点。

