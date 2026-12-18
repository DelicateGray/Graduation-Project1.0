# 第二章验证复算与训练备份

**在交接目录内即可重算 9,165 个验证窗，不需要原工程、原始 CSV、CarSim 或 GPU。** 验证数据和训练备份由本机私下保管，均含 highD 数据或其衍生材料，不随公开源码分发。精度口径见[第二章说明](ch2.md)。这里复算的是选模使用的验证集，不能将任何一项写成 9,440 窗留出测试成绩。

## 验证步骤

[验证脚本](../tools/validate_mgs.py)按脚本位置查找工程根目录。以下示例均从工程根目录执行。保留默认的 Python 断言，避免使用 `-O`。

```powershell
python -I -B -X utf8 tools/validate_mgs.py --archive-only
python -I -B -X utf8 tools/validate_mgs.py
python -I -B -X utf8 tools/validate_mgs.py --full
```

| 模式 | 所需材料 | 实际计算 |
|---|---|---|
| `--archive-only` | 源码层、`evidence/highd_validation.zip`、NumPy | 复算服务器归档预测、匀速 CV、20 个分组和 RTR、STR 重构损失，不运行神经网络 |
| 默认 | 上述材料、两份运行权重、PyTorch、PyYAML、pandas | 先做归档复核，再以跳过全空邻车槽的在线网络路径进行 9,165 窗 CPU 前向 |
| `--full` | 与默认模式相同 | 另做保留全部车槽的完整前向，并对两个重构任务重新生成验证掩码与输出 |

[本机环境](environment.json)为 Python 3.8.8、NumPy 1.20.1、PyTorch 1.10.0、PyYAML 5.4.1 和 pandas 1.2.4。预测和重构都使用 CPU，默认 3 线程，批量 32。预测环节验证的是神经网络与轨迹插值，未调用第五章的修正逻辑。每次成功后仅写入 `work/highd_validation/<独立编号>/validation.json`，终端打印绝对路径。文件含 `prediction.model`、`prediction.cv`、`prediction.groups`、`rebuild`，按模式另有 `compact`、`dense`、`rebuild_cpu_max_axis_m`。不会改写任何训练日志或 [CPU 对齐原记录](../final/experiments/results_cpp/mgs_hd_causal_v1_s42/offline/alignment.json)。

## 验证材料和判据

验证附件 `evidence/highd_validation.zip` 含 5 个文件，压缩后 51,576,673 字节，SHA-256 为 `bcaebe21ef41679f851f6f87c820c86121ab7e08bed7f35e28b93b2c7b691cfa`。保持 ZIP 原字节，无需解压。程序只读此附件，不读取训练备份。除验证索引外，四个数组文件均逐字节复制自原正式运行。

| 压缩包内路径 | 字节数 | 用途 |
|---|---:|---|
| `cache/validation_index.csv` | 529,180 | 从完整 `sample_index.csv` 按原始行和顺序提取表头及全部 `val` 行，核对录制、车辆、时间、原点和邻车数量 |
| `cache/pred/val_history.npy` | 36,293,528 | 归一化前的 11 槽、15 时刻、6 通道实测历史 |
| `cache/pred/val_future.npy` | 9,165,128 | 25 Hz 原生的 125 个相对未来中心，只作评分与标签核对 |
| `logs/pred/val/windows.npz` | 44,592,991 | 掩码、样本键、当前中心、归档预测、真值、CV 和 61 点规划器轨迹 |
| `logs/rebuild/val/reconstruction.npz` | 23,682,909 | 监督车槽、遮挡时刻、两任务世界系输出与重构目标 |

[读取和对齐](../tools/validate_mgs.py#L59)先核对附件及各文件指纹，使用 `allow_pickle=False` 读取 NumPy 数组。验证录制仅有 02、05、09、23、56、59，共 574,166 个有效历史点。25 Hz 真值每五帧取一个点构造原生 5 Hz 标签，另外以当前中心为锚点独立插值到 50 ms。预测也从当前中心插值，保留全长并核对 61 个规划器时刻。匀速对照由目标末次实测速度独立重算。

[预测复算](../tools/validate_mgs.py#L116)调用原始[指标实现](../MGS-Traj-HighD/metric/highd.py#L48)，对 5 Hz、50 ms 的两种结果、首点分位数、异常计数和分组逐项核对，并用直接求和独立验证六个 5 Hz 时域的 RMSE、两轴 RMSE、ADE 和 FDE。与[服务器验证汇总](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/val/summary.json)的绝对差须小于 `1e-9`。[重构复算](../tools/validate_mgs.py#L153)检查两任务均只监督 32,661 个完整车辆历史，按遮挡时刻回查原始输入。位置误差分轴除以训练集位置标准差，分别计算 RTR 和 STR 的平均绝对 Z 分数误差，最后求和。

运行权重为第 69 轮[重构网络](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/rebuild/best.json)与第 147 轮[预测网络](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/best.json)。脚本核验权重摘要后使用[受限张量读取器](../final/experiments/results_cpp/mgs_hd_causal_v1_s42/mgs_model.py#L42)，不调用训练数据的 pickle 加载路径。[前向检查](../tools/validate_mgs.py#L177)要求位置及规划器网格最大单轴差不超过 1 mm，预测 Z 分数最大差不超过 `1e-4`，3 s RMSE 与选模值相差小于 `1e-5` m。重构还要求监督车槽与遮挡时刻完全一致。版本变化引起的随机序列差异会单独报错。

## 本机复核

| 检查 | 全量结果 |
|---|---|
| 归档预测与 CV | 3 s 前缀逐坐标 RMSE 为 0.13429774 / 0.44407822 m，5 s 为 0.40902994 / 1.11113495 m，全部分组通过 |
| 归档重构 | RTR 为 0.0045690073，STR 为 0.0039939826，总损失 0.0085629899 |
| 在线网络路径 | 3 s / 5 s RMSE 为 0.13429773 / 0.40902996 m，最大单轴位置差 0.13859 mm，规划器网格最大单轴差 0.07700 mm |
| 预测完整车槽路径 | 3 s / 5 s RMSE 为 0.13429773 / 0.40902998 m，最大单轴位置差 0.13859 mm，规划器网格最大单轴差 0.07700 mm |
| 重构网络前向 | 监督车槽及遮挡时刻完全相同，RTR、STR 最大单轴位置差分别为 0.09239 mm、0.21559 mm |

另以 [在线载入函数](../tools/run.py#L38) 在独立 Python 进程中连续送入 61 帧合成观测。4 个有效车槽前 60 帧均请求匀速外推，第 61 帧均生成有限的 25 点神经网络预测。第 3 槽无车，始终标记为空。该检查没有加载 CarSim 或访问原工程。

## 完整正式训练备份

`evidence/highd_training_backup.zip` 仅作本机私有灾备。压缩后 480,159,261 字节，解压后 2,464,149,798 字节，SHA-256 为 `a3f9fa217021c31d61ae14aa93bac08b04ba1ac64ca0428ae63db85a1be077d1`。保留 `runs/hd_causal_v1_s42/` 原路径与文件字节，排除 `smoke/` 小试目录和 `__pycache__/`。正式证据目录中保留原先记录小试检查的几份文本。全部 278 个成员均已逐一读回复核，另核对[缓存清单](../MGS-Traj-HighD/runs/hd_causal_v1_s42/cache/cache_manifest.json)的 16 个文件指纹。备份涉及留出标签的操作仅为字节复制与哈希校验，没有加载其中的 pickle 或计算测试集指标。

- **可恢复内容。** 训练、验证和测试缓存及索引，正式阶段的配置、完整 70 轮重构与 150 轮预测逐轮记录，两个最优权重和两个末轮恢复包，验证逐窗输出、构建和环境记录。原 `HANDOFF_RESULT.md` 描述启动训练之前的准备状态。实际完成情况以 `logs/rebuild/completed.json` 和 `logs/pred/completed.json` 为准。
- **恢复位置。** 先核验压缩包摘要，在独立空目录恢复与此交接包相同版本的 `MGS-Traj-HighD` 源码，将备份解压到该副本的项目根目录，使日志位于 `MGS-Traj-HighD/runs/hd_causal_v1_s42/logs`。避免向正在使用的交接目录直接解压。只在可信来源和指纹均确认后，才可按原训练环境读取训练缓存。
- **恢复限制。** 训练备份与原始数据分开存放。授权原始数据位于本工程 `evidence/highd_source.zip`。在工程根目录执行 `python -B -X utf8 tools/prepare_highd.py --extract` 可逐一核验并恢复 180 个 CSV。服务器 Python 环境与 GPU 驱动需单独安装。[权重核验](../MGS-Traj-HighD/model/highd_runtime.py#L165)、[断点恢复](../MGS-Traj-HighD/model/highd_trainer.py#L79)与[正式终评](../MGS-Traj-HighD/model/pred_trainer.py#L39)锁定配置、源码、数据和路径。原项目绝对路径为 `/home/wyf/MGS-Traj-HighD`，原数据根目录为 `/data/wyf/highD`。异机恢复原训练状态需重现登记的路径、依赖和指纹。两阶段均已跑满轮数，末轮恢复包不能还原任意中间轮的优化器与随机数状态。独立复训请使用[新目录与新配置](ch2.md)，无需操作此备份。
