[返回完整手册](../论文最终代码工程交接手册.md) · [工程首页](../README.md)

<a id="chapter2"></a>

## 第二章　highD 六维因果轨迹预测

本次使用 **MGS-Traj-HighD 的 `hd_causal_v1_s42` 单模态模型**。训练种子为 42。输入使用截至当前时刻的 3 s 观测，输出未来 5 s 的 25 个位置。预测阶段第 147 轮入选，9,165 个验证窗上的 3 s 前缀逐坐标 RMSE 为 **0.13430 m**，5 s 为 **0.40903 m**。本批有独立的 9,440 个留出测试窗，但归档中没有正式终评记录。下文精度均按验证集报告，不能写成测试集结果。

### 模型与证据位置

| 用途 | 入口与查证材料 |
|---|---|
| 正式运行 | [默认配置](../MGS-Traj-HighD/config_hd.yaml)、[配置校验与路径解析，第 35–87 行](../MGS-Traj-HighD/config.py#L35)、[数据构建](../MGS-Traj-HighD/build_data.py)、[两阶段训练及终评，第 12–53 行](../MGS-Traj-HighD/train.py#L12) |
| 数据来源 | [180 个原始 CSV 的 SHA-256](../MGS-Traj-HighD/runs/hd_causal_v1_s42/evidence/raw_sha256.json)、[录制划分](../MGS-Traj-HighD/runs/hd_causal_v1_s42/evidence/split.json)、[缓存清单](../MGS-Traj-HighD/runs/hd_causal_v1_s42/cache/cache_manifest.json)、[训练历史统计量](../MGS-Traj-HighD/runs/hd_causal_v1_s42/cache/pred/norm_stats.json) |
| 重构预训练 | [重构最佳权重](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/rebuild/best_state.pt)、[选择记录](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/rebuild/best.json)、[重载验证](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/rebuild/completed.json)、[末轮](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/rebuild/epoch_070.json) |
| 预测与部署 | [预测最佳权重](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/best_state.pt)、[选择记录](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/best.json)、[实际配置](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/config_resolved.yaml)、[运行环境和迁移记录](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/inputs.json)、[重载验证](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/completed.json)、[末轮](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/epoch_150.json) |
| 精度复核 | [全量及分组指标](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/val/summary.json)、[首点异常清单](../MGS-Traj-HighD/runs/hd_causal_v1_s42/logs/pred/val/anomalies.csv)、[Windows CPU 对齐记录](../final/experiments/results_cpp/mgs_hd_causal_v1_s42/offline/alignment.json) |

[训练源码指纹](../MGS-Traj-HighD/runs/hd_causal_v1_s42/evidence/source_train.sha256)列出的 27 个文件均按相对路径和原字节保留。正式预测权重 SHA-256 为 `0e985307f7bcb2bca7fc48a338af2ef3b1c9ba5474b58d885860b7ad3d397dd4`。运行目录的 `cache` 下仅保留清单和归一化 JSON，二者均参与在线载入校验。原始 CSV、逐窗数据、训练缓存和恢复记录分别放在工程内的三个 highD 压缩包中，见[第二章验证与训练备份](mgs_replay.md)。

### 数据时序与因果检查

1. **划分和采样。** 每个录制使用 `tracks`、`tracksMeta`、`recordingMeta` 三份 CSV。[按地点内的录制编号划分，第 46–89 行](../MGS-Traj-HighD/highd/my_highd.py#L46)，验证录制为 02、05、09、23、56、59，测试为 03、06、10、24、57、60，余下 48 份训练。三组覆盖相同六个地点。[完整数据核查](../MGS-Traj-HighD/runs/hd_causal_v1_s42/evidence/data_checks.json)记录三组的录制、目标车辆键、含邻车车辆键和窗口键均无交集。训练、验证、测试分别为 125,566、9,165、9,440 窗。这一划分检验同地点不同录制的表现，跨地点泛化仍需另测。
2. **时间轴。** [建窗代码，第 174–192 行](../MGS-Traj-HighD/highd/my_highd.py#L174)在连续 25 Hz 轨迹上取 201 帧，步长 200 帧，断帧处重开。令 `f` 为最后观测帧。`f−75` 即 −3.0 s 的速度供首点差分，`f−70,f−65,…,f` 为 −2.8 至 0 s 的 15 个输入点。未来标签为 `f+5,f+10,…,f+125`，即 +0.2 至 +5.0 s。当前点属于历史。模型首个输出不是当前点，未来第 15 个点恰为 +3.0 s。
3. **六维物理量。** [中心和差分，第 20–50 行](../MGS-Traj-HighD/highd/causal_features.py#L20)用包围框左上角加半个长宽得到车辆中心。全场位置减目标车在 `f` 的中心，保留 highD 世界轴及两个行车方向。通道依次为相对中心位置 `x,y`、世界系 `vx,vy` 和 `ax,ay`，单位为 m、m/s、m/s²。速度取数据集已有速度，加速度用 `[v(t)−v(t−0.2)]/0.2`，没有读下一时刻速度。
4. **邻车和缺失。** [历史截取与排序，第 70–138 行](../MGS-Traj-HighD/highd/causal_features.py#L70)仅在 `f−70` 至 `f` 统计八类邻接关系。同一区域至少出现 25 帧，按区域、出现次数降序、最近共同帧纵向距离、车辆 ID 排序，去重后最多取 10 辆。按目标车绝对帧对齐，只取截至 `f` 的最近连续片段，缺少前置速度的点也视为缺失。输入为 `[B,11,15,6]`，槽 0 为目标车，布尔掩码 `[B,11,15]` 中 `True` 表示缺测。
5. **统计和标签隔离。** [第 92–135 行](../MGS-Traj-HighD/highd/my_highd.py#L92)仅用训练集 8,969,917 个有效历史点，双精度计算总体均值和标准差，转为 float32 后按通道进行 Z 标准化，缺测填零。位置、速度、加速度标准差分别约为 `(64.58856,2.86314)`、`(27.65980,0.16242)`、`(0.31734,0.09438)`。[缓存写入，第 244–307 行](../MGS-Traj-HighD/highd/my_highd.py#L244)只给目标槽写入未来位置。预测缓存的 40 步含 15 步历史与 25 步监督标签，[训练前向，第 24–29 行](../MGS-Traj-HighD/model/pred_trainer.py#L24)只向网络传前 15 步，重构缓存也只含历史。

旧版排查发现原点索引未随窗口起点平移，有些窗口引用了末次观测后的坐标，旧邻车筛选也多看 4 个原生帧。本版本从头训练，将原点和筛选上限都固定到 `f`。[未来扰动测试，第 47–63 行](../MGS-Traj-HighD/tests/test_highd_causal.py#L47)比较只保留历史、保留完整轨迹、改变未来坐标及关系 ID 三种输入，要求历史、掩码、原点和邻车选择完全一致。整理时重新执行该文件的 5 项测试，全部通过。[原服务器专项记录](../MGS-Traj-HighD/runs/hd_causal_v1_s42/evidence/tests_highd.log)共 34 项通过。这些检查覆盖本工程的取帧和输入处理，未核查 highD 发布方生成速度或关系字段时采用的上游平滑流程。构造完整窗口也要求后续 5 s 真值齐全，因此验证分母不包含轨迹提前结束的车辆窗口。

### 两阶段模型、参数和训练结果

[共享编码器，第 12–71 行](../MGS-Traj-HighD/model/utils/encoder.py#L12)将每辆车每个时刻的 6 维量线性映射到 256 维，加可学习时间位置编码。2 层时间自注意力在各车历史内建模，1 层[带掩码的聚合，第 24–78 行](../MGS-Traj-HighD/model/utils/model_utils.py#L24)利用有效点特征和时间最大池化生成车辆表征，3 层车间自注意力完成交互。每层 8 个注意力头，最大丢弃概率 0.2。主线不使用地图车道分支或多模态候选。

- **重构。** [双任务网络，第 32–75 行](../MGS-Traj-HighD/model/rebuild_model.py#L32)从随机初始化开始。仅完整的历史车辆参与监督。[掩码生成，第 241–282 行](../MGS-Traj-HighD/model/utils/model_utils.py#L241)使 RTR 随机遮掉 `int(15×0.5)=7` 个点，验证按种子、录制、车辆和帧固定随机选择。STR 遮掉末尾 `int(15×0.6)=9` 个点，结合车间交互重建。人工遮挡与采集缺测分开处理。[两项位置 L1](../MGS-Traj-HighD/model/rebuild_trainer.py#L15)等权相加，运动学损失与动态权重关闭。实跑 70 轮，第 69 轮最优，重载后 RTR 为 0.00456901、STR 为 0.00399398、合计 0.00856299，均为标准化空间的损失。
- **预测。** [严格迁移，第 69–99 行](../MGS-Traj-HighD/model/pred_model.py#L69)复制 `ts_net`、`agg_net`、`social_net` 的参数及缓冲区，共 2,731,392 个可训练参数。新建[预测头，第 39–53 行](../MGS-Traj-HighD/model/utils/decoder.py#L39)，输入目标槽特征，按 `256→512→256→50` 一次输出 25 个二维位置 Z 分数。全模型 3,007,154 个参数。位置按 `世界坐标 = Z × pos_std + pos_mean + 当前目标中心` 直接解码，不作位移累加。
- **损失和选模。** [主线损失，第 29–45 行](../MGS-Traj-HighD/model/utils/trainer_utils.py#L29)为全部 25 个点和两坐标的平均绝对 Z 分数误差。等米误差下，横向损失贡献约为纵向的 22.56 倍，来自两轴标准差之比。未使用米制加权、近端附加项或动态重采样。[验证排序，第 31–37 行](../MGS-Traj-HighD/model/pred_trainer.py#L31)依次最小化原生 5 Hz 的 3 s 前缀逐坐标 RMSE、首点欧氏误差 p99、5 s FDE。实跑 150 轮，第 147 轮最优，重载后验证损失 0.02023158。3 s 在此用于选模，5 s 全长参与训练。
- **优化。** [训练循环，第 35–76 行](../MGS-Traj-HighD/model/highd_trainer.py#L35)两阶段均为单卡 FP32、批量 128、加载进程数 0、AdamW，基准学习率 0.00005，权重衰减 0.0002，预热 2 轮后按轮余弦衰减，早停耐心 20 轮。训练每轮 981 批，验证 72 批，保留最后 77 窗。运行保存随机数和采样器状态，关闭 TF32、AMP 与 cuDNN benchmark。记录中全局确定性算法开关未开启，跨硬件复训不保证权重逐字节相同。

### 验证精度及可引用范围

[指标实现，第 48–82、108–147 行](../MGS-Traj-HighD/metric/highd.py#L48)从同一目标中心起算，匀速对照 CV 沿当前实测世界速度外推。对于截至 T 的 `N` 个窗口、各 `H` 个预测点，逐坐标 RMSE 为 `√[Σ(ex²+ey²)/(2NH)]`。ADE 为全部点欧氏误差均值，FDE 只平均末点欧氏误差。下表单位均为 m，原生 5 Hz 前缀不含当前点。

| 预测时长 | MGS RMSE | CV RMSE | MGS 纵向 RMSE | MGS 横向 RMSE | MGS ADE | CV ADE | MGS FDE | CV FDE |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.2 s | 0.04006 | 0.01765 | 0.05641 | 0.00529 | 0.03522 | 0.01882 | 0.03522 | 0.01882 |
| 1 s | 0.05290 | 0.06676 | 0.07417 | 0.00974 | 0.04654 | 0.06045 | 0.05854 | 0.11989 |
| 2 s | 0.07650 | 0.21385 | 0.10115 | 0.03839 | 0.06734 | 0.17721 | 0.11961 | 0.43627 |
| 3 s | 0.13430 | 0.44408 | 0.16844 | 0.08774 | 0.11483 | 0.35868 | 0.28378 | 0.93403 |
| 4 s | 0.24557 | 0.74564 | 0.31410 | 0.14817 | 0.19504 | 0.59709 | 0.54927 | 1.58422 |
| 5 s | 0.40903 | 1.11113 | 0.53736 | 0.21414 | 0.30724 | 0.88687 | 0.90698 | 2.37054 |

与 CV 相比，3 s 和 5 s 前缀 RMSE 分别降低 69.76% 和 63.19%。**首个 0.2 s 点由 CV 占优**，MGS 与 CV 首点欧氏误差 p99 分别为 0.21661 和 0.07416 m。模型首点最大误差 1.03398 m，没有首点超过 5 m 或纵向反向的记录。

[分组规则，第 10–38 行](../MGS-Traj-HighD/metric/highd.py#L10)以历史峰值 `|ax|≥1.5 m/s²`、`|ay|≥0.5 m/s²`、`|vy|≥0.5 m/s` 任一成立为高动态。验证集中常规 8,440 窗、高动态 725 窗，MGS 的 3 s RMSE 分别为 0.11482、0.27299 m。制动组仅 23 窗，当前速度低于 10 m/s 的组为 0 窗，分组可重叠。[训练历史实测峰值](../MGS-Traj-HighD/runs/hd_causal_v1_s42/evidence/check_full.json)为 `|vy|=2.44 m/s`、`|ax|=5.25 m/s²`、`|ay|=1.80 m/s²`。这些覆盖范围不足以单独支持 CarSim 极限切入、急刹和低速稳定性结论。

### 在线接口及本次归档验证

- [CPU 载入，第 21–71 行](../final/experiments/results_cpp/mgs_hd_causal_v1_s42/mgs_model.py#L21)核对两阶段权重、划分、统计量和源码指纹，禁用额外预训练加载，严格恢复预测网络。保留当前目录层级。可从交接包根目录执行 `python -B final/experiments/results_cpp/mgs_hd_causal_v1_s42/mgs_model.py`。已验证可载入 69 个状态项并完成前向，该命令使用合成输入。
- 迁移后通过 `tools/validate_mgs.py --full` 从 `evidence/highd_validation.zip` 读取全部 9,165 个验证窗，CPU 的在线和完整两条前向路径均得到 3 s、5 s 逐坐标 RMSE 约 0.13430、0.40903 m。相较服务器归档预测的最大单轴位置差约 0.139 mm。详见[验证记录](mgs_verified.json)。
- [在线服务，第 44–112 行](../final/experiments/results_cpp/mgs_hd_causal_v1_s42/stream.py#L44)每 50 ms 接收当前观测，缓存含当前点的 61 帧，每 4 帧采样一次，得到 16 个速度点和 15 个六维历史点。邻车门槛对应 20 帧。CarSim 正向道路横轴与 highD 对齐时对横向位置、速度、加速度同步变号，输出再转回世界系。目标历史未满 3 s 时使用匀速预测。
- **保留完整 5 s 输出，不能先截到 3.0 s。** [插值函数，第 35–45 行](../MGS-Traj-HighD/deployment/highd_io.py#L35)和 [C++ 对齐，第 20–45 行](../final/experiments/cpp_port/apps/mgs_packet.hpp#L20)以当前实测位置为锚点，P2 使用 +0.05 至 +3.05 s 的 61 个点。最后一点需要 +3.0 与 +3.2 s 按 0.75 和 0.25 插值。[控制器读回，第 120–148 行](../final/experiments/cpp_port/apps/mgs_pipe.hpp#L120)另检查 P1 的 51 点。以 25 Hz 真值插值到 50 ms 网格后，MGS 在 1.25 s 和 3.05 s 的前缀 RMSE 为 0.05002 和 0.12841 m，与原生 5 Hz 分开报告。
- 第二章的精度对应纯网络输出。第五章的[横向触发与纵向修正](../final/experiments/results_cpp/mgs_adaptive_s42/ablate.py#L19)位于预测之后，未参与第二章训练、选模或上述指标统计。

### 从授权数据复现训练与独立终评

服务器实测环境为 Python 3.10.19、PyTorch 2.0.0+cu118、CUDA 11.8、cuDNN 8700、RTX 4090、NumPy 1.26.4、pandas 2.2.3、PyYAML 6.0.2。按[依赖清单](../MGS-Traj-HighD/requirements-highd.txt)配置独立环境，使用与驱动相容的 PyTorch。Windows 的旧版 CPU 环境仅验证了上述推理流程。训练代码使用 `weights_only=True` 和较新的路径 API。

原训练命令为 `python train.py --config config_hd.yaml all`。原路径已有冻结日志，缓存仅保留部署必需项。复训时须将 `data_dir`、`log_dir`、`split_file` 一起改到新位置。[构建器，第 309–319 行](../MGS-Traj-HighD/highd/my_highd.py#L309)会对非空缓存进行全量文件校验，[训练器，第 35–42 行](../MGS-Traj-HighD/model/highd_trainer.py#L35)也会拒绝覆盖旧结果。以下示例从交接包根目录启动，在 `work/highd_s42` 写入新配置和结果。将 `HIGHD_ROOT` 指向包含 `data/01_tracks.csv` 等文件的上级目录。 第一次使用时，先在交接包根目录执行 `python -B -X utf8 tools/prepare_highd.py --extract`。下方命令另建 `work/highd_s42` 训练，不覆盖恢复目录中的资料。

```bash
cd MGS-Traj-HighD
export HIGHD_ROOT="$(cd ../work/highd_reproduction/highD && pwd)"
export MGS_PYTHON="$(command -v python)"
python -B -m unittest discover -s tests -p 'test_highd_causal.py' -v
python -B - <<'PY'
import os, yaml
from pathlib import Path
cfg = yaml.safe_load(Path("config_hd.yaml").read_text(encoding="utf-8"))
out = Path("../work/highd_s42").resolve()
out.mkdir(parents=True, exist_ok=True)
cfg["common"].update(raw_data_dir=str(Path(os.environ["HIGHD_ROOT"]).resolve()),
                     data_dir=str(out/"cache"), log_dir=str(out/"logs"),
                     split_file=str(out/"evidence/split.json"))
with (out/"config.yaml").open("x", encoding="utf-8") as f:
    yaml.safe_dump(cfg, f, sort_keys=False)
PY
RUN=../work/highd_s42
CFG="$RUN/config.yaml"
python -B build_data.py --config "$CFG"
python -B check_highd.py --config "$CFG"
bash run_highd.sh all --config "$CFG"
```

- 正式训练前可分别在构建、检查和训练三条命令后加 `--smoke`，仅用 01、02 各至多 513 窗，批量 16，每阶段 2 轮，隔离写入 `smoke`。正式运行需去掉该标志重新构建。核对 `evidence/raw_sha256.json`、`evidence/split.json` 和 `cache/pred/norm_stats.json` 与归档的对应内容。只读取可信的本地构建缓存。[检查入口](../MGS-Traj-HighD/check_highd.py)只对训练和验证缓存做一致性与随机初始化前向检查。
- [启动脚本](../MGS-Traj-HighD/run_highd.sh)保留已有 CUDA 设备选择。分段执行时先运行 `bash run_highd.sh rebuild --config "$CFG"`，再运行 `bash run_highd.sh pred --config "$CFG" --pretrained "$RUN/logs/rebuild/best_state.pt"`。单独运行 `pred` 且未指定权重会从随机初始化开始。使用 `all` 中断后，按实际阶段运行 `bash run_highd.sh all --config "$CFG" --resume "$RUN/logs/pred/resume_last.pt"`，重构阶段将路径中的 `pred` 改为 `rebuild`。[恢复逻辑，第 79–103 行](../MGS-Traj-HighD/model/highd_trainer.py#L79)只接受本次同一阶段的恢复包。
- [选模及重载，第 178–203 行](../MGS-Traj-HighD/model/highd_trainer.py#L178)完成后，核对两阶段 `best.json`、`completed.json` 与权重哈希，再决定是否开展独立终评。训练不会自动测试。冻结选择后，对此次新运行执行 `bash run_highd.sh test --config "$CFG" --checkpoint "$RUN/logs/pred/best_state.pt"`。[终评入口，第 39–110 行](../MGS-Traj-HighD/model/pred_trainer.py#L39)核验配置、完成状态、权重和缓存，随后生成 `evaluation/val`、`evaluation/test` 及 [CPU 导出包](../MGS-Traj-HighD/highd_export.py#L115)。导出完成后可在其 `export` 目录内运行 `python -I -B evaluate_reference.py`。
- [路径和指纹检查，第 165–173 行](../MGS-Traj-HighD/model/highd_runtime.py#L165)会核对服务器绝对路径和完整缓存哈希。保留归档中的原路径是为了核对来源。将旧 `best_state.pt` 直接移到新训练目录，或仅修改 `best.json`，均不能复现原终评条件。若要对归档第 147 轮权重做正式终评，应在与训练记录匹配的环境和路径中恢复原完整缓存及日志。
