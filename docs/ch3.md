[返回完整手册](../论文最终代码工程交接手册.md) · [工程首页](../README.md)

<a id="chapter3"></a>

## 第三章　基于预测风险图与蒙特卡洛树搜索的长时域运动规划

### 3.1 本章任务与可引用的证据

第三章要解决的是**如何在同一批周车预测上选择未来 3 s 的纵横向动作，并交付可跟踪的参考轨迹**。规划器用时间对齐的二维风险图评价前方交通，以同步后车风险约束换道，以有向车身矩形检查预测碰撞和道路边界。UCT 先提供候选序列，随后以分支定界搜索核验六段离散动作。下层保留跟踪 MPC、道路和轮胎约束以及基础制动监督，用于评价规划在整车闭环中的表现。

本章与第五章共用风险 MCTS。第五章增加了 K2 屏障及相关监督策略。第四章单独采用车道参考。三章的比较可以回答闭环配置差异，单独检验风险图或树搜索的贡献还需规划器对照。

| 论文中要回答的问题 | 证据与范围 | 推荐用法 |
|---|---|---|
| 定版第三章在指定场景能否跑通 | [三章逐次明细](../final/experiments/results_cpp/chapters_qp_1218/三章逐次明细.csv)筛选“第三章单独”，10 场景各 6 次，共 60 次 | 正文主表取这 60 次。第五章复用这些记录进行同种子比较，只计一次 |
| 统一 QP 数值设置有何影响 | [新旧第三章逐对数据](../final/experiments/results_cpp/chapters_qp_1218/常规及其余场景第三章新旧逐对.csv)和[汇总](../final/experiments/results_cpp/chapters_qp_1218/常规及其余场景第三章新旧汇总.csv) | 同一六维预测方案、同一初始条件的 60 对。旧第三章只作数值影响对照 |
| MCTS 与 DP、IDM–MOBIL、Frenet 在本章原有试验中表现如何 | [历史 30 s CarSim 表](../final/experiments/results_cpp/defense_ppt30_20261203/第三章30秒实验数据表.md)，含 `v2ch3` 和 `v2base` 两批 | 标出日期、预测来源和参数版本。它们是独立的研究问题，两批有重叠输入，均不计入定版样本量 |
| 风险图、时间核、后车处理是否真的改变决策 | [同帧复算](../final/experiments/results_cpp/ch3_time_kernel_scale_20261204/时空一致项对MCTS的影响.md)、[前瞻与消融诊断](../final/experiments/results_cpp/ch3_lookahead_l0l1_20261208/MCTS前瞻性参数诊断.md) | 分开标注固定状态的离线搜索、Bicycle 闭环和 CarSim 闭环。不能把三种统计对象相加 |

**版本边界。** 当前引用的是 `chapters_qp_1218` 的控制器及三章配对表。12 月 16 日冻结 P2 的 90 次运行使用另一套预测输入。后来接入六维 MGS 的首批六种子第三章仍沿用原控制器。12 月 18 日修正的是跟踪 MPC 数值路径。三者中规划主线保持不变，控制器数值行为和预测输入需分别登记。文件名中的 `CH5_*_ch3only_*` 是跨章组装入口，判定第三章看 `method=ch3only`、`planner_mode=0`、`controller_mask=1`。代码定义见 [risk_planner_api.h 第 205–218 行](../final/experiments/cpp_port/include/risk_planner_api.h#L205)，运行实值见 [cases.json 首例](../final/experiments/results_cpp/chapters_qp_1218/cases.json#L2)。

### 3.2 数据流、时间轴与复现参数

[planner_core.cpp 第 314–380 行](../final/experiments/cpp_port/src/planner_core.cpp#L314)的 `rp_step` 在控制时刻依次更新预测、按需重规划、调用控制器。首次进入、0.5 s 栅格跨越或仿真时间回退时刷新计划，其余控制帧持有最近一条计划，按真实已过时间取参考。应急计划也会被保留到下一个规划时刻。三条时间轴为

| 对象 | 采样与长度 | 对应实现 |
|---|---|---|
| MGS 外部预测 | 每 50 ms 取得一次新观测。3 s 历史，模型输出 25 个间隔 0.2 s 的未来点至 5 s。有效槽位保留当前实测锚点并重采样到 0、0.05、…、3.05 s，共 62 点 | [线性重采样](../final/experiments/cpp_port/apps/mgs_packet.hpp#L20)、[预测接口及刷新](../final/experiments/cpp_port/src/predictor.cpp#L154)、[外部包解析](../final/experiments/cpp_port/src/predictor.cpp#L334) |
| 规划缓存与规划参考 | 内部 `p2` 存未来 0.05 至 3.05 s 的 61 点，`p2_cur` 单独存锚点。规划器按缓存年龄平移，重构当前至 3.00 s 的 61 点，首点直接用实测位置 | [predictor.cpp 第 260–303 行](../final/experiments/cpp_port/src/predictor.cpp#L260)、[long_horizon_planner.cpp 第 231–273 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L231) |
| 跟踪 MPC | 每 25 ms 求控制。`p1` 取当前至 1.25 s 的 51 个节点，首点用实测值。参考按 `当前时刻−计划发布时间+k×0.025 s` 插值，航向先展开 | [mpc_controller.cpp 第 798–839 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L798)、[生成求解器维度](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.h#L41) |

`p1`、`p2` 是预测数组，和冻结版名称 P2 含义不同。直接把 5 s 轨迹截到 3 s 会缺少缓存末点。保留当前锚点和 3.05 s 的端点，可避免插值时无意外推。当前三章均为 `RP_PRED_EXTERNAL`，`scheduled_oracle=false`、`oracle_fill=false`，由实时观测生成各自的预测。历史不足时先采用匀速，历史充足后用六维 MGS，只在横向活动且纵向输出异常时修正纵向，保留横向。低速修正分支关闭。外部预测标记无效、点数不足 2 或时间间隔非正时，预测器有匀速后备路径。帧头、序号、时标或槽协议异常会在管道层报错。当前第三章共 93,072 条网络轨迹，4,170 条触发修正，11,520 条为未满历史包，网络无效回退为 0。[重采样最大误差](../final/experiments/results_cpp/chapters_qp_1218/三章逐次明细.csv)约 $1.14\times10^{-13}$ m，衡量的是接口对齐误差，预测精度需另与未来真值比较。统计见[逐次求解及预测审计](../final/experiments/results_cpp/chapters_qp_1218/求解器逐次审计.csv)。

**下表为定版参数。** [planner_core.cpp 第 165–261 行](../final/experiments/cpp_port/src/planner_core.cpp#L165)定义初值，[第 32–60 行](../final/experiments/cpp_port/src/planner_core.cpp#L32)校验时域整数关系和代价符号。通用默认配置初始含 CBF 和内置 LSTM，实际运行参数须以用例覆盖后的记录为准。

| 参数 | 数值 | 含义 |
|---|---|---|
| `plan.T, dt, N, period, stage_T, substeps` | 3 s，0.05 s，61，0.5 s，0.5 s，10 | 六段各 10 个积分子步，根点只计一次 |
| 车道宽、道路半宽、参考横偏 | 3.5、5.25、0 m | 三车道直路，左正右负，参考车道为中道 |
| 自车长宽、质心至前后轴、轮半径 | 4.69 × 1.85 m，1.05 / 1.61 m，0.325 m | 自车外形与运动模型参数，周车尺寸按槽位读取 |
| 初速、期望速度、附着系数、安全级别 | 60 km/h，60 km/h，0.85，3 | 60 条第三章记录一致 |
| `prisk.q, b, c, sigma_min, time_tau` | 0.0005，0.05，0.5 m，0.5 m，0.6 s | 规划图，`normalize_max=0`。`a_base=0.10` 只在本章 DP 分支加基础占用项 |
| `prisk.grid` | 150 × 60，$X-X_e\in[-10,120]$ m，$Y\in[-10,10]$ m | 节点含两端，分辨率约 0.8725 × 0.3390 m。横向是世界坐标 |
| `iterations, c_uct, uct_scale, gamma` | 300，2，1，0.6 | 第一阶段搜索预算与探索参数，后续证明边另计 |
| `w_risk, w_speed, w_lane` | 400，10，1 | 风险逐子步累积，速度与参考车道误差只在段末扣分 |
| `comfort[0..2]` | −300、−30、−250 | 分别对应纵横同时切换、只切纵向、只切横向 |
| `preview, kp, dv_cmd` | 15 m，0.4 s⁻¹，5 m/s | 纯追踪预瞄距离、速度反馈、每段目标速度增量 |
| `a_min, a_max, delta_max, v_max` | −4、3 m/s²，0.5 rad，33 m/s | 树内加速度、转角及目标速度边界，和 MPC 的执行约束分别使用 |
| `use_risk, use_lane, use_comfort, shaping, lc_cooldown, legacy_mean_output` | 1，1，1，0，4，0 | 开启三项打分、六阶 Bézier 整形、越线后锁定横向选择、启用序列核验 |

### 3.3 预测轨迹如何变成规划风险图

#### 前方交通的时空权重

实际入口为 [early_risk_map.hpp 第 92–135 行](../final/experiments/cpp_port/src/early_risk_map.hpp#L92)，它调用[离散网格构造器第 15–79 行](../final/experiments/cpp_port/src/early_risk_map.hpp#L15)。对留在图中的第 $i$ 辆车，令世界坐标预测点为 $p_{ik}$，纵向道路投影为 $s_{ik}$，$k=0,\ldots,60$。定义弧长、剩余弧长和空间尺度

$$
\ell_{ik}=\sum_{j=1}^k\|p_{ij}-p_{i,j-1}\|_2,\qquad
D_{ik}=\ell_{i,60}-\ell_{ik},\qquad
\sigma_{ik}=\max(0.5,\ 0.05\ell_{ik}+0.5).
$$

令 $\psi_r$ 为根点参考线切向角，$v_s=v_x\cos(\psi-\psi_r)-v_y\sin(\psi-\psi_r)$。以根点切向速度估计到达周车预测纵向位置的时间。$|v_s|>10^{-6}$ 时

$$
\hat t_{e,ik}=\frac{s_{ik}-s_e}{v_s},\qquad
A_{ik}=0.0005D_{ik}^{\,2}
\exp\!\left[-\left(\frac{0.05k-\hat t_{e,ik}}{0.6}\right)^2\right].
$$

根点近乎静止时保留 $0.0005D_{ik}^2$，跳过到达时间估计。对网格点 $z=(X,Y)$，每车只取空间距离最近的**离散预测点** $k_i^*(z)=\arg\min_k\|z-p_{ik}\|_2^2$，等距时保留较早的点。各车贡献相加

$$
R(z)=\sum_i A_{i,k_i^*}
\exp\!\left[-\frac{\|z-p_{i,k_i^*}\|_2^2}{2\sigma_{i,k_i^*}^2}\right].
$$

树内候选在世界坐标上双线性取值。[risk_map.cpp 第 178–201 行](../final/experiments/cpp_port/src/risk_map.cpp#L178)在网格外返回非数，[long_horizon_planner.cpp 第 166–171 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L166)把非有限查询置零。要点如下。

- 这是一张以根点速度调幅的二维图。时间核宽度 0.6 s 表示到达时间容差。偏差 1 s 时权重约 0.0622。各候选的加减速会改变查图位置，但不会逐条重估整张图的到达时间。
- 风险值可以相加并超过 1，不能解读成概率。`time_tau=0` 会切到历史分支，MCTS 此时还按逐帧峰值归一化。用这一组和正值比较会同时改变时间核和归一化。
- MCTS 分支只含剩余弧长幅值，静止预测、最后一点和预测后段停车的剩余弧长可能为零。图外也可能读到零。碰撞检查独立运行。对弯道、长时间静止目标、截止点以后的占用应另做压力测试。
- DP 在正时间核时还按半车长覆盖的到达区间加入基础占用。`risk_map.cpp` 的连续投影函数和控制层旋转核都不能直接代替本节的离散图。

#### 后车的分流、同步扣分与硬筛选

[long_horizon_planner.cpp 第 243–293 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L243)以扩展 Frenet 投影判定后车。若 $s_i<s_e$ 且与自车同道，或相邻车道落后超过 2 m，则从建图视图移除该车。相邻道侧后 2 m 内的车仍可参与建图。所有有效槽位仍参与几何检查，MCTS 还保存每辆车的时序状态，因为根点前车在候选运动中可能变成后车。

[同步后车判定](../final/experiments/cpp_port/src/rear_vehicle_risk.hpp#L19)只在候选车心已离开根车道、目标车同一采样时刻位于候选所在车道且在自车后方时生效。取 $L_w=3.5$ m，候选车道 $j=\operatorname{round}(d_e/L_w)$，纵向投影半长 $b=(L|\cos\theta|+W|\sin\theta|)/2$，$\theta$ 是车体相对参考线的偏角。令 $\Delta v=v_{s,i}-v_{s,e}$，速度均为道路切向分量。对该后车计算

$$
g=\max(0,s_e-s_i-b_e-b_i),\qquad
r_i=\left(1+\frac{\max(0,\Delta v)}{1\ \mathrm{m/s}}\right)
\exp\!\left[-\frac{g}{1.75\ \mathrm{s}\cdot\max(\Delta v,0.5\ \mathrm{m/s})}
-\frac12\left(\frac{jL_w-d_i}{L_w/2}\right)^2\right].
$$

软风险按车求和。任何一辆满足 $\Delta v>10^{-9}$ m/s 且 $r_i\ge1$ 就拒绝整条动作边。阈值按单车判断，不能对总和做同样的门限。规划器用相邻位置差算候选切向速度，整形后仍用同一口径复核。见[投影与聚合第 64–139 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L64)及[边内判定第 512–536 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L512)。关闭软风险奖励时后车硬筛选仍生效。


### 3.4 六阶段动作建模、UCT 与可行序列核验

#### 状态与动作

根状态 $x=(s,d,\psi,v)$ 取自参考线投影、世界航向和车体纵向速度。另保存根车道、上一首动作及冷却状态。规划器按用例实际种子初始化 `mt19937`，复位时才重置，复盘中途某帧还需保留当时的随机数状态。[动作编号](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L33)和[状态机](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L202)如下。

| 速度意图 | 保持根车道 K | 左侧 L | 右侧 R |
|---|---|---|---|
| 加速 A | 0 AK | 3 AL | 6 AR |
| 保速 C | 1 CK | 4 CL | 7 CR |
| 减速 D | 2 DK | 5 DL | 8 DR |

根车道号取 $\operatorname{round}(d/L_w)$ 后限制在 $[-1,1]$。从最左道不能再选 L，最右道不能再选 R。实际车道号改变后上一动作重置为 CK，冷却期只保留 K，连续四个重规划周期处于同一车道后解锁，标称约 2 s。第一帧没有上一动作。合法集按根点一次确定，树内各段都使用这一集合。左、右动作相对根车道，重复选左不会每段再多跨一条车道。[合法集与几何约束](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L424)。

令 $a=(a_v,a_d)$，两分量分别取 $-1,0,1$。每条边从父节点的段初速度 $v_0$ 计算并固定 $v_c=\operatorname{clip}(v_0+5a_v,0,33)$，$d_c=(j_{\rm root}+a_d)L_w$。以 $h=0.05$ s 为步长，轴距 $L=l_f+l_r$，预瞄 $P=15$ m。对每条边迭代 10 次

$$
\begin{aligned}
e_d&=d_c-d,\quad \theta=\psi-\psi_r,\quad
\alpha=\operatorname{atan2}(e_d,\sqrt{\max(P^2-e_d^2,1)})-\theta,\\
\delta&=\operatorname{clip}\big(\operatorname{atan2}(2L\sin\alpha,P),-0.5,0.5\big),\quad
\beta=\arctan\big((l_r/L)\tan\delta\big),\\
a_x&=\operatorname{clip}\big(0.4(v_c-v),-4,3\big),\qquad v^+=\max(0,v+h a_x),\\
s^+&=s+h\,v^+\cos(\theta+\beta)/\max(1-\kappa d,10^{-3}),\\
d^+&=d+h\,v^+\sin(\theta+\beta),\qquad
\psi^+=\psi+h\,v^+\sin\beta/l_r .
\end{aligned}
$$

这里使用更新后的速度推进位置，$\kappa$ 和 $\psi_r$ 在当前子步由参考线取得。[边模型第 470–510 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L470)。树内用简化运动学模型，下层 MPC 有自己的动力学，闭环被控对象为 CarSim。

安全级别 3 的候选在每个未来子步都检查自车四角是否越界，以及自车与所有有效周车的有向矩形是否相交。周车初始航向取观测值，后续点按位移方向更新，位移不超过 $10^{-4}$ m 时保留上一航向。周车尺寸缺失时回退到 5.0 × 1.9 m。参考[预测车身构造](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L309)和[几何实现](../final/experiments/cpp_port/include/vehicle_geometry.hpp)。`col_s=5, col_d=2` 只在未构造车身矩形的旧几何分支使用。根点计软风险，树内硬判定从第一个未来子步开始。

#### 奖励、界限与输出

设 $R_g$ 为候选第 $g$ 个子步的插值图值，$r_g$ 为同步后车风险和。令 $d_h,v_h$ 为第 $h$ 段终点横偏和速度，$d_{\rm ref}=0$。可行序列最大化

$$
E_h=\mathbf1_{h=1}R_0+\sum_{g=10(h-1)+1}^{10h}(R_g+r_g),\qquad
J=\sum_{h=1}^{6}0.6^{h-1}
\left[-400E_h-10(v_h-v_{\rm des})^2-(d_h-d_{\rm ref})^2+C(a_{h-1},a_h)\right].
$$

$C$ 按 3.2 表中的切换惩罚取值，动作未变或无上一动作时为 0。风险和不乘子步时长。车道代价针对指定的参考车道，远离中道即使已在邻道中心也会扣分。末段权重为首段的 $0.6^5=0.07776$。碰撞分支返回的 −8000 用于标记失败，拒绝的边不会作为普通负样本进入均值。见[第 479–555 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L479)。

1. **按动作前缀缓存。** 每次重规划新建一棵树。已失败的边在本次搜索中冻结。若一个节点的全部后继均已堵死，沿父链继续标记。缓存复用确定性转移，不跨预测快照。[frozen_uct.hpp 第 105–159 行](../final/experiments/cpp_port/src/frozen_uct.hpp#L105)。
2. **选择、扩展和回传。** 先从未访的可用动作均匀抽取。其余使用 $\bar Q_c/\mathrm{scale}+c_{\rm uct}\sqrt{\ln(\max(1,N_p))/N_c}$，默认比例 1、探索系数 2。展开一个新节点后优先重复刚选的动作，遇到冻结边再选可用兄弟。尝试数 `visits` 与完整成功样本数 `samples` 分开记，只有完整六段成功才按折扣回传均值。根被封死会提前结束。[第 161–239 行](../final/experiments/cpp_port/src/frozen_uct.hpp#L161)。
3. **构造下界。** 成功样本均值给出初始推荐，近似平局时优先尝试次数较多的分支。另核对全程 CK，并在已有完整可行叶子中择优，以最好可行回报作为下界。[第 240–295 行](../final/experiments/cpp_port/src/frozen_uct.hpp#L240)、[第 43–100 行](../final/experiments/cpp_port/src/frozen_uct.hpp#L43)。
4. **深度优先核验。** 每一可行段回报非正，任一前缀的折扣累计回报都是其所有后代的上界。上界不超过当前可行下界时剪枝，等分保留原序列。[depth_first_proof.hpp 第 22–77 行](../final/experiments/cpp_port/src/depth_first_proof.hpp#L22)在遍历完成时令 $U=L$，无完整可行序列则判不可行。当前 `legacy_mean_output=0` 且预算为正，证明调用传入 `long long` 的最大值。**300 限制 UCT 尝试次数，不限制证明阶段的边数、建树节点数或整次规划耗时。** 历史仅按均值输出的版本及早期可选证明设置不能代替这一实现。
5. **发布参考。** [第 601–678 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L601)以根点和六段末点构成七个控制点，对 $X,Y$、展开航向和速度分别取 $B(\rho)=\sum_{i=0}^6{6\choose i}(1-\rho)^{6-i}\rho^i P_i$，$\rho=t/3$。平滑结果逐点复查道路、碰撞和后车冻结，任一失败则回放原六段动作，整条改发已检查的原始子步。Bézier 中间控制点不要求插值通过，平滑后没有重新进行代价最优性证明。

[状态码定义](../final/experiments/cpp_port/include/risk_planner_api.h#L44)区分 `6`（合法离散序列均不可行）和 `7`（预算内没有完整可行序列）。两者由[规划器第 338–345 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L338)转为[沿当前航向、以 4 m/s² 减速至零的参考](../final/experiments/cpp_port/src/emergency_brake.hpp#L9)。第 3 级保护时另由独立执行器接管。`[UCT]` 检查预算、成功采样、冻结和节点数，`[BOUNDS]` 检查所选分数与上下界，`[MCTS]` 给出六段动作，`[SHAPING] raw_substeps=1` 表示整形回退。[日志位置](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L569)。

**最优性边界。** 证书只针对给定预测快照、既定合法集、离散步长、转移模型和奖励的六段序列。预测误差、采样点之间的碰撞、平滑后跟踪误差、下一轮重新规划和连续控制最优性均不在证明范围内。若增加正奖励或改变折扣符号，须重建前缀上界。

### 3.5 跟踪 MPC 与基础制动监督

#### 状态、动力学和目标

定版使用 [NP40 生成代码](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L150)。`NP=40` 是每节点外部参数维度，`N=50` 才是预测区间数。取 $T_s=0.025$ s、50 个区间，使用连续模型、显式 Runge–Kutta、非线性最小二乘、SQP-RTI 与部分凝聚 HPIPM。凝聚参数 `qp_cond_N=5`，HPIPM 模式 `BALANCE`，每次 QP 尝试最多 50 轮。[求解器选项第 996–1017 行](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L996)。

[统一模型第 35–66 行](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L35)给出 11 维状态 $x=(X,Y,\psi,v_x,v_y,r,z_\delta,z_{fl},z_{fr},z_{rl},z_{rr})$，5 维控制为归一化执行器变化率 $u=\dot z$。取 $M=1430$ kg，$I_z=2059.2$ kg·m²，$C_f=72000$、$C_r=57662$ N/rad，轮半径 $R_e=0.325$ m。模型中

$$
\begin{aligned}
\delta&=0.1(z_\delta+T_su_\delta),\quad F_{x,i}=100(z_i+T_su_i)/R_e,\\
\alpha_f&=(v_y+l_fr)/(v_x+0.1)-\delta,\qquad \alpha_r=(v_y-l_rr)/(v_x+0.1),\\
F_{yf}&=-2C_f\alpha_f,\quad F_{yr}=-2C_r\alpha_r,\\
\dot X&=v_x\cos\psi-v_y\sin\psi,\quad \dot Y=v_x\sin\psi+v_y\cos\psi,\quad\dot\psi=r,\\
\dot v_x&=(\sum_i F_{x,i}-F_{yf}\sin\delta)/M+v_yr,\qquad
\dot v_y=(F_{yr}+F_{yf}\cos\delta)/M-v_xr,\\
\dot r&=(l_fF_{yf}-l_rF_{yr})/I_z.
\end{aligned}
$$

初始六个车辆状态取测量，后五个取上一次施加的执行量。求解后从预测第一步状态读取 $0.1z_{\delta,1}$ rad 和 $100z_{i,1}$ N·m，再更新反馈。[初值第 1006–1015 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L1006)、[输出第 1191–1202 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L1191)。这些参数描述控制器内部的简化模型，不能当作 CarSim 高保真车辆全部参数。

令 $e=(X-X^*,Y-Y^*,\psi-\psi^*,v_x-v^*)$，$b(d)=\max(d-4,0)+\min(d+4,0)$。当前第三章常规跟踪段的非零主代价写为

$$
J_{\rm tr}=\frac12\sum_{k=0}^{49}T_s
\left[e_k^\top Q e_k+u_k^\top W u_k+60000b(d_k)^2\right]
+\frac12\left[e_{50}^\top Q e_{50}+60000b(d_{50})^2\right],
$$

其中 $Q=\operatorname{diag}(40,1200,40,40)$，$W=\operatorname{diag}(2500,50,50,50,50)$。式中只列跟踪与舒适带，生成器另有软约束松弛代价。跟踪阶段不加入原始障碍风险目标。[采样缩放及权重第 446–525 行](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L446)、[松弛设置第 595–618 行](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L595)、[控制域参数第 506 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L506)、[参考赋值第 990–1004 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L990)。

| 约束 | 实际设置 |
|---|---|
| 轮胎与道路 | 前后侧偏角限制 ±0.12 rad。四角道路法向偏移限制 ±5.25 m，含终端。车心超过 ±4 m 另加舒适带代价。[几何定义](../final/experiments/MCTS_risk-based-CBF_exp/exp/solver/cbf_mpc_model_unified.m#L143)、[运行边界](../final/experiments/cpp_port/src/mpc_controller.cpp#L371) |
| 归一化变化率 | 转向 ±7、四轮各 ±5，折合 ±0.7 rad/s、每轮 ±500 N·m/s。[生成输入限值](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L753) |
| 中间节点执行器状态 | 转向 ±7、每轮 ±3.05，折合 ±0.7 rad、±305 N·m。[状态限值](../final/experiments/MCTS_risk-based-CBF_exp/c_generated_code_5obs_footprint_rotated_local_radius/acados_solver_cbf_mpc_model.c#L820)。独立应急执行器另有力矩标定 |
| 风险约束 | 第三章控制掩码 1，未启用 CBF 及椭圆约束，屏障有效帧为 0。可读到的 `h_min`、`cbf_res_min` 等仅作诊断，不能据此统计第三章“CBF 约束违规率” |

#### 基础制动和故障优先级

[brake_supervisor.hpp 第 183–232 行](../final/experiments/cpp_port/src/brake_supervisor.hpp#L183)按前方目标的横向门限、投影净空及闭合趋势判定限速和紧急制动。用 $S(v,a,t)=v t'-a{t'}^2/2$ 表示非负速度下的制动行程，$t'=\min(t,v/a)$，$a$ 近零时取匀速。反应延迟 $t_d=0.15$ s，阈值来自[最大相对闭合距离](../final/experiments/cpp_port/src/brake_supervisor.hpp#L347)

$$
G(a)=2+\max_{0\le t\le t_d+v_e/a}
\left[v_e\min(t,t_d)+S(v_e,a,\max(0,t-t_d))-S(v_\ell,a_\ell,t)\right].
$$

以 $a=4$ m/s² 构造紧急门限，以 2 m/s² 构造常规减速门限。限速时二分 16 次求允许初速，同时重定参考速度和空间进度。紧急制动具有 0.20 s 最短保持和退出滞回，判定仍需满足代码中的目标连续性和相对运动条件。详见[阈值参数](../final/experiments/cpp_port/src/brake_supervisor.hpp#L252)、[限速参考](../final/experiments/cpp_port/src/mpc_controller.cpp#L873)。

[控制来源](../final/experiments/cpp_port/include/risk_planner_api.h#L265)为 0 常规 MPC、1 前车限速后 MPC、2 前车紧急制动、3 规划应急制动、4 故障停车、5 制动释放。控制器先判已锁存故障，再判规划应急，随后判前车紧急，最后才走释放或 MPC。[优先级第 752–796 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L752)。接管时沿选定的停车车道控制方向，四轮同力矩，独立执行器标定限值 650 N·m/轮，纵速绝对值不超过 0.10 m/s 后转入停车保持。[方向控制](../final/experiments/cpp_port/src/mpc_controller.cpp#L612)、[制动力矩](../final/experiments/cpp_port/src/brake_supervisor.hpp#L372)。`solver_status=-100` 表示未求解。重试后仍失败或无可重试条件时，进入故障停车的当帧仍计为已求解帧。


### 3.6 第三章跟踪 QP 为什么要修正

#### 从故障现象定位到求解器边界

历史程序停用 CBF 和椭圆时仍将界限置为 $\pm10^9$。这些值在 HPIPM 中仍是有效有限边界。50 个区间各有 6 个闲置风险行、每行上下两侧，共 600 个无用边界。按 K2 原有掩码处理还会留下 50 个第 2 行下界。

[互补峰值记录](../final/experiments/results_cpp/mpc_fair_1218/百次上限互补峰值.csv)给出 CI-7 编号 1 首帧的隔离诊断。即使临时把上限提高到 100，凝聚段 0 的第 261 行仍处于启用状态，乘子约 $10^{-16}$，内点松弛约 $1.00000126\times10^9$，互补右端为零，乘积约 $10^{-7}$，大于 $10^{-8}$ 的互补容差。原 50 次上限重放中，253 次触顶均有大边界主导的互补超限，252 次还伴随不等式超限。此处的内点松弛与物理安全软约束的松弛是不同对象。详见[首帧与上限诊断](../final/experiments/results_cpp/mpc_fair_1218/首帧与上限诊断.csv)和[数值复验](../final/experiments/results_cpp/mpc_fair_1218/第三章MPC公平性复验与CBF贡献分析.md)。

#### 当前实现及变更范围

[源码差异](../final/experiments/results_cpp/chapters_qp_1218/branch/tracking_qp.diff)可用于核对改动。当前工程 `cpp_port/src/mpc_controller.cpp` 指向新实现，历史结果仍按原执行程序解释。

1. [第 110–135 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L110)的 `use_tracking_qp_settings` 要求 `NP=40`、MCTS、仅跟踪掩码、`mcts.use_risk=1` 同时成立。[第 385–387 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L385)在初始化后为每个区间屏蔽第 2–7 行的上下界，行号从 0 算起。保留侧偏角和道路约束。K2 仍保留第 2 行风险下界。
2. [第 1013–1015 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L1013)在制动释放后的冷启动，以测得状态和已施加执行量建立新的线性化初值。[第 169–202 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L169)将执行量按真实速率界向零回收，约 1 ms 的子步只用于初值外推。控制周期、代价和约束不变。
3. [第 1072–1132 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L1072)分别检查 acados 外层返回值及 HPIPM 内层 `qp_status`。前车限速且未持续跟车时，首轮临时用 $\mu_0=0.1$，求解后恢复。外层成功但内层非零也视为失败。未走释放后实测初始化且首次失败时，按同一测量、目标和边界至多再尝试一次。NP40 每次仍限 50 轮。最终状态非零或结果非有限时，[第 1173–1180 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L1173)锁存故障并停车。
4. [第 445–448 行](../final/experiments/cpp_port/src/mpc_controller.cpp#L445)的 `uses_k2_qp()` 仍需 CBF 位。共享部分数值设置不会开启第五章制动后的持续跟车、低速超越参考或侧向通道判断。第三章与第五章仍有多个行为差异。

`[RP_QP]` 依次记录时间、尝试序号、原生外层状态、内层状态、内层迭代、当前纵速、初值中的最小纵速。`0/1` 表示外层返回成功而内层已达迭代上限，`4/2` 表示外层 QP 失败、内层步长过小。必须将同一控制时刻的多次尝试归并，另读最终状态和控制来源。见[采集规则](../final/experiments/results_cpp/chapters_qp_1218/collect.py#L31)和[逐次异常](../final/experiments/results_cpp/chapters_qp_1218/重试及外层异常.csv)。

| 六维 MGS 下的第三章，同 60 组 | 原控制器 | 修正后 |
|---|---:|---:|
| 原生 QP 调用，含重试 | 53,841 | 53,378 |
| 内外层均为 0 | 0 | 53,358 |
| 内层达到 50 轮上限 | 53,824 | 3 |
| 内层步长过小 | 17 | 17 |
| 最终接受内层非零的控制帧 | 53,824 | 0 |
| 重试次数 / 最终非零帧 | 0 / 17 | 3 / 17 |
| 通过 / 车体接触 / 故障停车次数 | 43 / 11 / 17 | 43 / 11 / 17 |

新版原生调用中约 99.963% 内外层均为 0。常规 36 组的 43,236 次调用全部正常。新旧第三章同种子通过与否 60/60 一致，常规 36/36 的控制与事件一致，35/36 的状态逐帧一致，余下 CH-01 编号 23332 仅在 20.400 s 有一帧纵速差 0.0001 m/s。BR-02 编号 3 故障时刻由 17.050 s 提前至 8.050 s，旧均速及舒适性不能沿用。CI-7 与 S5-mixed 共 11 次首碰时刻不变，直至首碰当帧控制均一致。数值修正解决了长期触顶，未消除这些碰撞。见[新旧版核验报告](../final/experiments/results_cpp/chapters_qp_1218/常规六场景与第三章求解核验.md)。

### 3.7 定版实验如何复现、怎样读结果

从工程根目录执行。第一条只核对描述，第二条增加模型前向检查，第三条才执行单次 CarSim。运行依赖、授权和完整重建步骤见总交接的运行说明。

```powershell
python -B -X utf8 tools/run.py CI-7 1 ch3only
python -B -X utf8 tools/run.py CI-7 1 ch3only --model
python -B -X utf8 tools/run.py CI-7 1 ch3only --simulate
```

[统一入口](../tools/run.py#L19)使用 `ch5kernel`、`RP_MGS_PIPE=1`，核对可执行程序、场景和真实种子。`--simulate` 的复跑写入 `work/replays` 新目录。用 `--rebuilt` 切到本机重建程序时保留新程序指纹。`--all` 指三章共 180 条。只复核第三章时，按[索引](../final/experiments/results_cpp/chapters_qp_1218/index.json)筛选 `arm=ch3only`。运行编号依次为 `1, 2, 3, 70689, 54101, 23332`，不可将编号直接当随机种子。CI-7 对应实际种子依次为 `6401, 6402, 6403, 77089, 60501, 29732`。相同编号在其他场景有自己的种子。

- [版本清单](../final/experiments/results_cpp/chapters_qp_1218/manifest.json)与[代码审查](../final/experiments/results_cpp/chapters_qp_1218/代码审查.md)给出来源。定版第三章有 36 次候选程序补跑、4 次候选程序回归、20 次同策略诊断 F。后两类覆盖 CI-7、BR-02、S5-mixed、LC-01。四场景编号 1 的重复 F 已排除。真正由候选程序执行的第三章为 40 次，其余 20 次须标注复用。
- 常规六场景各 30 s，CI-7 为 15 s，BR-02 与 S5-mixed 各 20 s，S1-dense 为 25 s。按 25 ms 采样并含首末两端。三种方法逐个核对初态、周车脚本和预测策略。依自车相对距离触发的周车可能在闭环分叉后改变切入时刻，同种子不保证相同未来轨迹。
- [指标程序第 154–226 行](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L154)逐帧计算自车与有效周车的有向矩形最小净距，接触记零。TTC 只统计前方、横向中心差小于半宽和加 0.3 m、纵向闭合速度大于 0.01 m/s 的对象。取非负纵向保险杠间距除以闭合速度，上限 10 s。TET 用任一目标 TTC 低于 2 s 的区间并集累计。TTC 与全局 OBB 最近点可以是不同车辆或时刻。 按实现计算闭合速度 $v_c=(v_x\cos\psi-v_y\sin\psi)-v_{x,i}\cos\psi_i$，分子为 $\max(0,\Delta X-(L_e+L_i)/2)$。TET 取区间左端。复算时保留周车项中的余弦，避免转向时与原表偏离。
- [第 298–357 行](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L298)用 $v_x$ 样本均值折算 km/h，纵向加速度为 $\dot v_x-v_y r$，三点滑动平均后差分并按时间加权求 Jerk RMS。[第 366–424 行](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L366)的成功条件为无碰撞、无提前终止、无越界、无故障停车，实际求解帧数为正且最终非零比例小于 5%。前车制动和规划制动本身不直接判负。
- [第 267–295 行](../final/experiments/cpp_port/sim/analysis/metrics.cpp#L267)的 `plan_risk_exposure` 用约 0.1 s 间隔的轨迹重算通用原始风险并作梯形积分。`plan_risk_mean` 则取重规划帧发布轨迹 `risk_cost` 的平均值。后者由[第 373–395 行](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L373)在整形或回退之后重新计算。两者均不同于折扣搜索收益 $J$。

#### 第三章逐场景结果

筛选[分层描述统计](../final/experiments/results_cpp/chapters_qp_1218/分层指标及离散度.csv)的“批次＝全部六组，方法＝第三章单独”。下表取每次运行指标再等权平均，保留所有失败。净距列给出最小净距均值 ± 样本标准差。碰撞和故障停车可以重合。状态 6 列为不可行的**重规划刷新次数**。

| 场景 | 成功 | 碰撞 / 故障停车 | 最小净距 m | 最低 TTC s | TET s | 均速 km/h | Jerk RMS m/s³ | 状态 6 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| CI-01 | 6/6 | 0 / 0 | 1.636 ± 0.212 | 5.152 | 0.046 | 57.99 | 0.116 | 0 |
| CO-01 | 6/6 | 0 / 0 | 1.628 ± 0.014 | 6.337 | 0 | 59.04 | 0.122 | 0 |
| LC-01 | 6/6 | 0 / 0 | 1.166 ± 0.098 | 1.060 | 0.979 | 58.86 | 0.114 | 0 |
| DN-01 | 6/6 | 0 / 0 | 1.597 ± 0.000008 | 3.920 | 0 | 58.86 | 0.114 | 0 |
| BS-01 | 6/6 | 0 / 0 | 1.657 ± 0.144 | 7.829 | 0 | 58.15 | 0.105 | 0 |
| CH-01 | 6/6 | 0 / 0 | 2.079 ± 1.177 | 8.259 | 0 | 58.15 | 0.115 | 0 |
| CI-7 | 1/6 | 5 / 5 | 0.023 ± 0.056 | 0 | 0.792 | 36.39 | 4.956 | 26 |
| BR-02 | 0/6 | 0 / 6 | 1.628 ± 0.007 | 1.197 | 1.225 | 16.99 | 13.093 | 12 |
| S1-dense | 6/6 | 0 / 0 | 1.665 ± 0 | 1.238 | 3.000 | 28.30 | 16.698 | 0 |
| S5-mixed | 0/6 | 6 / 6 | 0 ± 0 | 0 | 1.629 | 29.04 | 4.318 | 26 |
| 常规六场景 | 36/36 | 0 / 0 | 1.627 ± 0.530 | 5.426 | 0.171 | 58.51 | 0.114 | 0 |
| 重点四场景 | 7/24 | 11 / 17 | 0.829 ± 0.836 | 0.609 | 1.661 | 27.68 | 9.766 | 64 |
| 全部 | 43/60 | 11 / 17 | 1.308 ± 0.771 | 3.499 | 0.767 | 46.18 | 3.975 | 64 |

[规划与求解汇总](../final/experiments/results_cpp/chapters_qp_1218/规划与求解汇总.csv)记录 3,180 次重规划，3,116 次得到完整可行序列且上下界等于所选得分，64 次无可行序列。第三章 62,460 个控制帧中实际求解 53,375 帧、跳过 9,085 帧。前车制动 1,552 帧，规划制动 1,280 帧，故障停车 6,123 帧。23 次运行出现轮胎外推提示，需保留模型适用范围说明。每次建图加规划平均耗时的组均值为 5.922 ms，端到端合并 P95 / P99 为 24.613 / 31.171 ms，2,774 帧超过 25 ms，约 4.44%。不能仅凭平均耗时或 P95 推断所有周期均满足实时要求。

#### 失败发生在什么阶段

按[不可行重规划明细](../final/experiments/results_cpp/chapters_qp_1218/未找到可行序列的重规划.csv)对齐第一条状态 6、[几何最近点](../final/experiments/results_cpp/chapters_qp_1218/车体几何与最近目标.csv)及[控制事件](../final/experiments/results_cpp/chapters_qp_1218/常规及其余场景事件.csv)。

- **CI-7。** 13 m 是切入触发的纵向中心距。五次接触均发生在首个状态 6 之前。编号 1 在 6.475 s 接触，6.500 s 首次报告不可行，9.025 s 故障停车。不能用后两个事件解释第一次接触。唯一通过的实际种子 60501 净距为 0.136526 m。联合通过 6/6，均值由 0.022754 m 增至 0.59474 m，增加约 0.57199 m。按两组均值之比超过 15%，但五次基准为零，逐次相对增幅未定义，应优先报告减少五次碰撞和绝对距离变化。
- **S5-mixed。** 六组首个状态 6 均在首碰之前。编号 1 在 8.000 s 起进入不可行，8.525 s 接触，10.025 s 故障停车。应急参考和独立制动未保证在剩余空间内避让成功。
- **BR-02。** 六组均未碰撞，均因故障停车失败。编号 1 首次不可行为 5.500 s，首次故障为 8.075 s。联合通过 6/6，但全局净距较第三章少约 5.55 cm，最低 TTC 增加约 0.812 s。全局最近点和仅观察原前车的最近点须分列。
- **S1-dense 与常规六场景。** S1 通过 6/6，但第三章只有一条不同的运动控制轨迹，均速 28.30 km/h，不能当作六个独立交通样本。常规 36 对中，联合相对第三章没有净距下降、最低 TTC 下降或 TET 增加。LC-01 联合净距增加约 7.44 cm，同时 Jerk RMS 增加约 0.015 m/s³、峰值转角增加约 0.490°。安全三项的非退化仅限这批常规场景与第三章参照。


### 3.8 第三章独立证据及论文使用建议

#### 历史六场景、两套规划器对照

[30 s 实验登记](../final/experiments/results_cpp/defense_ppt30_20261203/model.json)和[原批处理脚本](../final/experiments/results_cpp/defense_ppt30_20261203/run_batch.py#L14)对应工程定义的六个常规工况、CarSim 2020、控制周期 25 ms、每次 1,201 帧、安全级别 3。历史程序的 UCT 预算 150、时间核 0.6 s、速度权重 20、参考车道权重 1，使用当时的五周车车身几何求解器。两份清单 `prediction_mode=0` 只证明外部预测接口，不能据此声称已在线接入当前六维 MGS。以下由[逐次记录](../final/experiments/results_cpp/defense_ppt30_20261203/metrics.csv)分套件统计，含失败。

| 套件 | 方法 | 通过 | 净距均值 m | 均速 km/h | Jerk RMS m/s³ |
|---|---|---:|---:|---:|---:|
| [v2ch3](../final/experiments/results_cpp/defense_ppt30_20261203/manifests/v2ch3.csv)，每场景 3 次 | MCTS | 18/18 | 1.4821 | 59.17 | 0.080 |
| v2ch3 | DP | 18/18 | 1.1556 | 58.95 | 3.329 |
| [v2base](../final/experiments/results_cpp/defense_ppt30_20261203/manifests/v2base.csv)，每场景 5 次 | MCTS | 30/30 | 1.4943 | 59.18 | 0.080 |
| v2base | DP | 28/30 | 1.1606 | 57.89 | 3.235 |
| v2base | IDM–MOBIL | 30/30 | 1.7608 | 55.39 | 0.145 |
| v2base | Frenet 采样 | 30/30 | 0.8488 | 58.09 | 3.353 |

三次配对中 MCTS 总体净距较 DP 大，LC-01 却约为 1.08 对 1.24 m。五次组中 IDM–MOBIL 的平均净距更大，均速更低。DP 的 BS-01 编号 5 接触，CH-01 编号 4 越界并故障停车。不要只报优势列，也不要把两个套件拼成每场景八次独立重复。

当前留存的 [DP 实现](../final/experiments/cpp_port/src/long_horizon_planner.cpp#L689)沿 $s_k=s_0+v_{\rm des}t_k$ 取三个车道中心 $d_j\in\{-3.5,0,3.5\}$，递推
$$
V_{kj}=0.5d_j^2+200R_{kj}+\min_{|d_i-d_j|\le4.5}\left(V_{k-1,i}+15\mathbf1_{i\ne j}\right).
$$
$R_{kj}$ 含图值和 DP 后车暴露。回溯后以 1.5 s 处车道为目标，横移至少 0.3 m 时按 2.1 s 五次多项式 $10u^3-15u^4+6u^5$ 整形。DP 的纵向推进、横向候选、奖励与后车处理皆不同。MCTS 对 DP 是整套规划方法比较，不能单独归因于搜索策略。

#### 时间核与软风险归因

- [历史后车及横摆分析](../final/experiments/docs/第三章风险图后车与横摆归因.md)记录了纯空间图将不同时刻的占用叠在同一路径、慢后车影响保持车道代价、样本均值推荐与最佳完整序列不一致等现象。可用来交代设计动机。
- [12 月 4 日同帧对照](../final/experiments/results_cpp/ch3_time_kernel_scale_20261204/decision-comparisons.csv)固定六场景首个种子的 366 个规划快照，使用当时的风险权重 200、折扣 0.7。未归一化空间图加入时间核后，首动作改变 57 帧，其中横向改变 38 帧，六步序列改变 179 帧。图值清零与当时的时间图之间，首动作仅差 6 帧。比较条件不同，不能把 57 帧全部称为“有图相对无图”的收益。
- [12 月 8 日消融配对](../final/experiments/results_cpp/ch3_lookahead_l0l1_20261208/controls/paired_summary.csv)为 Bicycle 闭环，每组 18 次，历史参数为 $\gamma=0.7$、风险/速度/车道权重 200/20/1。相对 $\tau=0.6$ 的默认组，关闭全部软风险后平均最小净距增加 0.343 m，行程减少 20.38 m，Jerk RMS 增加 8.275 m/s³。仅清零地图仍保留后车软风险，两种关闭方式都保留几何检查和后车冻结。应同时报告通行与舒适代价。

#### 还缺哪项定版消融

已有 180 条的因子是三章配置。尚无同一候选控制器、同一六维实时预测下全套 MCTS、DP、去风险项的独立 CarSim 表。后续若补做，建议按以下条件分开验证。

1. **去软风险。** [历史 `MCTSnoRisk` 分支](../final/experiments/cpp_port/apps/rp_sim_runner.cpp#L691)会置 `use_risk=0`，进而使新第三章的 `use_tracking_qp_settings` 判定为假。用独立试验入口保留 `use_risk=1`，仅令 `w_risk=0`，可同时去掉地图及同步后车的软扣分，仍保留几何检查、后车冻结及修正后的数值设置。若只去地图，可在正时间核、MCTS 无基础占用的条件下单独令 `prisk.q=0`，并检查网格及后车项。上述均是待补设计，不更改定版。
2. **换规划器。** DP 同样不满足跟踪修正的分支条件。[在线管道入口](../final/experiments/cpp_port/apps/rp_sim_runner.cpp#L839)只接受单个新建的 `ch5kernel` 用例及指定网格。直接启动历史 `v2ch3` 不能复现当前在线接口。应在隔离程序中统一数值策略、输入、时长和监督，登记调用状态后比较。
3. **控制归因。** 第三章与联合的差值包括屏障和监督。引用[同种子交叉消融](../final/experiments/results_cpp/mpc_fair_1218/CBF与监督贡献分解.csv)的 D/C/B/J 四组分解。以 BR-02 为例，第三章 F 成功 0/6，保留联合监督但关闭 CBF 下界的 B 成功 2/6，完整联合 J 成功 6/6。固定监督比较 B 与 J 才能说明该条件下启用屏障下界的闭环影响。
4. **论文边界。** 将“已证离散最优序列”“参考轨迹重检通过”“CarSim 实际未接触”“求解器返回成功”作为四个分别统计的事件。结果仅适用于登记工况、模型与种子。需要泛化结论时另取未参与开发的交通输入，改变初始间距、闭合速度、切入持续时间和附着，预先登记评价标准。历史套件或同一交通轨迹的重复运行不足以支撑泛化安全性。
